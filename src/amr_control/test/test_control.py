"""Ported WP04 math against its MATLAB reference, and the path controllers."""

import csv
import math
from pathlib import Path as File

import numpy as np
import pytest
import yaml

from amr_control.core.feedforward import feedforward
from amr_control.core.lqr import PathLqr, dlqr, zoh
from amr_control.core.motion import Limits, MotionController, Track
from amr_control.core.params import load_params
from amr_control.core.protection import protect
from amr_control.core.pure_pursuit import PurePursuit
from amr_control.core.reference import Path

DATA = File(__file__).parent/"data"
LIMITS = Limits(wheel_radius=.0325, track_width=.26)


def table(name):
    return np.loadtxt(DATA/name, delimiter=",", skiprows=1, ndmin=2)


@pytest.fixture(scope="module")
def P():
    return load_params(DATA/"wp04_robot_params.yaml")


def voltage_model(P, v):
    """Voltage-input error dynamics of WP04. Only used to compare the solver with MATLAB."""
    c = 2*P.k_t*P.k_e/P.R_a
    A = np.array([[0, v, 0, 0], [0, 0, 0, 1], [0, 0, -c/(P.r**2*P.m_eq), 0],
                  [0, 0, 0, -(c*(P.b/(2*P.r))**2+P.m*P.d*v)/P.J_eq]])
    b_v, b_w = P.k_t/(P.R_a*P.r*P.m_eq), P.b*P.k_t/(2*P.r*P.R_a*P.J_eq)
    return A, np.array([[0, 0], [0, 0], [b_v, b_v], [b_w, -b_w]])


def test_motor_model_matches_matlab(P):
    names = dict(m=P.m, d=P.d, b=P.b, r=P.r, ke=P.k_e, kt=P.k_t, Ra=P.R_a, Inl=P.I_0, Trr=P.T_rr, Vbat=P.V_bat,
                 m_eq=P.m_eq, J_eq=P.J_eq, w_max=P.w_max, v_top=P.v_top)
    with (DATA/"ref_params.csv").open() as handle:
        for row in csv.DictReader(handle):
            assert names[row["name"]] == pytest.approx(float(row["value"]), rel=1e-9)
    for row in table("ref_feedforward.csv"):
        assert np.allclose(feedforward(P, *row[:4]), row[4:], atol=1e-9)
    for row in table("ref_protect.csv"):
        U, saturated = protect(row[:2], row[2:4], P)
        assert np.allclose(U, row[4:6], atol=1e-9) and saturated == bool(row[6])


def test_lqr_solver_matches_matlab(P):
    for row in table("ref_zoh.csv"):
        Ad, Bd = zoh(*voltage_model(P, row[0]), P.Ts)
        assert np.allclose(np.r_[Ad.flatten("F"), Bd.flatten("F")], row[1:], atol=1e-9)
    ref = yaml.safe_load((DATA/"ref_lqr_gains.yaml").read_text())
    for v, expected in zip(ref["v_grid"], ref["K"]):
        K = dlqr(*zoh(*voltage_model(P, v), P.Ts), np.diag(P.Q_diag)*P.Ts, np.diag(P.R_diag)*P.Ts)
        assert np.allclose(K, expected, atol=1e-9, rtol=0)


def test_path_is_smooth_and_curvature_is_right():
    path, h = Path(1., 1.1, 0., .4, .3, 10.), 1e-4
    assert path.at(1.) == (0., 0., 0.) and path.at(2.1)[0] == .4
    for x in np.linspace(1.05, 2.05, 9):
        slope = (path.at(x+h)[0]-path.at(x-h)[0])/(2*h)
        assert math.tan(path.at(x)[1]) == pytest.approx(slope, abs=1e-5)
        turn = (path.at(x+h)[1]-path.at(x-h)[1])/(2*h)
        assert path.at(x)[2] == pytest.approx(turn*math.cos(path.at(x)[1]), abs=1e-4)


def drive(controller, path, start, seconds, delay=.04, dt=.02):
    """Ideal robot that answers late, as the real one will."""
    pose, queue, trace = np.array(start, float), [(0., 0.)]*round(delay/dt), []
    for i in range(int(seconds/dt)):
        now = i*dt
        v, w = queue[0]
        command = controller.step(now, Track(now, True, *pose, v, w), path)
        queue = queue[1:]+[(command.speed, command.turn_rate)]
        middle = pose[2]+w*dt/2
        pose = pose+[v*dt*math.cos(middle), v*dt*math.sin(middle), w*dt]
        trace.append([*pose, command.speed, command.turn_rate])
    return np.array(trace)


@pytest.mark.parametrize("speed", [.3, .6, 1.])
@pytest.mark.parametrize("steering", [PurePursuit(), PathLqr(.02)], ids=["pure_pursuit", "lqr"])
def test_follows_a_lane_change_and_stops_at_the_end(steering, speed):
    path = Path(1.5, 1.1 if speed < .5 else 1.8, 0., .4, speed, 6.)
    trace = drive(MotionController(steering, LIMITS), path, (0., .05, -.05), 30.)
    error = np.array([row[1]-path.at(row[0])[0] for row in trace])
    settled = trace[:, 0] > 1.3
    assert np.abs(error[settled]).max() < .05
    assert abs(trace[-1, 1]-.4) < .01 and trace[-1, 3] == 0.
    assert trace[-1, 0] == pytest.approx(6., abs=.03)


def test_steering_keeps_priority_over_speed():
    limits = Limits(wheel_radius=.0325, track_width=.26, max_wheel_speed=10., max_acceleration=100.,
                    max_speed_lead=10.)
    controller = MotionController(PurePursuit(), limits)
    path = Path(0., 0., 0., .15, .5, 10.)
    controller.step(0., Track(0., True, 0., 0., 0., 0., 0.), path)
    command = controller.step(.02, Track(.02, True, 0., 0., 0., 0., 0.), path)
    assert max(abs(command.left), abs(command.right)) <= 10.+1e-9
    assert command.turn_rate == pytest.approx(PurePursuit().turn_rate(0., 0., 0., .5, path)) and command.speed < .5


def test_finds_the_real_top_speed_and_keeps_some_for_steering():
    limits = Limits(wheel_radius=.0325, track_width=.26, max_wheel_speed=70.)
    controller = MotionController(PurePursuit(), limits)
    path, measured = Path(0., 0., 0., 0., 2., 100.), 0.
    for i in range(500):
        command = controller.step(i*.02, Track(i*.02, True, 0., 0., 0., measured, 0.), path)
        measured = min(command.speed, 1.2)  # these motors cannot go faster
    assert command.speed == pytest.approx(.92*1.2)
    controller.stop()
    assert controller.top_speed == math.inf  # the next drive measures it again


def test_slow_speeding_up_is_not_the_top_speed():
    controller = MotionController(PurePursuit(), Limits(wheel_radius=.0325, track_width=.26, max_wheel_speed=70.,
                                                        max_acceleration=2.))
    path, measured = Path(0., 0., 0., 0., 1.5, 100.), 0.
    for i in range(300):
        command = controller.step(i*.02, Track(i*.02, True, 0., 0., 0., measured, 0.), path)
        measured = min(command.speed, measured+.4*.02)  # these motors need longer than asked
    assert command.speed == pytest.approx(1.5)


@pytest.mark.parametrize("track", [None, Track(0., True, 0, 0, 0, 0, 0), Track(5., False, 0, 0, 0, 0, 0)])
def test_missing_old_or_invalid_position_stops_at_once(track):
    controller = MotionController(PurePursuit(), LIMITS)
    path = Path(0., 0., 0., 0., .3, 10.)
    for i in range(50):
        controller.step(4+i*.02, Track(4+i*.02, True, 0., 0., 0., .3, 0.), path)
    assert controller.last.speed > .2
    assert controller.step(5., track, path).speed == 0.


def test_hybrid_adds_voltage_and_speed_loop_does_not(P):
    path = Path(0., 0., 0., 0., .3, 10.)
    for motor in (None, P):
        controller = MotionController(PathLqr(.02), LIMITS, motor)
        for i in range(100):
            command = controller.step(i*.02, Track(i*.02, True, 0., 0., 0., .3, 0.), path)
        assert command.speed == pytest.approx(.3)
        assert (command.left_voltage > .5) == (motor is not None)
        assert command.left_voltage == pytest.approx(command.right_voltage)


def test_position_noise_does_not_kick_the_motors(P):
    rng = np.random.default_rng(1)
    controller = MotionController(PathLqr(.01), Limits(wheel_radius=.0325, track_width=.26, max_wheel_speed=70.), P)
    path, now, x, measured, volts = Path(0., 0., 0., 0., 1., 10.), 0., 0., 0., []
    for _ in range(300):
        dt = rng.uniform(.005, .015)  # the timer on the Pi is not exact
        now += dt
        x += measured*dt
        track = Track(now-.02, True, x, -.022+rng.normal(0, .001), .025+rng.normal(0, .01), max(measured+rng.normal(0, .03), 0.),
                      rng.normal(0, .3))
        command = controller.step(now, track, path)
        measured += .2*(command.speed-measured)
        volts.append((command.left_voltage, command.right_voltage))
    steps = np.abs(np.diff(volts[1:], axis=0))
    assert steps[:60].max() < 1.  # starting, up to 0.3 m/s
    assert steps.max() < 3.       # steering at full speed, with more noise than on the robot
    assert np.min(volts) >= 0.
