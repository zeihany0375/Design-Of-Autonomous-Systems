"""Python port against the MATLAB reference (WP4/matlab, vectors from wp04_dumpReference.m).

(a) function level: every ported function matches MATLAB to 1e-9.
(b) closed loop: offline_sim.py against wp04_sim.m, U within 1e-3 V on every step, finish within 1 step.
Note: amrSim.m is missing from the repository; the MATLAB reference is the WP04 reconstruction in
WP4/matlab/wp04_lib (robot, feedforward and linModel are verbatim copies of ControllerTest.m).
"""

import csv

import numpy as np
import pytest
import yaml

from amr_control.feedforward import feedforward, robot
from amr_control.gains import gain_schedule, interpolate_gain, lin_model, zoh
from amr_control.path import build_path, path_reference
from amr_control.predictor import predict_state
from amr_control.profile import profile_gen
from amr_control.protection import protect
from conftest import DATA

TOL = 1e-9


def table(name: str) -> np.ndarray:
    return np.loadtxt(DATA / name, delimiter=",", skiprows=1, ndmin=2)


def test_derived_parameters_match_matlab(P):
    names = {"m": P.m, "d": P.d, "b": P.b, "r": P.r, "ke": P.k_e, "kt": P.k_t, "Ra": P.R_a, "Inl": P.I_0,
             "Trr": P.T_rr, "Vbat": P.V_bat, "m_eq": P.m_eq, "J_eq": P.J_eq, "w_max": P.w_max, "v_top": P.v_top}
    with (DATA / "ref_params.csv").open() as handle:
        for row in csv.DictReader(handle):
            assert names[row["name"]] == pytest.approx(float(row["value"]), rel=TOL, abs=TOL)


def test_gains_match_matlab_to_1e9(schedule):
    v_grid, K_sched = schedule
    ref = yaml.safe_load((DATA / "ref_lqr_gains.yaml").read_text())
    assert np.allclose(v_grid, ref["v_grid"], atol=TOL, rtol=0)
    assert np.allclose(K_sched, ref["K"], atol=TOL, rtol=0)


def test_feedforward_and_robot_match_matlab(P):
    for row in table("ref_feedforward.csv"):
        assert np.allclose(feedforward(P, *row[:4]), row[4:], atol=TOL, rtol=0)
    for row in table("ref_robot.csv"):
        assert np.allclose(robot(row[:7], row[7:9], P), row[9:], atol=TOL, rtol=TOL)


def test_zoh_interpolation_and_protection_match_matlab(P, schedule):
    for row in table("ref_zoh.csv"):
        Ad, Bd = zoh(*lin_model(P, row[0]), P.Ts)
        assert np.allclose(Ad.flatten("F"), row[1:17], atol=TOL) and np.allclose(Bd.flatten("F"), row[17:], atol=TOL)
    for row in table("ref_interpK.csv"):
        assert np.allclose(interpolate_gain(*schedule, row[0]).flatten("F"), row[1:], atol=TOL, rtol=0)
    for row in table("ref_protect.csv"):
        U, saturated = protect(row[:2], row[2:4], P)
        assert np.allclose(U, row[4:6], atol=TOL, rtol=0) and saturated == bool(row[6])


def test_path_profile_and_reference_match_matlab(P):
    segments = np.loadtxt(DATA / "ref_path_segments.csv", delimiter=",")
    path = build_path(segments, 0.005)
    ref = table("ref_path.csv")
    ours = np.column_stack([path.x, path.y, path.psi, path.kappa, path.dkds, path.s])
    assert ours.shape[0] == ref.shape[0]
    assert np.allclose(ours, ref[:, :6], atol=TOL, rtol=0)
    v1, d1 = profile_gen(path, P, 0, 0.0)
    v2, d2 = profile_gen(path, P, 199, 0.8)
    assert np.allclose(np.column_stack([v1, d1, v2, d2]), ref[:, 6:], atol=TOL, rtol=0)
    for row in table("ref_pathReference.csv"):
        index, r, e = path_reference(path, v1, d1, int(row[0]) - 1, row[1:6])
        assert index + 1 == int(row[6])
        assert np.allclose(r, row[7:11], atol=TOL) and np.allclose(e[:3], row[11:14], atol=TOL)


def test_predictor_matches_matlab(P):
    data = table("ref_predict.csv")
    for case in np.unique(data[:, 0]):
        rows = data[data[:, 0] == case]
        kind = rows[:, 1]
        t_now, T_act = rows[kind == 0][0, 2:4]
        camera = rows[kind == 1][0, 2:6]
        encoder, commands = rows[kind == 2][:, 2:5], rows[kind == 3][:, 2:5]
        expected_X = np.concatenate([rows[kind == 4][0, 2:6], rows[kind == 5][0, 2:3]])
        expected_pose = np.concatenate([rows[kind == 5][0, 3:6], rows[kind == 6][0, 2:3]])
        X, pose = predict_state(camera, encoder, commands, P, t_now, T_act)
        assert np.allclose(X, expected_X, atol=TOL, rtol=0)
        assert np.allclose(pose, expected_pose, atol=TOL, rtol=0)


@pytest.mark.parametrize("task", [1, 2])
def test_closed_loop_matches_matlab(task):
    from offline_sim import simulate

    log, metrics = simulate(task)
    ref = table(f"ref_closed_loop_task{task}.csv")
    with (DATA / f"ref_metrics_task{task}.csv").open() as handle:
        ref_metrics = {row["name"]: float(row["value"]) for row in csv.DictReader(handle)}
    n = min(len(log), len(ref))
    assert abs(len(log) - len(ref)) <= 1
    assert np.max(np.abs(log[:n, 19:21] - ref[:n, 19:21])) < 1e-3  # V_R, V_L on every step
    assert abs(metrics["T_finish_s"] - ref_metrics["T_finish"]) <= 0.01 + 1e-9
