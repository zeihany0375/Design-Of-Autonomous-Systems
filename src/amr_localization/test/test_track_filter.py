import numpy as np
import pytest

from amr_localization.core.track_filter import FilterConfig, LaneBelief, TrackFilter, expected_lane, predict

LOOKAHEAD = 1.1
CFG = FilterConfig()


def camera_view(pose, rng=None, lanes=(1, 0), sigma=(.008, .01)):
    """Lanes seen from the true pose, ordered left to right."""
    seen = []
    for lane in lanes:
        z = expected_lane(np.array([*pose, 0.]), lane*CFG.lane_spacing, LOOKAHEAD)[0]
        seen.append(tuple(z+(rng.normal(0, sigma) if rng is not None else 0.)))
    return seen


def drive(speed=.3, seconds=30., bias=.0, slip=0., delay=.08, camera=True, turn=lambda t: 0., seed=0,
          start=(0., 0., 0.), config=CFG):
    """True robot plus biased odometry at 50 Hz and delayed images at 25 Hz."""
    rng = np.random.default_rng(seed)
    f = TrackFilter(config)
    f.start(0.)
    pose = np.array(start, float)
    waiting, errors, dt = [], [], .02
    for i in range(1, int(seconds/dt)+1):
        t = i*dt
        omega = turn(t)
        middle = pose[2]+omega*dt/2
        pose = pose+[speed*dt*np.cos(middle), speed*dt*np.sin(middle), omega*dt]
        turned = (omega+bias)*dt+rng.normal(0, 2e-4)
        f.add_odometry(t, [speed*dt*(1+slip), 0., turned])
        if camera and i % 2 == 0:
            waiting.append((t+delay, t, camera_view(pose, rng)))
        while waiting and waiting[0][0] <= t:
            _, stamp, lanes = waiting.pop(0)
            f.add_lanes(stamp, LOOKAHEAD, lanes)
        errors.append(f.mean[:3]-pose)
    return f, np.array(errors), pose


def test_camera_removes_the_drift_that_odometry_alone_keeps():
    bias = .01
    _, blind, _ = drive(bias=bias, camera=False)
    f, corrected, _ = drive(bias=bias)
    assert abs(blind[-1, 1]) > .5            # 9 m of odometry alone leaves the lane
    assert np.abs(corrected[250:, 1]).max() < .015
    assert np.abs(corrected[250:, 2]).max() < .03
    assert f.mean[3] == pytest.approx(bias, abs=.004)  # the bias was learned


def test_distance_along_the_road_is_not_corrected_and_says_so():
    f, errors, _ = drive(slip=.02)
    assert errors[-1, 0] == pytest.approx(.02*9, abs=.02)
    assert f.cov[0, 0] > 50*f.cov[1, 1]


def test_delayed_images_are_used_at_the_time_they_were_taken():
    # Weaving makes an 80 ms old image clearly wrong for the current time.
    _, errors, _ = drive(turn=lambda t: .8*np.cos(2.5*t), delay=.08, seconds=20.)
    assert np.abs(errors[250:, 1]).max() < .025


def test_false_lane_is_rejected():
    f, _, _ = drive(seconds=5.)
    before = f.mean.copy()
    assert not f.add_lanes(f.stamp, LOOKAHEAD, [(.17, .3)])
    np.testing.assert_allclose(f.mean, before)


def test_wrong_start_offset_is_recovered():
    _, errors, _ = drive(start=(0., .05, -.06), seconds=6.)
    assert np.abs(errors[-50:, 1]).max() < .015


@pytest.mark.parametrize("lane", [0, 1])
def test_belief_names_the_lane_from_its_neighbours(lane):
    belief = LaneBelief(2, 0)
    for _ in range(30):
        belief.see(left_visible=lane == 0, right_visible=lane == 1)
    assert belief.lane == lane and belief.p[lane] > .95


def test_robot_placed_in_the_other_lane_is_noticed():
    f, _, pose = drive(start=(0., .40, 0.), seconds=4.)
    assert f.belief.lane == 1
    assert f.mean[1] == pytest.approx(pose[1], abs=.02)


def test_predict_jacobian_matches_numbers():
    mean, motion, dt, step = np.array([1., .1, .2, .01]), np.array([.02, .001, .03]), .02, 1e-6
    zero = FilterConfig(distance_noise=0., slip_noise=0., heading_noise=0., heading_drift=0., bias_drift=0.)
    f = np.column_stack([(predict(mean+step*e, np.eye(4), motion, dt, zero)[0] -
                          predict(mean-step*e, np.eye(4), motion, dt, zero)[0])/(2*step) for e in np.eye(4)])
    np.testing.assert_allclose(predict(mean, np.eye(4), motion, dt, zero)[1], f @ f.T, atol=1e-6)


def test_camera_jacobian_matches_numbers():
    mean, step = np.array([1., .1, .2, .01]), 1e-6
    numeric = np.column_stack([(expected_lane(mean+step*e, .4, LOOKAHEAD)[0] -
                                expected_lane(mean-step*e, .4, LOOKAHEAD)[0])/(2*step) for e in np.eye(4)])
    np.testing.assert_allclose(expected_lane(mean, .4, LOOKAHEAD)[1], numeric, atol=1e-6)


@pytest.mark.parametrize("heading", [0., .6, -.6])
@pytest.mark.parametrize("before,after", [(.19, .205), (.19, .215), (.19, .24), (.21, .195), (.21, .16)])
def test_camera_correction_across_the_middle_keeps_the_position(before, after, heading):
    """The estimate crosses between the lanes because of the image, not because of the wheels."""
    for seed in range(5):
        rng = np.random.default_rng(seed)
        f = TrackFilter()
        f.mean = np.array([0., before, heading, 0.])
        f.belief = LaneBelief(2, f.nearest_lane)
        f.start(0.)
        for i in range(1, 60):
            f.add_odometry(i*.03, [0., 0., 0.])
            f.add_lanes(i*.03, LOOKAHEAD, camera_view((0., after, heading), rng))
            assert abs(f.mean[1]-after) < .05


@pytest.mark.parametrize("extra", [.4, -.4])
def test_second_lane_beside_a_one_lane_course_is_ignored(extra):
    track = TrackFilter(FilterConfig(lane_count=1))
    track.start(0.)
    for k in range(1, 40):
        track.add_odometry(k*.05, [.01, 0., 0.])
        lanes = sorted([(-.03, 0.), (-.03+extra, 0.)], reverse=True)
        assert track.add_lanes(k*.05, .8, lanes)
    assert track.mean[1] == pytest.approx(.03, abs=.01)
