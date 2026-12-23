import numpy as np
import pytest

from amr_localization.core.estimation import Estimator, Settings, correct, integrate_filter
from amr_localization.core.inertial import Imu
from amr_localization.core.kinematics import Geometry, arc, base_pose
from amr_localization.core.motion_history import History, Motion
from amr_localization.core.sensor_alignment import Alignment
from amr_test_fixtures.estimation_cases import recording


def sample(time, rate):
    return Imu(time, rate, np.array([0., 0., 9.81]), .0001)


def fused(method, alpha=.7, motion_noise_per_m=0.0):
    estimator = Estimator(Geometry(motion_noise_per_m=motion_noise_per_m),
                          Settings(method=method, alpha=alpha))
    estimator.cal.valid = True
    estimator.cal.bias = .01
    estimator.step(1., [0., 0.])
    for i in range(1, 21):
        end = 1. + i*.02
        samples = [sample(end-.02, .32), sample(end, .34)]
        motion = estimator.step(end, [-.15*i, .11*i], (.0066, 2e-8, samples))
    return estimator, motion


@pytest.mark.parametrize(("alpha", "endpoint"), [(0., "M1"), (1., "M2")])
def test_fixed_fusion_reduces_to_endpoint(alpha, endpoint):
    _, actual = fused("M3", alpha)
    _, expected = fused(endpoint)
    np.testing.assert_allclose(actual.pose, expected.pose, atol=1e-12)
    np.testing.assert_allclose(actual.twist, expected.twist, atol=1e-12)


@pytest.mark.parametrize("method", [f"M{i}" for i in range(1, 7)])
@pytest.mark.parametrize("coefficient", [0.0, 1e-5])
def test_covariances_and_validity(method, coefficient):
    estimator, motion = fused(method, motion_noise_per_m=coefficient)
    assert motion.status == "VALID" and motion.valid
    for matrix in (motion.pose_cov, motion.twist_cov):
        assert np.isfinite(matrix).all()
        np.testing.assert_allclose(matrix, matrix.T, atol=1e-12)
        assert np.linalg.eigvalsh(matrix).min() >= -1e-12
    if method == "M4":
        assert .05 <= estimator.evidence["gyro_weight"] <= .95
    if method in ("M5", "M6"):
        assert estimator.evidence["nis"] >= 0.
        assert 1 <= estimator.evidence["inflation"] <= 20.


def test_motion_noise_reaches_m2_distance_and_m4_gyro_weight():
    _, baseline = fused("M2")
    _, motion = fused("M2", motion_noise_per_m=1e-5)
    np.testing.assert_array_equal(motion.pose, baseline.pose)
    expected_speed_variance = 1e-5 * .034 * (.15 + .11) / (4 * .02 ** 2)
    assert motion.twist_cov[0, 0] - baseline.twist_cov[0, 0] == pytest.approx(expected_speed_variance)
    assert motion.twist_cov[2, 2] == baseline.twist_cov[2, 2]
    plain, _ = fused("M4")
    enabled, _ = fused("M4", motion_noise_per_m=1e-5)
    assert enabled.evidence["gyro_weight"] > plain.evidence["gyro_weight"]


def test_joseph_update_matches_scalar_posterior():
    x, p, residual, nis, gain = correct(np.array([1.]), np.array([[4.]]),
                                        np.array([3.]), np.array([[1.]]), np.array([[2.]]))
    assert x[0] == pytest.approx(7/3)
    assert p[0, 0] == pytest.approx(4/3)
    assert residual[0] == 2.
    assert nis == pytest.approx(2/3)
    assert gain[0, 0] == pytest.approx(2/3)


@pytest.mark.parametrize("omega", [0., 1e-9, -.9])
def test_filter_jacobian_by_finite_differences(omega):
    x = np.array([.3, .1, .4, .25, omega, .02])
    _, jac, _ = integrate_filter(x, .02)
    basis = np.eye(len(x))*1e-6
    numerical = np.column_stack([(integrate_filter(x+d, .02)[0] -
                                 integrate_filter(x-d, .02)[0])/2e-6 for d in basis])
    np.testing.assert_allclose(jac, numerical, atol=1e-9)


def test_alignment_wait_fallback_and_latched_wheel_loss():
    estimator = Estimator(settings=Settings(method="M2"))
    align = Alignment(estimator)
    estimator.cal.valid = True
    assert align.wheel(1., [0., 0.], 1.)
    assert not align.drain(1.)
    assert align.imu(sample(1., .1), 1.)
    assert align.imu(sample(1.01, .1), 1.01)
    assert align.wheel(1.02, [-.1, .1], 1.02)
    assert not align.wheel(1.02, [-.1, .1], 1.02)
    assert not align.drain(1.022)
    assert align.imu(sample(1.02, .1), 1.024)
    assert not align.imu(sample(1.015, .1), 1.024)
    assert align.drain(1.024)[0][0].status == "VALID"
    assert align.wheel(1.04, [-.2, .2], 1.04)
    assert align.drain(1.06)[0][0].status == "DEGRADED"
    assert not align.drain(1.15)
    assert not estimator.continuous and estimator.status == "INVALID"
    assert align.wheel(1.16, [-.3, .3], 1.16)
    assert not align.drain(1.16)
    assert align.wheel(1.18, [-.4, .4], 1.18)
    assert not align.drain(1.20)[0][0].valid
    assert estimator.history.query(1.18) is None
    align.reset()
    assert estimator.status == "INITIALIZING" and estimator.continuous


@pytest.mark.parametrize("gap,valid", [(1.5, True), (2.5, False)])
def test_short_data_gap_is_bridged_without_losing_distance(gap, valid):
    estimator = Estimator(settings=Settings(method="M2", bridge_gap=2.))
    align = Alignment(estimator)
    estimator.cal.valid = True
    step = np.array([-.1, .1])  # 3.4 mm forward per 20 ms
    outputs = []
    for i in range(10):
        align.wheel(1+.02*i, step*i, 1+.02*i)
        outputs += align.drain(1.021+.02*i)
    before = outputs[-1][0].pose[0]
    assert not align.drain(1.5) and estimator.status == "INVALID"  # nothing is published during the gap
    for i in range(2):
        t = 1.18+gap+.02*i
        align.wheel(t, step*(30+i), t)
        outputs += align.drain(t+.021)
    assert outputs[-1][0].valid == valid
    if valid:
        assert outputs[-1][0].pose[0]-before == pytest.approx(22*.1*.034)


@pytest.mark.parametrize("moving", [False, True])
def test_gyro_calibrates_despite_data_gaps_but_only_at_rest(moving):
    estimator = Estimator(settings=Settings(method="M2", bridge_gap=2.))
    align = Alignment(estimator)
    for i in range(1200):  # 6 s with 60 ms missing every 0.5 s
        t = 1+.005*i
        if i % 100 < 12:
            continue
        align.imu(sample(t, .009), t)
        if i % 4 == 0:
            angle = .05*i if moving else 0.
            align.wheel(t, [-angle, angle], t)
        align.drain(t)
    assert estimator.cal.valid != moving
    if not moving:
        assert estimator.cal.bias == pytest.approx(.009)


def test_impossible_wheel_jump_is_never_bridged():
    estimator = Estimator(settings=Settings(method="M2", bridge_gap=2.))
    assert estimator.step(1., [0., 0.]) is None
    assert estimator.step(1.02, [50., 50.]) is None
    assert not estimator.step(1.04, [50., 50.]).valid


def test_history_interpolates_rigid_motion_and_rejects_gaps():
    geometry = Geometry()
    history = History()
    initial = np.array([-geometry.offset, 0., 0.])
    for stamp, fraction in [(1., 0.), (1.02, 1.), (1.07, 3.5)]:
        axle, _, _ = arc(initial, .01*fraction, .06*fraction)
        pose, _ = base_pose(axle, geometry.offset)
        history.add(Motion(stamp, pose, np.zeros(3), np.eye(3), np.eye(3), "VALID", "M1", True))
    axle, _, _ = arc(initial, .005, .03)
    np.testing.assert_allclose(history.query(1.01), base_pose(axle, geometry.offset)[0], atol=1e-12)
    assert history.between(1., 1.02) is not None
    assert history.query(1.05) is None and history.between(1.02, 1.07) is None
    assert history.query(.99) is None and history.query(1.08) is None


def test_fixture_repeats_seed_and_truth_stays_independent_of_sensor_faults():
    original = recording("curve", 42)
    repeat = recording("curve", 42)
    faulty = recording("curve", 42, slip=(.2, .1), gyro_fault=.3)
    np.testing.assert_array_equal(original.targets, faulty.targets)
    for first, second in zip(original.events, repeat.events):
        assert first[:3] == second[:3]
        if first[1] == "wheel":
            np.testing.assert_array_equal(first[3], second[3])
