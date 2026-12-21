from dataclasses import replace

import numpy as np
import pytest

from mct443s_navigation.core.kinematics import Geometry, arc, base_pose, base_twist, quaternion, wheel_positions
from mct443s_navigation.core.inertial import BiasCalibration, ImuBuffer, imu_sample
from mct443s_navigation.fixtures.motion import trajectory, wheel_samples


@pytest.mark.parametrize("scene",["stationary","straight","rotation","curve"])
def test_independent_b1_trajectory(scene):
    case=Geometry()
    times=np.arange(101)/50
    q=wheel_samples(scene,times)
    pose=np.array([-case.offset,0.,0.])
    for a,b in zip(q,q[1:]):
        (ds,angle),_=case.increment(a,b,.02)
        pose,_,_=arc(pose,ds,angle)
    truth=trajectory(scene,2.)
    np.testing.assert_allclose(base_pose(pose,case.offset)[0], [*truth["base_m"],truth["yaw_rad"]],atol=1e-10)


def test_signs_continuous_wrapping_and_twist():
    assert wheel_positions(["R","L"],[1.,-1.],"L","R").tolist()==[-1.,1.]
    with pytest.raises(ValueError):
        wheel_positions(["L","L"],[0,0],"L","R")
    cfg=Geometry(wrapped=True)
    assert cfg.increment([-3.1,3.1],[3.1,-3.1],.02)[0][0]>0
    with pytest.raises(ValueError):
        cfg.increment([0,0],[0,0],.09)
    assert base_twist(0.,1.,.057226)[0].tolist()==[0.,.057226,1.]
    assert np.linalg.norm(quaternion(19.))==pytest.approx(1.)


@pytest.mark.parametrize("ticks", [0, 600])
def test_zero_motion_noise_matches_previous_covariance(ticks):
    geometry = Geometry(ticks=ticks, radius_left=.033, radius_right=.035)
    delta = np.array([-.2, .1])
    scale = np.array([-.033, .035])
    jacobian = np.array([[.5, .5], [-1 / geometry.track, 1 / geometry.track]])
    variance = np.full(2, geometry.wheel_sigma_m ** 2)
    if ticks:
        variance += (scale * 2 * np.pi / ticks) ** 2 / 6
    actual, covariance = geometry.increment(np.zeros(2), delta, .02)
    np.testing.assert_array_equal(actual, jacobian @ (scale * delta))
    np.testing.assert_array_equal(covariance, (jacobian * variance) @ jacobian.T)


def test_motion_variance_is_zero_at_rest_and_increases_with_absolute_travel():
    geometry = Geometry(ticks=600)
    enabled = replace(geometry, motion_noise_per_m=1e-5)
    zero = np.zeros(2)
    stationary, stationary_cov = geometry.increment(zero, zero, .02)
    actual, actual_cov = enabled.increment(zero, zero, .02)
    np.testing.assert_array_equal(actual, stationary)
    np.testing.assert_array_equal(actual_cov, stationary_cov)
    short = np.array([-.1, .1])
    base_increment, base_cov = geometry.increment(zero, short, .02)
    noisy_increment, short_cov = enabled.increment(zero, short, .02)
    _, reverse_cov = enabled.increment(zero, -short, .02)
    _, long_cov = enabled.increment(zero, 2 * short, .02)
    np.testing.assert_array_equal(noisy_increment, base_increment)
    np.testing.assert_array_equal(short_cov, reverse_cov)
    assert np.all(np.diag(short_cov) > np.diag(base_cov))
    np.testing.assert_allclose(long_cov - base_cov, 2 * (short_cov - base_cov), atol=1e-17)


@pytest.mark.parametrize("delta", [(-.3, .6), (.6, -.3), (0., -.4)])
def test_unequal_travel_adds_expected_translation_yaw_covariance(delta):
    geometry = Geometry(radius_left=.033, radius_right=.037, ticks=600)
    coefficient = 1e-5
    enabled = replace(geometry, motion_noise_per_m=coefficient)
    _, base_cov = geometry.increment(np.zeros(2), delta, .02)
    _, covariance = enabled.increment(np.zeros(2), delta, .02)
    left, right = coefficient * np.abs(np.asarray(delta) * [.033, .037])
    track = geometry.track
    cross = (right - left) / (2 * track)
    expected = [[(left + right) / 4, cross],
                [cross, (left + right) / track ** 2]]
    np.testing.assert_allclose(covariance - base_cov, expected, atol=1e-17)
    assert np.isfinite(covariance).all()
    np.testing.assert_allclose(covariance, covariance.T, atol=1e-17)
    assert np.linalg.eigvalsh(covariance).min() >= 0


@pytest.mark.parametrize("value", [-1e-5, np.nan, np.inf, -np.inf])
def test_invalid_motion_noise_coefficient(value):
    with pytest.raises(ValueError):
        Geometry(motion_noise_per_m=value)


def test_additional_variance_is_additive_over_monotonic_travel():
    geometry = Geometry(ticks=600)
    enabled = replace(geometry, motion_noise_per_m=1e-5)
    jacobian_inverse = np.array([[1., -geometry.track / 2], [1., geometry.track / 2]])

    def additional_wheel_covariance(start, end, dt):
        _, baseline = geometry.increment(start, end, dt)
        _, actual = enabled.increment(start, end, dt)
        return jacobian_inverse @ (actual - baseline) @ jacobian_inverse.T

    final = np.array([-.8, .4])
    trial = additional_wheel_covariance(np.zeros(2), final, .08)
    fractions = np.array([0., .1, .4, .6, 1.])
    split = sum(additional_wheel_covariance(a * final, b * final, (b - a) * .08)
                for a, b in zip(fractions, fractions[1:]))
    np.testing.assert_allclose(split, trial, atol=1e-17)
    np.testing.assert_allclose(trial, np.diag(1e-5 * np.abs(final) * .034), atol=1e-17)


def test_rotation_and_timestamp_alignment():
    buffer=ImuBuffer()
    r=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
    sample=imu_sample(.01,[0,2,0],[0,9.81,0],np.diag([1.,2.,3.]),r)
    assert sample.yaw_rate==2 and sample.variance==2
    for t in (0.,.01,.02,.03):
        assert buffer.add(imu_sample(t,[0,0,1+t],[0,0,9.81],np.eye(3)*.01,np.eye(3)))
    assert not buffer.add(sample)
    angle,var,_=buffer.interval(.005,.025)
    assert angle==pytest.approx(.0203) and 0<var<.01*.02**2
    assert buffer.interval(.005,.035) is None


def test_stationary_calibration_rejects_constant_external_rotation():
    cal=BiasCalibration(duration=1.)
    for i in range(105):
        s=imu_sample(i*.01,[0,0,.2],[0,0,9.81],np.eye(3)*.01,np.eye(3))
        cal.observe([0,0],[s],.01)
    assert not cal.valid
    for i in range(105,215):
        s=imu_sample(i*.01,[0,0,.02],[0,0,9.81],np.eye(3)*.01,np.eye(3))
        cal.observe([0,0],[s],.01)
    assert cal.valid and cal.bias==pytest.approx(.02)
