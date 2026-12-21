from dataclasses import replace
from io import StringIO

import numpy as np
import pytest

from gazebo_motion import imu_bracket_coverage, truth_rows
from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.kinematics import Geometry, arc, base_pose, wrap
from mct443s_navigation.fixtures.estimation_cases import recording
from motion_noise import (
    PROVISIONAL, align_truth, consistency, controlled_groups, fit_coefficient, identify,
    matched_metrics, wheel_residuals,
)


def test_truth_alignment_uses_axle_point_and_local_origin_across_yaw_wrap():
    offset = .057226
    initial = np.array([3., -1., 3.05])
    end = arc(initial, .16, .4)[0]
    base = np.array([base_pose(pose, offset)[0] for pose in (initial, end, end)])
    base[:, 2] = wrap(base[:, 2])
    matched = align_truth([1., 1.04, 1.3], base, [1., 1.02, 1.04, 1.2, 1.33], shift_m=-offset)
    expected = np.array([arc(np.zeros(3), s, yaw)[0] for s, yaw in ((0., 0.), (.08, .2), (.16, .4))])
    np.testing.assert_allclose(matched[:3], expected, atol=2e-15)
    assert np.isnan(matched[3:]).all()
    with pytest.raises(ValueError, match="first wheel"):
        align_truth([1., 1.04, 1.3], base, [.9, 1.02])


@pytest.mark.parametrize("travel,angle", [(-.05, 0.), (0., .30), (.05, -.4)])
def test_wheel_residual_uses_signed_arc_in_reverse_rotation_and_curve(travel, angle):
    geometry = Geometry(radius_left=.034, radius_right=.035)
    start = np.array([2., -1., 3.05])
    end = arc(start, travel, angle)[0]
    end[2] = wrap(end[2])
    expected = np.array([.001, -.002])
    ideal = travel + angle * geometry.track / 2 * np.array([-1, 1])
    signed = ideal - expected
    joints = [[0., 0.], signed / np.array([-.034, .035])]
    actual, exposure, lateral = wheel_residuals([start, end], joints, geometry)
    np.testing.assert_allclose(actual, expected, atol=8e-16)
    np.testing.assert_allclose(exposure, np.abs(signed))
    assert lateral == pytest.approx(0., abs=1e-15)


def test_lateral_displacement_is_reported_without_entering_wheel_travel():
    residual, travel, lateral = wheel_residuals([[0, 0, 0], [0, .1, 0]], [[0, 0], [0, 0]], Geometry())
    np.testing.assert_array_equal(residual, [0., 0.])
    np.testing.assert_array_equal(travel, [0., 0.])
    assert lateral == pytest.approx(.1)


def test_constraint_and_known_independent_increment_coefficient():
    assert fit_coefficient([1, 2], [PROVISIONAL, 2 * PROVISIONAL]) == pytest.approx(PROVISIONAL)
    assert fit_coefficient([1, 2], [-2e-5, -1e-5]) == 0.
    with pytest.raises(ValueError):
        fit_coefficient([0, 0], [1e-5, 2e-5])
    _, result = identify(controlled_groups(), "known")
    assert result["coefficient_m"] == pytest.approx(PROVISIONAL, rel=.15)
    low, high = result["paired_bootstrap_95_m"]
    assert 0 <= low < result["coefficient_m"] < high


def test_consistency_uses_correlated_pose_and_reports_singular_subspaces():
    error = np.array([[2., 1., .5]] * 4)
    correlated = [[4., 1., 0.], [1., 1., 0.], [0., 0., .25]]
    matrices = [correlated, np.diag([1., 1., 0.]), np.diag([1., 0., 1.]), np.eye(3) * np.nan]
    result = consistency(error, np.asarray(matrices))
    np.testing.assert_allclose(result[0], [4/3, 1., 7/3])
    np.testing.assert_allclose(result[1], [5., np.nan, np.nan], equal_nan=True)
    np.testing.assert_allclose(result[2], [np.nan, .25, np.nan], equal_nan=True)
    assert np.isnan(result[3]).all()


def test_gazebo_truth_stream_selects_world_entity_and_handles_omitted_zero_fields():
    source = StringIO('''{
      "header": {"stamp": {"nsec": 25000000}},
      "pose": [{"name": "base_footprint", "position": {}},
               {"name": "auto_car", "position": {"x": -2}, "orientation": {"z": 1}}]
    }
    {"header":{"stamp":{"sec":"1"}},"pose":[{"name":"auto_car","orientation":{"w":1}}]}
    ''')
    assert list(truth_rows(source, "auto_car")) == [(25000000, "auto_car", -2, 0., np.pi),
                                                  (1000000000, "auto_car", 0., 0., 0.)]
    assert imu_bracket_coverage([0, 10_000_000, 1_000_000_000], [0, 20_000_000]) == pytest.approx(200/3)


def test_b4_replay_is_reproducible_and_truth_is_evaluation_only():
    data = recording("motion_noise", 901, slip=(.06, .02), bias=.018)
    settings = Settings(method="M6")
    geometry = Geometry(ticks=600, motion_noise_per_m=PROVISIONAL)
    first, trace1 = matched_metrics(data, settings, geometry, data.targets[:, :3])
    changed_truth = data.targets + np.array([5., 8., .8, 0., 0.])
    second, trace2 = matched_metrics(replace(data, targets=changed_truth), settings, geometry, data.targets[:, :3])
    assert second == first
    assert first["matched_poses"] == first["frames"]
    for a, b in zip(trace1, trace2):
        np.testing.assert_array_equal(a, b)
