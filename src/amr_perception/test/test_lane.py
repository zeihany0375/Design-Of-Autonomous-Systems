from dataclasses import replace

import numpy as np
import pytest

from amr_perception.core.lane import Boundary, GroundCamera, LaneConfig, detect, fit, pair, prepare_directions
from amr_test_fixtures import camera
from amr_test_fixtures.lane_cases import expected_geometry, make_cases
from amr_test_fixtures.model import Rig


@pytest.fixture
def model():
    rig = Rig()
    return GroundCamera(camera.intrinsics(rig), camera.optical_rotation(rig), rig.camera_xyz)


def test_ground_intersections():
    rotation = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    model = GroundCamera([[100, 0, 50], [0, 100, 40], [0, 0, 1]], rotation, [0, 0, 0.1])
    config = replace(LaneConfig(), floor_z=0.)
    points = model.ground([[50, 50], [70, 50], [50, 40], [50, 35], [50, 41], [np.nan, 50]],
                          config)
    np.testing.assert_allclose(points, [[1, 0], [1, -0.2]], atol=1e-10)


@pytest.mark.parametrize("matrix", [np.zeros((3, 3)), np.eye(2), np.full((3, 3), np.nan)])
def test_invalid_calibration(matrix):
    with pytest.raises(ValueError, match="intrinsics"):
        GroundCamera(matrix, np.eye(3), [0, 0, 1])


@pytest.mark.parametrize("name,count", [("centered", 2), ("displaced", 2),
                                         ("heading", 2), ("two_lanes", 3), ("empty", 0),
                                         ("offset_right", 2), ("heading_right", 2)])
def test_clean_geometry(model, name, count):
    image, centers, yaw = make_cases()[name]
    evidence = {}
    result = detect(image, model, evidence=evidence)
    assert sum(line is not None for _, _, _, line in evidence["candidates"]) == count
    assert result.valid == bool(centers)
    expected = expected_geometry(centers, yaw, result.lookahead_m)
    assert len(result.lanes) == len(expected)
    for observed, truth in zip(result.lanes, expected):
        assert [observed.left_y_m, observed.right_y_m, observed.center_y_m] == pytest.approx(
            truth[:3], abs=0.03)
        assert observed.heading_error_rad == pytest.approx(truth[3], abs=np.deg2rad(3))
        assert observed.left_observed and observed.right_observed
        if name in ("displaced", "offset_right"):
            assert np.sign(observed.center_y_m) == np.sign(truth[2])
        if yaw:
            assert np.sign(observed.heading_error_rad) == np.sign(yaw)


@pytest.mark.parametrize("image", [None, np.empty((0, 3), np.uint8), np.zeros((5, 4, 4), np.uint8)])
def test_bad_image(model, image):
    assert not detect(image, model).valid


def test_missing_boundary(model):
    assert not detect(make_cases()["missing_boundary"][0], model).valid


def test_pairing_uses_perpendicular_width_and_rejects_extrapolation():
    config = replace(LaneConfig(), width_convention="inner_edges")
    slope = 1.
    separation = np.sqrt(2) * 0.419
    lines = [Boundary(slope, y, 0.5, 1.2, 0., 20)
             for y in (separation, 0., -0.7, -0.7-separation)]
    assert len(pair(lines, config)) == 2
    assert not pair(lines, replace(config, lookahead_m=0.3))


def test_tape_is_found_when_a_floor_joint_touches_its_end():
    """Seen on the robot: the far end of the right tape joined with a joint across the lane."""
    x = np.linspace(.5, 1.5, 101)
    y = np.full_like(x, -.15)
    y[x > 1.35] += np.linspace(0, .3, np.sum(x > 1.35))
    line = fit(np.column_stack((x, y)), LaneConfig())
    assert abs(line.y(.8)+.15) < .005 and abs(line.slope) < .01 and line.high < 1.4
    assert fit(np.column_stack((x, .3*np.sin(6*x))), LaneConfig()) is None  # a curve is still no tape


def test_nonzero_morphology_can_preserve_visible_tape(model):
    image = make_cases()["two_lanes"][0]
    config = replace(LaneConfig(), opening=3, closing=3)
    assert len(detect(image, model, config).lanes) == 2


@pytest.mark.parametrize("gain", [0.35, 0.6, 1.0])
def test_auto_threshold_follows_room_brightness(gain):
    """The same setting works from a dim room to a bright one. A fixed value does not."""
    rig = Rig()
    image, _ = camera.render("centered", rig)
    dim = np.clip(image*gain, 0, 255).astype(np.uint8)
    ground = GroundCamera(camera.intrinsics(rig), camera.optical_rotation(rig), rig.camera_xyz)
    result = detect(dim, ground, LaneConfig(threshold_mode="auto"))
    assert result.valid and abs(result.lanes[0].center_y_m) < .02


def test_auto_threshold_finds_nothing_on_a_plain_floor():
    rig = Rig()
    ground = GroundCamera(camera.intrinsics(rig), camera.optical_rotation(rig), rig.camera_xyz)
    noise = np.random.default_rng(1).normal(170, 12, (rig.height, rig.width)).clip(0, 255).astype(np.uint8)
    assert not detect(noise, ground, LaneConfig(threshold_mode="auto")).valid


def floor_picture(ground, y, heading, tapes, contrast=.12, shape=(480, 640), seed=0):
    """Faint tape on a speckled floor, seen by a robot at sideways position y with this heading."""
    rows, cols = np.mgrid[:shape[0], :shape[1]]
    points = ground.ground(np.column_stack((cols.ravel(), rows.ravel())),
                           LaneConfig(floor_z=0., min_x=.16, max_x=5.), keep_invalid=True)
    across = y+points[:, 0]*np.sin(heading)+points[:, 1]*np.cos(heading)
    dark = np.any([np.abs(across-tape) < .009 for tape in tapes], axis=0)
    noise = np.random.default_rng(seed).normal(0, 6, len(dark))
    return (110*(1-contrast*dark)+noise).clip(0, 255).astype(np.uint8).reshape(shape)


def test_all_directions_are_prepared_before_driving():
    from amr_perception.core import faint
    rig = Rig()
    ground = GroundCamera(camera.intrinsics(rig), camera.optical_rotation(rig), [.158, 0., .056])
    config = LaneConfig(floor_z=0., lookahead_m=.8, faint_tape=True)
    prepare_directions((480, 640, 3), ground, config)
    built = faint._view.cache_info().misses
    for direction in np.linspace(-.6, .6, 25):
        detect(np.zeros((480, 640), np.uint8), ground, config, direction=direction)
    assert faint._view.cache_info().misses == built


@pytest.mark.parametrize("side", [1, -1])
def test_lane_is_found_in_the_middle_of_a_lane_change(side):
    """The robot is between the lanes and turned by 20 deg. The search follows its expected direction."""
    rig, heading = Rig(), side*.35
    ground = GroundCamera(camera.intrinsics(rig), camera.optical_rotation(rig), [.158, 0., .056])
    config = LaneConfig(threshold_mode="auto", floor_z=0., lookahead_m=.8, tape_width=.018, faint_tape=True)
    image = floor_picture(ground, side*.2, heading, [side*t for t in (-.2, .2, .6)])
    assert not detect(image, ground, config).valid
    result = detect(image, ground, config, direction=-heading)
    centre = (side*.2-.8*np.sin(heading))/np.cos(heading)  # of the lane the robot is entering
    assert min(abs(lane.center_y_m-centre) for lane in result.lanes) < .02
    assert result.lanes[0].heading_error_rad == pytest.approx(-heading, abs=.03)
