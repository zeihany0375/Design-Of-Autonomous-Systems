"""Lane detection with the measured camera: its calibration, its pose and the upside-down sensor."""

from pathlib import Path

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from amr_hardware.calibration import load_info
from amr_hardware.camera_pose import find_tapes, solve
from amr_hardware.geometry import load_geometry, sensor_pose
from amr_perception.core.lane import GroundCamera, LaneConfig, detect

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT/"src/amr_hardware/config"
SETTINGS = yaml.safe_load((CONFIG/"lane_detection.yaml").read_text())["/**/lane_detection"]["ros__parameters"]
LANE = LaneConfig(**{k: v for k, v in SETTINGS.items() if k in LaneConfig.__dataclass_fields__})
INFO = load_info(ROOT/"hardware/calibration/imx219_full_20261222.yaml", (640, 480))
K, D = np.reshape(INFO.k, (3, 3)), np.array(INFO.d)


FIRST = [180., 16.5, -2.2], .056  # first measured pose, before the sideways lean was known


def ground_camera(pitch=0., yaw=0., lean=0., higher=0., start=None):
    """The camera in robot_geometry.yaml, with an error in degrees (or metres) added."""
    geometry = load_geometry(CONFIG/"robot_geometry.yaml", ["camera"])
    if start:
        geometry["camera"]["rpy_deg"] = list(start[0])
        geometry["camera"]["xyz_from_axle_m"][2] = start[1]-geometry["robot"]["wheel_radius_m"]
    geometry["camera"]["rpy_deg"][1] += pitch
    geometry["camera"]["rpy_deg"][2] += yaw
    geometry["camera"]["rpy_deg"][0] += lean
    geometry["camera"]["xyz_from_axle_m"][2] += higher
    pose = sensor_pose(geometry, "camera")
    return GroundCamera(K, Rotation.from_quat(pose[3:]).as_matrix(), pose[:3], D)


def photo(centre=0., turned=0., tapes=(.2, -.2), noise=5., camera=None, tile_gaps=(), blur=0.):
    """Raw image of straight tapes. centre is the lane centre to the left of the robot, in metres."""
    fine, camera = 3, camera or ground_camera()
    u, v = np.meshgrid((np.arange(640*fine)+.5)/fine-.5, (np.arange(480*fine)+.5)/fine-.5)
    rays = cv2.undistortPoints(np.column_stack((u.ravel(), v.ravel())).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    rays = np.column_stack((rays, np.ones(len(rays)))) @ camera.rotation.T
    with np.errstate(divide="ignore"):
        scale = np.where(rays[:, 2] < -1e-6, -camera.origin[2]/rays[:, 2], np.nan)
    x, y = (camera.origin[i]+rays[:, i]*scale for i in (0, 1))
    across = -x*np.sin(turned)+y*np.cos(turned)-centre
    tape = np.any([np.abs(across-t) < .009 for t in tapes], axis=0) & (x < 6)
    gap = np.any([np.abs(across-t) < .002 for t in tile_gaps], axis=0) & (x < 6)
    picture = np.where(tape, 43., np.where(gap, 95., 145.)).reshape(480*fine, 640*fine)
    picture = cv2.resize(picture, (640, 480), interpolation=cv2.INTER_AREA)
    picture = cv2.GaussianBlur(picture, (0, 0), blur) if blur else cv2.GaussianBlur(picture, (3, 3), 0)
    picture = picture+np.random.default_rng(443).normal(0, noise, (480, 640))
    return cv2.cvtColor(np.clip(picture, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)


def granite(number):
    """Real picture of the shiny granite hallway. The part above the floor is painted grey."""
    return cv2.imread(str(Path(__file__).with_name(f"granite_{number}.png")))


@pytest.mark.parametrize("number", [1, 2])
def test_finds_grey_tape_on_shiny_granite(number):
    lane, = lanes(granite(number), ground_camera())
    assert abs(lane.center_y_m) < .03 and abs(lane.left_y_m-lane.right_y_m-.40) < .03
    assert abs(np.degrees(lane.heading_error_rad)) < 2
    assert find_tapes(granite(number), K, D, LANE, [178.2, 16.9, -3.1], .0527) is not None


@pytest.mark.parametrize("number", [1, 2])
@pytest.mark.parametrize("pitch", [-1., -.5, 0., .5])
def test_bare_granite_is_not_a_lane(number, pitch):
    picture = granite(number)
    picture[280:385] = picture[175:280]  # floor from nearer the robot over the rows with tape
    assert not lanes(picture, ground_camera(pitch=pitch))


def lanes(image, camera):
    return detect(image, camera, LANE).lanes


@pytest.mark.parametrize("centre,turned", [(0, 0), (.08, 0), (-.08, 0), (0, .07), (0, -.07), (.05, -.05)])
def test_finds_the_lane_on_the_correct_side(centre, turned):
    found = lanes(photo(centre, turned), ground_camera())
    assert len(found) == 1
    expected = centre/np.cos(turned)+LANE.lookahead_m*np.tan(turned)
    assert found[0].center_y_m == pytest.approx(expected, abs=.01)
    assert found[0].heading_error_rad == pytest.approx(turned, abs=.015)


@pytest.mark.parametrize("error", [dict(pitch=-1.), dict(pitch=1.), dict(pitch=.5, lean=-1.6), dict(pitch=.5, lean=1.6)])
@pytest.mark.parametrize("centre", [-.05, 0., .05])
def test_survives_small_camera_angle_errors(error, centre):
    """Bumps tilt this short robot. The lane may shift a little but must not disappear."""
    found = lanes(photo(centre, camera=ground_camera(**error)), ground_camera())
    assert len(found) == 1 and abs(found[0].center_y_m-centre) < .035


def test_overlay_draws_floor_points_where_the_camera_sees_them():
    camera = ground_camera()
    floor = np.array([[.6, .1], [.8, -.2], [1.2, .2]])
    np.testing.assert_allclose(camera.ground(camera.pixels(floor, 0.), LANE), floor, atol=.02)


@pytest.mark.parametrize("centre", [-.12, -.05, 0., .05, .12])
def test_far_tape_in_a_blurred_picture_with_tile_gaps(centre):
    """As on the lab floor 2026-12-23: a grey tile gap ran along the lane, the left tape was thin and grey."""
    leaning = ground_camera(pitch=.5, lean=-1.6, start=FIRST)
    picture = photo(centre, camera=leaning, tile_gaps=(-.11, .02, .6), blur=1.2)
    found = lanes(picture, ground_camera(start=FIRST))
    assert len(found) == 1 and abs(found[0].center_y_m-centre) < .045


@pytest.mark.parametrize("error", [dict(pitch=.7), dict(pitch=-.7), dict(lean=1.), dict(lean=-1.)])
@pytest.mark.parametrize("centre", [-.1, 0., .1])
def test_blurred_picture_with_the_present_pose(error, centre):
    picture = photo(centre, camera=ground_camera(**error), tile_gaps=(-.11, .02), blur=1.2)
    found = lanes(picture, ground_camera())
    assert len(found) == 1 and abs(found[0].center_y_m-centre) < .035


def test_dark_objects_next_to_the_tape_are_ignored():
    camera, picture = ground_camera(), photo()
    for x, y, size in ((1.6, .07, (3, 3)), (.75, -.33, (25, 6))):  # speck between the tapes, object beside them
        u, v = camera.pixels(np.array([[x, y]]), 0.)[0]
        cv2.ellipse(picture, (int(u), int(v)), size, 15, 0, 360, (45, 45, 45), -1)
    found = lanes(picture, camera)
    assert len(found) == 1 and abs(found[0].center_y_m) < .01
    present = load_geometry(CONFIG/"robot_geometry.yaml", ["camera"])["camera"]["rpy_deg"]
    left, right = find_tapes(picture, K, D, LANE, present, .056)
    assert left[:, 0] @ right[:, 0] < 0  # one tape on each side of the picture
    try:  # one position saved three times must never look reliable
        assert solve([(left, right)]*3, K, present, .056, .4).uncertainty_deg > .4
    except ValueError as error:
        assert "similar" in str(error)


@pytest.mark.parametrize("gaps", [(.2, -.2), (.24, -.16), (.17, -.23)])
@pytest.mark.parametrize("blur", [0., 1.2])
def test_tile_gaps_alone_are_not_a_lane(gaps, blur):
    assert not lanes(photo(tapes=(), tile_gaps=gaps, blur=blur), ground_camera())


def test_camera_pose_from_several_robot_positions():
    present = FIRST[0]
    true = ground_camera(pitch=.6, lean=-1.7, yaw=.8, higher=.003, start=FIRST)
    places = [(0, 0), (.05, .01), (-.05, -.01), (.03, 0), (-.03, 0)]
    pictures = [find_tapes(photo(c, t, camera=true), K, D, LANE, present, .056) for c, t in places]
    assert all(pictures)
    pose = solve(pictures, K, present, .056, .4)
    assert (pose.rpy_deg[0]-(present[0]-1.7)+180) % 360-180 == pytest.approx(0, abs=.25)
    assert pose.rpy_deg[1:] == pytest.approx((present[1]+.6, present[2]+.8), abs=.25)
    assert pose.height_m == pytest.approx(.059, abs=.001)
    assert pose.error_px < .5
    with pytest.raises(ValueError, match="at least"):
        solve(pictures[:2], K, present, .056, .4)
