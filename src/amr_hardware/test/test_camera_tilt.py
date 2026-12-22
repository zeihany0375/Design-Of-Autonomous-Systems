import cv2
import numpy as np
import pytest

from amr_hardware.camera_tilt import tilt
from amr_perception.core.lane import LaneConfig
from amr_test_fixtures import camera
from amr_test_fixtures.model import Rig

HEIGHT = .0552
CONFIG = LaneConfig(threshold_mode="auto", tape_width=.018)


def picture(degrees, tapes=(.2, -.2), sideways=0., turned=0.):
    rig = Rig(camera_xyz=(.158, 0, HEIGHT), camera_pitch=np.radians(degrees), base_height=0., hfov_deg=62.)
    image = np.full((480, 640, 3), 190, np.uint8)
    c, s = np.cos(np.radians(turned)), np.sin(np.radians(turned))
    for tape in tapes:
        along, across = np.array([.3, 6, 6, .3]), tape+sideways+np.array([-1, -1, 1, 1])*.009
        corners = np.column_stack((along*c-across*s, along*s+across*c, np.zeros(4)))
        cv2.fillConvexPoly(image, np.rint(camera.project(corners, rig)*16).astype(np.int32), (25,)*3, cv2.LINE_AA, 4)
    noise = np.random.default_rng(443).normal(0, 6, image.shape)
    return np.clip(cv2.GaussianBlur(image, (3, 3), 0)+noise, 0, 255).astype(np.uint8), camera.intrinsics(rig)


@pytest.mark.parametrize("degrees", [7., 10., 12.4])
@pytest.mark.parametrize("sideways,turned", [(0, 0), (.05, 0), (0, 4), (-.04, -5)])
def test_tilt_does_not_need_an_exact_robot_position(degrees, sideways, turned):
    angle, height = tilt(*picture(degrees, sideways=sideways, turned=turned), HEIGHT, CONFIG)
    assert angle == pytest.approx(degrees, abs=.15)
    assert height == pytest.approx(HEIGHT, rel=.03)


def test_uses_neighbouring_tapes_on_the_two_lane_track():
    angle, _ = tilt(*picture(10., tapes=(.6, .2, -.2)), HEIGHT, CONFIG)
    assert angle == pytest.approx(10., abs=.15)


@pytest.mark.parametrize("tapes", [(), (.2,), (.3, -.3)])
def test_no_answer_without_a_correct_lane(tapes):
    assert tilt(*picture(10., tapes=tapes), HEIGHT, CONFIG) is None
