"""Additional deterministic test images with independent floor geometry."""

import cv2
import numpy as np

from . import camera
from .model import Rig


def make_cases(rig=Rig()):
    cases = {}
    for name in camera.SCENES:
        image, truth = camera.render(name, rig)
        cases[name] = image, truth["center_offsets_m"], truth["yaw_rad"]

    def add(name, centers, yaw=0., intervals=((0.23, 5.),), offsets=None):
        image = np.full((rig.height, rig.width, 3), 235, np.uint8)
        spacing = rig.lane_width + (rig.tape_width if rig.lane_width_convention == "inner_edges" else 0)
        if offsets is None:
            offsets = sorted({round(center + side * spacing / 2, 9)
                              for center in centers for side in (-1, 1)})
        c, s = np.cos(yaw), np.sin(yaw)
        for boundary in offsets:
            for near, far in intervals:
                lateral = boundary + np.array([-1, -1, 1, 1]) * rig.tape_width / 2
                forward = np.array([near, far, far, near])
                points = np.column_stack((c * forward - s * lateral, s * forward + c * lateral,
                                          np.full(4, -rig.base_height)))
                pixels = np.round(camera.project(points, rig)).astype(np.int32)
                cv2.fillConvexPoly(image, pixels, (18, 18, 18))
        cases[name] = image, centers, yaw
        return image

    add("offset_right", (-0.10,))
    add("heading_right", (0.,), -0.12)
    add("inside_left", (0., -0.40))
    add("inside_right", (0.40, 0.))
    add("between_lanes", (0.27, -0.13))
    add("missing_boundary", (), offsets=(0.20,))
    add("broken_tape", (0.,), intervals=((0.23, 0.84), (0.96, 5.)))
    add("track_end", (0.,), intervals=((0.23, 1.18),))
    add("partial_occlusion", (0.,))[108:132, :220] = 235
    add("shadow", (0.,))[100:180, :275] //= 3
    add("dark_object", ())[80:230, 100:210] = 18
    add("clutter_with_lane", (0.,))[140:195, 270:372] = 18
    add("brightness", (0.,))[:] //= 2
    add("low_light", (0.,))[:] //= 3
    uneven = add("uneven_light", (0.,))
    uneven[:] = (uneven * np.linspace(0.47, 1., rig.width)[None, :, None]).astype(np.uint8)
    noisy = add("noise", (0.,))
    rng = np.random.default_rng(443)
    noisy[:] = np.clip(noisy.astype(float) + rng.normal(0, 20, noisy.shape), 0, 255).astype(np.uint8)
    return cases


def expected_geometry(centers, yaw, lookahead, spacing=0.40):
    center_y = np.tan(yaw) * lookahead + np.array(sorted(centers, reverse=True)) / np.cos(yaw)
    half = spacing / (2 * np.cos(yaw))
    return np.column_stack((center_y + half, center_y - half, center_y,
                            np.full_like(center_y, yaw)))
