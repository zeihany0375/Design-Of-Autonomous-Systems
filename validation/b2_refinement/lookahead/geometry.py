"""Independent pinhole visibility and deterministic transition fixtures."""

from dataclasses import dataclass

import cv2
import numpy as np

from mct443s_navigation.fixtures import camera
from mct443s_navigation.fixtures.lane_cases import make_cases


@dataclass
class Scene:
    name: str
    image: np.ndarray
    centers: tuple
    yaw: float
    near: float = 0.23
    far: float = 5.
    lateral: float | None = None


def stripes(centers, spacing):
    return sorted({round(center + side * spacing / 2, 9)
                   for center in centers for side in (-1, 1)}, reverse=True)


def cases(rig):
    clean = ("centered", "displaced", "heading", "offset_right", "heading_right", "two_lanes")
    return [Scene(name, image, tuple(centers), yaw,
                  near=0.14 if name in camera.SCENES else 0.23,
                  far=1.18 if name == "track_end" else 5.)
            for name, (image, centers, yaw) in make_cases(rig).items()], clean


def transition(rig, lateral, yaw_deg):
    yaw = np.deg2rad(yaw_deg)
    centers = (rig.lane_width / 2 - lateral, -rig.lane_width / 2 - lateral)
    image = np.full((rig.height, rig.width, 3), 235, dtype=np.uint8)
    c, s = np.cos(yaw), np.sin(yaw)
    # 10 m of straight tape centered around the robot's longitudinal station.
    # Clip the floor polygons to the positive optical half-space before projection.
    rotation = camera.optical_rotation(rig)
    origin = np.array(rig.camera_xyz)
    for offset in stripes(centers, rig.lane_width):
        forward = np.array([-5., 5., 5., -5.])
        lateral_edges = offset + np.array([-1, -1, 1, 1]) * rig.tape_width / 2
        xyz = np.column_stack((c * forward - s * lateral_edges, s * forward + c * lateral_edges,
                               np.full(4, -rig.base_height)))
        points = (xyz - origin) @ rotation
        clipped = []
        for a, b in zip(points, np.roll(points, -1, axis=0)):
            if a[2] >= 0.01:
                clipped.append(a)
            if (a[2] >= 0.01) != (b[2] >= 0.01):
                clipped.append(a + (b - a) * (0.01 - a[2]) / (b[2] - a[2]))
        if clipped:
            homogeneous = np.asarray(clipped) @ camera.intrinsics(rig).T
            pixels = np.rint(homogeneous[:, :2] / homogeneous[:, 2:]).astype(np.int32)
            cv2.fillConvexPoly(image, pixels, (18, 18, 18))
    return Scene(f"offset_{lateral:+.2f}_yaw_{yaw_deg:+03d}", image, centers, yaw, -5., 5., lateral)


def intersect(*intervals):
    if any(interval is None for interval in intervals):
        return None
    low = max(interval[0] for interval in intervals)
    high = min(interval[1] for interval in intervals)
    return (low, high) if high >= low else None


def stripe_visibility(scene, offset, rig, config, useful=True):
    """Solve linear frustum inequalities for both tape edges at each base x."""
    c, s = np.cos(scene.yaw), np.sin(scene.yaw)
    focal = rig.width / (2 * np.tan(np.deg2rad(rig.hfov_deg) / 2))
    cx, cy = (rig.width - 1) / 2, (rig.height - 1) / 2
    top = int(rig.height * config.roi_top) if useful else 0
    bottom = int(rig.height * config.roi_bottom) - 1 if useful else rig.height - 1
    slope = s / c
    pitch_c, pitch_s = np.cos(rig.camera_pitch), np.sin(rig.camera_pitch)
    tx, ty, tz = rig.camera_xyz
    z = -rig.base_height - tz
    low, high = (config.min_x, config.max_x) if useful else (0., np.inf)
    for edge in (offset - rig.tape_width / 2, offset + rig.tape_width / 2):
        # Each pair stores coefficient and constant of a*x+b.
        station = np.array([1 / c, slope * edge])
        u = np.array([-slope, ty - edge / c])
        v = np.array([-pitch_s, pitch_s * tx - pitch_c * z])
        depth = np.array([pitch_c, -pitch_c * tx - pitch_s * z])
        constraints = (station - [0, scene.near], [0, scene.far] - station,
                       depth, focal * u + cx * depth,
                       (rig.width - 1 - cx) * depth - focal * u,
                       focal * v + (cy - top) * depth,
                       (bottom - cy) * depth - focal * v)
        for a, b in constraints:
            if a > 1e-12:
                low = max(low, -b / a)
            elif a < -1e-12:
                high = min(high, -b / a)
            elif b < 0:
                return None
    return (float(low), float(high)) if high >= low else None


def tape_pixels(scene, offset, x, rig):
    y = x * np.tan(scene.yaw)
    edges = [y + (offset + side * rig.tape_width / 2) / np.cos(scene.yaw)
             for side in (-1, 1)]
    pixels = camera.project([[x, edge, -rig.base_height] for edge in edges], rig)
    return float(np.linalg.norm(pixels[1] - pixels[0]))
