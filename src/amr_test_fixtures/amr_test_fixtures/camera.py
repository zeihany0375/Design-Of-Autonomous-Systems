"""Render tape polygons with a pinhole camera."""

import cv2
import numpy as np

from .model import Rig


SCENES = {
    "centered": ((0.,), 0.),
    "displaced": ((0.10,), 0.),
    "heading": ((0.,), 0.12),
    "two_lanes": ((-0.5, 0.5), 0.),
    "empty": ((), 0.),
}


def intrinsics(rig):
    focal = rig.width / (2 * np.tan(np.deg2rad(rig.hfov_deg) / 2))
    return np.array([[focal, 0, (rig.width - 1) / 2],
                     [0, focal, (rig.height - 1) / 2], [0, 0, 1]])


def optical_rotation(rig):
    c, s = np.cos(rig.camera_pitch), np.sin(rig.camera_pitch)
    # Columns are optical right, down, forward expressed in base_link.
    return np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]])


def project(points, rig):
    optical = (np.asarray(points) - rig.camera_xyz) @ optical_rotation(rig)
    if np.any(optical[:, 2] <= 0):
        raise ValueError("Fixture vertices must be in front of the camera")
    homogeneous = optical @ intrinsics(rig).T
    return homogeneous[:, :2] / homogeneous[:, 2:]


def render(scene, rig=Rig()):
    centers, yaw = SCENES[scene]
    spacing = rig.lane_width
    if rig.lane_width_convention == "inner_edges":
        spacing += rig.tape_width
    elif rig.lane_width_convention != "center_to_center":
        raise ValueError("Unknown lane width convention")
    if scene == "two_lanes":
        centers = tuple(center * spacing for center in centers)
    boundaries = sorted({center + side * spacing / 2
                         for center in centers for side in (-1, 1)})
    image = np.full((rig.height, rig.width, 3), 235, np.uint8)
    c, s = np.cos(yaw), np.sin(yaw)
    for boundary in boundaries:
        offsets = np.array([-1, -1, 1, 1]) * rig.tape_width / 2 + boundary
        forward = np.array([0.14, 5., 5., 0.14])
        floor = np.column_stack((forward * c - offsets * s,
                                 forward * s + offsets * c,
                                 np.full(4, -rig.base_height)))
        pixels = np.rint(project(floor, rig)).astype(np.int32)
        cv2.fillConvexPoly(image, pixels, (18, 18, 18))
    truth = dict(center_offsets_m=centers, boundary_offsets_m=boundaries,
                 yaw_rad=yaw, floor_z_m=-rig.base_height,
                 intrinsic_matrix=intrinsics(rig).tolist(),
                 optical_to_base_rotation=optical_rotation(rig).tolist(),
                 camera_xyz_m=rig.camera_xyz, tape_width_m=rig.tape_width,
                 lane_width_m=rig.lane_width, width_convention=rig.lane_width_convention)
    return image, truth
