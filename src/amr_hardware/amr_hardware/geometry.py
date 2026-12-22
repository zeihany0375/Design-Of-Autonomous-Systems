"""Robot dimensions and sensor positions, read from config/robot_geometry.yaml.

This file is the only place where they are written down. A value that nobody has
measured is null there, and a launch that needs it stops with a clear message.
"""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

FRAMES = {"camera": "camera_optical_frame", "lidar": "LiDAR_Link", "imu": "imu_link"}


def load_geometry(path, sensors=("camera", "lidar", "imu"), drive=False):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    missing = [name for name in ("wheel_radius_m", "track_width_m", "front_m", "rear_m", "width_m")
               if data["robot"].get(name) is None]
    if drive and data["drive"].get("left_motor") not in ("M1", "M2"):
        missing.append("drive.left_motor (M1 or M2)")
    for sensor in sensors:
        for key in ("xyz_from_axle_m", "rpy_deg"):
            missing += [f"{sensor}.{key}[{i}]" for i, v in enumerate(data[sensor][key]) if v is None]
    if missing:
        raise ValueError(f"Not measured yet: {', '.join(missing)}. Measure and enter it in {path}")
    return data


def sensor_pose(geometry, sensor):
    """[x, y, z, qx, qy, qz, qw] of a sensor in base_footprint (floor point under the axle centre)."""
    xyz = np.array(geometry[sensor]["xyz_from_axle_m"], float)
    xyz[2] += geometry["robot"]["wheel_radius_m"]  # the table is relative to the axle, not the floor
    rotation = Rotation.from_euler("xyz", geometry[sensor]["rpy_deg"], degrees=True)
    if sensor == "camera":  # optical axes: x right, y down, z forward
        rotation = rotation*Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    if not np.isfinite(xyz).all() or xyz[2] <= 0:
        raise ValueError(f"{sensor} must be above the floor")
    return xyz.tolist()+rotation.as_quat().tolist()


def wheel_parameters(geometry):
    """Parameters of esp32_bridge. Without a known left motor it only publishes the IMU."""
    drive = geometry["drive"]
    return dict(left_motor=drive["left_motor"] or "", left_direction=drive["left_direction"],
                right_direction=drive["right_direction"],
                counts_per_turn=geometry["robot"]["encoder_counts_per_wheel_turn"])


def transform_arguments(pose, child, parent="base_footprint"):
    """Command line of tf2_ros static_transform_publisher."""
    args = []
    for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), pose):
        args += ["--"+key, str(value)]
    return args+["--frame-id", parent, "--child-frame-id", child]


def default_file():
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("amr_hardware"))/"config/robot_geometry.yaml"
