from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from amr_hardware.geometry import load_geometry, sensor_pose

FILE = Path(__file__).resolve().parents[1]/"config/robot_geometry.yaml"


def test_unmeasured_camera_tilt_stops_the_launch(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    data["camera"]["rpy_deg"][1] = None
    path = tmp_path/"geometry.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="camera.rpy_deg"):
        load_geometry(path)
    load_geometry(path, ["lidar", "imu"])  # the other sensors can still be tested


def test_robot_does_not_start_before_the_left_motor_is_known(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    path = tmp_path/"geometry.yaml"
    for value in (None, "left"):
        data["drive"]["left_motor"] = value
        path.write_text(yaml.safe_dump(data))
        with pytest.raises(ValueError, match="left_motor"):
            load_geometry(path, drive=True)
        load_geometry(path)  # sensors can still be tested
    data["drive"]["left_motor"] = "M1"
    path.write_text(yaml.safe_dump(data))
    load_geometry(path, drive=True)


def test_measured_mounting_directions():
    geometry = load_geometry(FILE, ["lidar", "imu"])
    lidar, imu = sensor_pose(geometry, "lidar"), sensor_pose(geometry, "imu")
    # The robot front appears at +90 degrees in the LD06 scan.
    np.testing.assert_allclose(Rotation.from_quat(lidar[3:]).apply([0, 1, 0]), [1, 0, 0], atol=1e-9)
    # The IMU x axis points backward and its z axis points down.
    np.testing.assert_allclose(Rotation.from_quat(imu[3:]).apply([[1, 0, 0], [0, 0, 1]]), [[-1, 0, 0], [0, 0, -1]], atol=1e-9)
    assert lidar[2] == pytest.approx(.13)  # measured above the floor
