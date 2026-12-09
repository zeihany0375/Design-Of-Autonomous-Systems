from dataclasses import replace

import numpy as np
import pytest

from mct443s_navigation.fixtures import camera, lidar, motion
from mct443s_navigation.fixtures.model import Rig


def test_pinhole_projection():
    rig = replace(Rig(), camera_xyz=(0, 0, 0), camera_pitch=0)
    pixels = camera.project([[1, 0, 0], [1, -np.tan(np.pi / 6), 0],
                             [2, 0, -0.2]], rig)
    assert pixels[0] == pytest.approx([319.5, 239.5])
    assert pixels[1] == pytest.approx([639.5, 239.5])
    assert pixels[2, 1] > 239.5


@pytest.mark.parametrize("scene,count", [("centered", 2), ("displaced", 2), ("heading", 2),
                                         ("two_lanes", 3), ("empty", 0)])
def test_camera_geometry(scene, count):
    image, truth = camera.render(scene)
    assert np.array_equal(image, camera.render(scene)[0])
    assert len(truth["boundary_offsets_m"]) == count
    if count == 0:
        assert np.all(image == 235)
        return
    assert np.diff(truth["boundary_offsets_m"]) == pytest.approx([0.4] * (count - 1))
    # Probe each marking at visible floor positions using the configured projection.
    yaw = truth["yaw_rad"]
    for offset in truth["boundary_offsets_m"]:
        samples = np.linspace(0.17, 1.5, 200)
        points = np.column_stack((samples * np.cos(yaw) - offset * np.sin(yaw),
                                  samples * np.sin(yaw) + offset * np.cos(yaw),
                                  np.full_like(samples, truth["floor_z_m"])))
        pixels = camera.project(points, Rig()).round().astype(int)
        inside = [(u, v) for u, v in pixels if 1 <= u < 639 and 1 <= v < 479]
        assert inside
        assert any(image[v, u, 0] == 18 for u, v in inside)


def test_lidar_geometry():
    rig = Rig()
    angles, ranges, truth = lidar.scan("ahead")
    assert len(ranges) == 450
    assert angles[1] - angles[0] == pytest.approx(np.deg2rad(0.8))
    assert ranges[225] == pytest.approx(1.2 - 0.15 - 0.07822)
    assert truth["clearance_m"] == pytest.approx(0.9)
    assert np.array_equal(ranges, lidar.scan("ahead")[1])
    assert np.isposinf(lidar.scan("clear")[1]).all()
    assert lidar.scan("beside")[2]["clearance_m"] is None
    assert np.isfinite(lidar.scan("beside")[1]).any()
    assert lidar.scan("multiple")[2]["clearance_m"] == pytest.approx(0.56)
    invalid = lidar.scan("invalid")[1]
    assert np.isnan(invalid[0]) and invalid[1] < rig.scan_min and invalid[2] > rig.scan_max
    assert np.isfinite(lidar.scan("spike")[1]).sum() == 1
    for scene in ("ahead", "beside", "multiple"):
        values = lidar.scan(scene)[1]
        assert np.all((values[np.isfinite(values)] >= rig.scan_min) &
                      (values[np.isfinite(values)] <= rig.scan_max))


@pytest.mark.parametrize("scene,axle,base,yaw", [
    ("stationary", [-0.057226, 0], [0, 0], 0),
    ("straight", [0.942774, 0], [1, 0], 0),
    ("rotation", [-0.057226, 0], [-0.057226, 0.057226], np.pi / 2),
    ("curve", [0.942774, 1], [0.942774, 1.057226], np.pi / 2),
])
def test_analytic_endpoints(scene, axle, base, yaw):
    truth = motion.trajectory(scene, 2.)
    assert truth["axle_m"] == pytest.approx(axle)
    assert truth["base_m"] == pytest.approx(base)
    assert truth["yaw_rad"] == pytest.approx(yaw)


def test_motion_sensor_conventions_and_seed():
    straight = motion.measurements("straight")
    assert straight["joint_rad"][-1] == pytest.approx([-1/0.034, 1/0.034])
    assert straight["accel_mps2"][-1] == pytest.approx([0, 0, 9.80665])
    turn = motion.measurements("rotation")
    assert np.all(turn["joint_rad"][-1] > 0)
    assert turn["gyro_radps"][-1, 2] == pytest.approx(np.pi / 4)
    assert turn["accel_mps2"][-1, 0] == pytest.approx(- (np.pi / 4)**2 * 0.05665151)
    rig = replace(Rig(), gyro_noise=0.01, accel_noise=0.1, ticks_per_turn=256)
    noisy = motion.measurements("straight", rig, seed=42)
    for key in noisy:
        assert np.array_equal(noisy[key], motion.measurements("straight", rig, seed=42)[key])
    assert not np.array_equal(noisy["gyro_radps"], motion.measurements("straight", rig, 43)["gyro_radps"])
    ticks = noisy["joint_rad"] / (2 * np.pi / 256)
    assert ticks == pytest.approx(np.rint(ticks))
