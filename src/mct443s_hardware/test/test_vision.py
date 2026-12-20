"""Offline optical, capture, calibration and bench scoring regressions."""

from pathlib import Path
import sys

import cv2
from cv_bridge import CvBridge
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from mct443s_hardware.calibration import effective_fov, fit, load_info
from mct443s_hardware.camera import messages
from mct443s_hardware.capture import acquisition_ns, controls, is_imx219
from mct443s_hardware.mount import optical_pose
from mct443s_navigation.fixtures.camera import optical_rotation
from mct443s_navigation.fixtures.model import Rig

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from src.mct443s_hardware.scripts.check_vision import score, timing  # noqa: E402


def test_optical_axes_and_no_mount_default(tmp_path):
    with pytest.raises(ValueError):
        optical_pose(Path(__file__).resolve().parents[1] / "config/mount.yaml")
    mount = tmp_path / "mount.yaml"
    mount.write_text("xyz_m: [0.06, -0.01, 0.11]\nrpy_deg: [0, 20, 0]")
    pose = optical_pose(mount)
    assert pose[:3] == [.06, -.01, .11]
    np.testing.assert_allclose(Rotation.from_quat(pose[3:]).as_matrix(),
                               optical_rotation(Rig(camera_pitch=np.radians(20))), atol=1e-10)


def test_request_timestamp_and_controls(monkeypatch):
    monkeypatch.setattr("time.clock_gettime_ns", lambda _: 10**9)
    monkeypatch.setattr("time.time_ns", lambda: 7*10**9)
    assert acquisition_ns({"SensorTimestamp": 980000000}) == 6980000000
    for metadata in ({}, {"SensorTimestamp": 2*10**9}):
        with pytest.raises(ValueError):
            acquisition_ns(metadata)
    assert controls(30, True, 0, 0.) == dict(FrameDurationLimits=(33333, 33333), AeEnable=True)
    assert controls(25, False, 5000, 2.) == dict(
        FrameDurationLimits=(40000, 40000), AeEnable=False, ExposureTime=5000, AnalogueGain=2.)
    for params in ((0, True, 0, 0.), (30, False, 40000, 1.), (30, False, 1, 0.)):
        with pytest.raises(ValueError):
            controls(*params)
    assert is_imx219({"Model": "IMX219"}) and not is_imx219({"Model": "imx355"})


def test_raw_messages_and_invalid_profile(tmp_path):
    data = dict(image_width=4, image_height=2, distortion_model="plumb_bob",
                camera_matrix=dict(data=[4, 0, 1.5, 0, 4, .5, 0, 0, 1]),
                distortion_coefficients=dict(data=[.1, .02, .001, 0, 0]))
    path = tmp_path / "camera.yaml"
    path.write_text(yaml.safe_dump(data))
    info = load_info(path, (4, 2))
    frame = np.arange(24, dtype=np.uint8).reshape(2, 4, 3)
    image, info = messages(CvBridge(), frame, info, 3000000001)
    assert image.header == info.header and image.header.frame_id == "camera_optical_frame"
    assert image.header.stamp.sec == 3 and image.header.stamp.nanosec == 1
    assert image.width == info.width == 4 and image.height == info.height == 2
    assert image.encoding == "bgr8" and bytes(image.data) == frame.tobytes()
    assert info.d[0] == .1 and info.k[0] == info.p[0] == 4
    with pytest.raises(ValueError):
        messages(CvBridge(), frame[:, :2], info, 1)
    with pytest.raises(ValueError):
        load_info(path, (2, 4))
    for key in ("distortion_coefficients", "camera_matrix"):
        data[key]["data"][0] = None
        path.write_text(yaml.safe_dump(data))
        with pytest.raises(ValueError):
            load_info(path, (4, 2))


def test_fit_from_synthetic_board_images(tmp_path):
    k = np.array([[540., 0, 319.5], [0, 540., 239.5], [0, 0, 1.]])
    assert effective_fov((640, 480), k, np.zeros(5)) == pytest.approx(
        np.degrees(2*np.arctan(np.array([320, 240])/540)))
    board = ((np.indices((7, 10)).sum(axis=0) % 2) * 255).astype(np.uint8)
    board = cv2.resize(board, (800, 560), interpolation=cv2.INTER_NEAREST)
    corners = np.float32([[0, 0], [800, 0], [800, 560], [0, 560]])
    xyz = np.column_stack((corners * .0003, np.zeros(4)))
    rng = np.random.default_rng(2)
    for i in range(14):
        rotation = rng.uniform(-.4, .4, 3)
        shift = np.array([-.12, -.084, .52]) + rng.uniform(-.035, .035, 3)
        pixels, _ = cv2.projectPoints(xyz, rotation, shift, k, None)
        transform = cv2.getPerspectiveTransform(corners, pixels.astype(np.float32))
        image = cv2.warpPerspective(board, transform, (640, 480), borderValue=180)
        cv2.imwrite(str(tmp_path / f"{i}.png"), image)
    report = fit(tmp_path, (9, 6), .024)
    assert report["reprojection_rms_px"] < .6
    assert len(report["per_view_rms_px"]) >= 10
    path = tmp_path / "fit.yaml"
    path.write_text(yaml.safe_dump(report))
    assert load_info(path, (640, 480)).k[0] == pytest.approx(540, rel=.05)


def test_missing_frames_and_measured_reference():
    assert timing([1, 33333334, 100000001], 30)["estimated_missing_frames"] == 1
    assert timing([], 30)["source_hz"] is None
    reference = [[.2, 5], [-.2, 5]]
    lanes = [dict(center_y_m=y+1.1*np.tan(np.radians(a)), heading_error_rad=np.radians(a))
             for y, a in reference]
    results = [dict(lanes=lanes, lookahead_m=1.1)]
    assert score(results, reference)["status"] == "PASS"
    assert score(results, [])["status"] == "FAIL"
    assert score([dict(lanes=[])], [])["status"] == "PASS"
    assert score([], [])["status"] == "BLOCKED"
    lanes[0]["center_y_m"] += .031
    assert score(results, reference)["status"] == "FAIL"
    lanes[0]["center_y_m"] -= .031
    lanes[1]["heading_error_rad"] += np.radians(3.1)
    assert score(results, reference)["status"] == "FAIL"
