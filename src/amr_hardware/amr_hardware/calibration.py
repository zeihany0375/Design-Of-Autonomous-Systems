"""Collect raw chessboard images and fit the delivered IMX219 image mode."""

import argparse
from pathlib import Path

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo
import yaml


def load_info(path, size):
    if not path or not Path(path).is_file():
        raise ValueError("Provide a measured calibration_file or use collect_calibration:=true")
    data = yaml.safe_load(Path(path).read_text())
    if (data["image_width"], data["image_height"]) != size:
        raise ValueError("Calibration dimensions differ from camera output")
    k = np.array(data["camera_matrix"]["data"], dtype=float).reshape(3, 3)
    d = np.array(data["distortion_coefficients"]["data"], dtype=float)
    if (not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0 or
            k[0, 1] or k[1, 0] or not np.allclose(k[2], [0, 0, 1]) or
            not 0 <= k[0, 2] < size[0] or not 0 <= k[1, 2] < size[1]):
        raise ValueError("Invalid measured intrinsics")
    if data["distortion_model"] != "plumb_bob" or d.shape != (5,) or not np.isfinite(d).all():
        raise ValueError("Expected five finite plumb_bob coefficients")
    # B2 undistorts once with the same K. There is no stereo baseline.
    return CameraInfo(width=size[0], height=size[1], distortion_model="plumb_bob",
                      k=k.ravel().tolist(), d=d.tolist(), r=np.eye(3).ravel().tolist(),
                      p=np.column_stack((k, np.zeros(3))).ravel().tolist())


def effective_fov(size, k, d):
    """Angles between opposite sensor-edge rays through the principal point."""
    w, h = size
    cx, cy = k[:2, 2]
    edges = np.array([[-.5, cy], [w-.5, cy], [cx, -.5], [cx, h-.5]])
    xy = cv2.undistortPoints(edges, k, d).reshape(-1, 2)
    rays = np.column_stack((xy, np.ones(4)))
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    cosines = [rays[0] @ rays[1], rays[2] @ rays[3]]
    return np.degrees(np.arccos(np.clip(cosines, -1, 1))).tolist()


def collect(folder):
    from cv_bridge import CvBridge
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.wait_for_message import wait_for_message
    from sensor_msgs.msg import Image

    folder.mkdir(exist_ok=True, parents=True)
    rclpy.init(args=[])
    node = rclpy.create_node("collect_chessboards")
    try:
        while rclpy.ok() and input("Enter to save a pose, q to finish > ").strip() != "q":
            ok, msg = wait_for_message(Image, node, "/camera/image_raw",
                                       qos_profile=qos_profile_sensor_data, time_to_wait=5.)
            if not ok:
                raise RuntimeError("Timed out waiting for a raw image")
            stamp = msg.header.stamp
            target = folder / f"{stamp.sec}-{stamp.nanosec:09d}.png"
            if not cv2.imwrite(str(target), CvBridge().imgmsg_to_cv2(msg, "bgr8")):
                raise OSError(f"Cannot write {target}")
            print(target)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def fit(folder, pattern, square_m):
    if min(pattern) < 3 or not np.isfinite(square_m) or square_m <= 0:
        raise ValueError("Check inner corner counts and measured square size")
    grid = np.zeros((np.prod(pattern), 3), np.float32)
    grid[:, :2] = np.mgrid[:pattern[0], :pattern[1]].T.reshape(-1, 2) * square_m
    views = {}
    size = None
    for path in sorted(folder.glob("*.png")):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None or (size and size != gray.shape[::-1]):
            raise ValueError(f"Unreadable image or mixed sizes at {path}")
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCornersSB(gray, pattern)
        if found:
            views[path.name] = corners
        else:
            print("Skipped (no full board)", path)
    if len(views) < 10:
        raise ValueError(f"Only {len(views)} usable views. Collect at least 10 varied poses.")
    rms, k, d, _, _, _, _, errors = cv2.calibrateCameraExtended(
        [grid] * len(views), list(views.values()), size, None, None)
    if not all(np.isfinite(value).all() for value in (k, d, errors, rms)):
        raise ValueError("Calibration failed. Check board and pose diversity.")
    horizontal, vertical = effective_fov(size, k, d)
    return dict(image_width=size[0], image_height=size[1], camera_name="imx219",
                camera_matrix=dict(rows=3, cols=3, data=k.ravel().tolist()),
                distortion_model="plumb_bob",
                distortion_coefficients=dict(rows=1, cols=5, data=d.ravel().tolist()),
                board_inner_corners=list(pattern), square_m=square_m,
                reprojection_rms_px=float(rms), per_view_rms_px=dict(zip(views, errors.ravel().tolist())),
                horizontal_fov_deg=horizontal, vertical_fov_deg=vertical)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("collect").add_argument("folder", type=Path)
    solver = commands.add_parser("fit")
    solver.add_argument("folder", type=Path)
    solver.add_argument("--corners", type=int, nargs=2, required=True)
    solver.add_argument("--square-m", type=float, required=True)
    solver.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "collect":
        collect(args.folder)
    else:
        result = fit(args.folder, tuple(args.corners), args.square_m)
        report = yaml.safe_dump(result, sort_keys=False)
        print(report)
        with args.output.open("x") as target:
            target.write(report)
