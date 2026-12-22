"""Measure the camera tilt from the two tapes of a lane.

Parallel tapes on the floor meet at a point in the image. How high that point is gives the tilt,
so the robot does not have to stand exactly straight or in the middle of the lane.
Start the camera first, with the calibration (vision_bench.launch.py). Sends nothing.

  ros2 run amr_hardware measure_tilt
"""

import argparse
from itertools import combinations
import sys
import time

import cv2
import numpy as np
import yaml

from amr_perception.core.lane import LaneConfig, preprocess, stripe_pixels

from .geometry import default_file, load_geometry, sensor_pose

HEIGHT_TOLERANCE = .15  # the tapes must give the known camera height within this fraction


def tape_planes(image, k, config):
    """Normal of the plane through the camera and each straight tape (optical axes)."""
    mask = preprocess(image, config)[3]
    planes = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        runs = stripe_pixels(contour, mask) if cv2.contourArea(contour) >= config.min_area else []
        if len(runs) < 40:
            continue
        a, b, rows = np.array(runs, float).T
        points = np.column_stack(((a+b)/2, rows))
        centre = points.mean(axis=0)
        _, sizes, axes = np.linalg.svd(points-centre, full_matrices=False)
        if sizes[1]/np.sqrt(len(points)) > 1.5:  # pixels away from a straight line
            continue
        across = axes[1]
        plane = k.T @ [across[0], across[1], -across @ centre]
        planes.append(plane/np.linalg.norm(plane))
    return planes


def tilt(image, k, height, config):
    """(tilt in degrees, camera height in metres that the tapes give), or None without a clear lane."""
    found = []
    for one, two in combinations(tape_planes(image, k, config), 2):
        direction = np.cross(one, two)  # both tapes run along this direction
        if abs(direction[2]) < 1e-6:
            continue
        angle = np.arctan(-direction[1]/direction[2])
        down = np.array([0, np.cos(angle), np.sin(angle)])
        forward = direction/np.linalg.norm(direction)
        side = np.cross(down, forward)
        # Sideways distance of each tape from the camera, in camera heights.
        spacing = abs((one @ down)/(one @ side)-(two @ down)/(two @ side))
        if spacing > 1e-6 and abs(angle) < np.pi/4:
            found.append((float(np.degrees(angle)), float(config.lane_width/spacing)))
    found = [f for f in found if abs(f[1]/height-1) < HEIGHT_TOLERANCE]
    return min(found, key=lambda f: abs(f[1]-height)) if found else None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", type=int, default=60)
    args = parser.parse_args()
    from cv_bridge import CvBridge
    import message_filters
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    file = default_file()
    geometry = load_geometry(file, [])
    geometry["camera"]["rpy_deg"] = [0, 0, 0]  # only the height is needed here
    height = sensor_pose(geometry, "camera")[2]
    settings = yaml.safe_load((file.parent/"lane_detection.yaml").read_text())["/**/lane_detection"]["ros__parameters"]
    config = LaneConfig(**{k: v for k, v in settings.items() if k in LaneConfig.__dataclass_fields__})
    results, seen = [], [0]

    def process(image, info):
        k = np.reshape(info.k, (3, 3))
        if len(results) >= args.frames or k[0, 0] <= 0:
            return
        seen[0] += 1
        frame = CvBridge().imgmsg_to_cv2(image, "bgr8")
        result = tilt(cv2.undistort(frame, k, np.array(info.d)), k, height, config)
        if result:
            results.append(result)

    rclpy.init(args=[])
    node = rclpy.create_node("measure_tilt")
    streams = [message_filters.Subscriber(node, kind, topic, qos_profile=qos_profile_sensor_data)
               for kind, topic in ((Image, "/camera/image_raw"), (CameraInfo, "/camera/camera_info"))]
    sync = message_filters.TimeSynchronizer(streams, 5)
    sync.registerCallback(process)
    end = time.monotonic()+20
    try:
        while rclpy.ok() and len(results) < args.frames and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if not seen[0]:
        print("No calibrated camera images. Start vision_bench.launch.py first.")
        return 2
    if len(results) < args.frames:
        print(f"FAIL: both tapes were found in only {len(results)} of {seen[0]} images. Both must be clearly "
              f"visible, and the camera must be about {height*100:.1f} cm above the floor.")
        return 1
    angles, heights = np.array(results).T
    print(f"Camera tilt {np.median(angles):.2f} deg (images differ by {np.ptp(np.percentile(angles, [5, 95])):.2f} deg)")
    print(f"Camera height from the tapes {np.median(heights)*100:.1f} cm, in robot_geometry.yaml {height*100:.1f} cm")
    print("Enter the tilt as the middle number of camera: rpy_deg in robot_geometry.yaml, then rebuild.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
