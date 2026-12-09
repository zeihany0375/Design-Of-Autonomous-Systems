"""Cross-process lane integration test using the installed B1 and B2 executables."""

from functools import partial
import json
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from mct443s_navigation.fixtures.camera import render
from mct443s_navigation.fixtures.mock import camera_messages
from mct443s_navigation.fixtures.model import Rig


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("b2_validation")
    root = Path(get_package_prefix("mct443s_navigation")) / "lib/mct443s_navigation"
    image_topic = "/b1_mock/camera/image_raw"
    info_topic = "/b1_mock/camera/camera_info"
    received = {key: [] for key in ("image", "calibration", "geometry", "debug")}

    latency_ms = []

    def collect(key, msg):
        if key == "geometry":
            result = json.loads(msg.data)
            source = result["header"]["stamp"]
            if result["valid"]:
                age_ns = node.get_clock().now().nanoseconds - (
                    source["sec"] * 10**9 + source["nanosec"])
                latency_ms.append(age_ns / 1e6)
            received[key].append(result)
        else:
            received[key].append(msg)

    for key, typ, topic, qos in (
        ("image", Image, image_topic, qos_profile_sensor_data),
        ("calibration", CameraInfo, info_topic, qos_profile_sensor_data),
        ("geometry", String, "/b2_dev/lane_info", 5),
        ("debug", Image, "/b2_dev/debug", qos_profile_sensor_data),
    ):
        node.create_subscription(typ, topic, partial(collect, key), qos)

    def wait_for(predicate, description, timeout=12):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.04)
            if predicate():
                return
        raise AssertionError(f"Timed out waiting for {description}")

    def stamp(header):
        return (header.stamp.sec, header.stamp.nanosec)

    detector = subprocess.Popen([
        str(root / "lane_detection"), "--ros-args",
        "-p", f"image_topic:={image_topic}", "-p", f"info_topic:={info_topic}",
        "-p", "base_frame:=b1_mock/base_link", "-p", "debug_topic:=/b2_dev/debug",
        "-p", "publish_development_geometry:=true",
    ])
    processes = [detector]
    try:
        mock = subprocess.Popen([str(root / "b1_sensor_mock"), "--ros-args",
                                 "-p", "camera_scene:=two_lanes"])
        processes.append(mock)
        wait_for(lambda: any(row["valid"] for row in received["geometry"]) and
                 all(received.values()), "valid geometry and debug output")
        wait_for(lambda: any(
            (row["header"]["stamp"]["sec"], row["header"]["stamp"]["nanosec"])
            in ({stamp(msg.header) for msg in received["image"]} &
                {stamp(msg.header) for msg in received["calibration"]} &
                {stamp(msg.header) for msg in received["debug"]})
            for row in received["geometry"] if row["valid"]), "common source stamps")
        valid = next(row for row in received["geometry"] if row["valid"])
        assert valid["header"]["frame_id"] == "b1_mock/base_link"
        assert valid["lookahead_m"] == 1.1 and len(valid["lanes"]) == 2
        for lane, expected in zip(valid["lanes"], (0.2, -0.2)):
            assert abs(lane["center_y_m"] - expected) < 0.03
            assert lane["left_observed"] and lane["right_observed"]
        assert received["debug"][-1].header.frame_id == "b1_mock/camera_optical"
        assert received["debug"][-1].encoding == "bgr8"
        assert CvBridge().imgmsg_to_cv2(received["debug"][-1]).shape == (480, 640, 3)

        wait_for(lambda: len(latency_ms) >= 35, "35 geometry samples")
        samples = latency_ms[5:35]
        print(f"Source stamp to geometry subscriber (30 frames): "
              f"mean {np.mean(samples):.3f} ms, median {np.median(samples):.3f} ms, "
              f"P95 {np.percentile(samples, 95):.3f} ms, max {max(samples):.3f} ms")
        stop(mock)
        wait_for(lambda: received["geometry"][-1]["reason"] == "stale camera input",
                 "stale-input invalidation")
        stale = received["geometry"][-1]
        assert not stale["valid"] and stale["lanes"] == []
        assert stale["header"] == received["geometry"][-2]["header"]

        image_pub = node.create_publisher(Image, image_topic, qos_profile_sensor_data)
        info_pub = node.create_publisher(CameraInfo, info_topic, qos_profile_sensor_data)
        wait_for(lambda: image_pub.get_subscription_count() >= 2 and
                 info_pub.get_subscription_count() >= 2, "detector input subscriptions")
        image, info = camera_messages(render("centered")[0], Rig())
        image.header.frame_id = info.header.frame_id = "b1_mock/camera_optical"
        image.header.stamp = info.header.stamp = node.get_clock().now().to_msg()
        info.width = 639
        image_pub.publish(image)
        info_pub.publish(info)
        wait_for(lambda: received["geometry"][-1]["reason"] ==
                 "camera calibration does not match image", "invalid calibration rejection")
        invalid = received["geometry"][-1]
        assert not invalid["valid"] and not invalid["lanes"]
        assert tuple(invalid["header"]["stamp"].values()) == stamp(image.header)
        image.header.stamp = info.header.stamp = node.get_clock().now().to_msg()
        image.header.frame_id = info.header.frame_id = "b2_dev/missing_optical"
        info.width = image.width
        image_pub.publish(image)
        info_pub.publish(info)
        wait_for(lambda: received["geometry"][-1]["header"]["stamp"] != invalid["header"]["stamp"],
                 "missing-transform rejection")
        assert not received["geometry"][-1]["valid"]
        assert received["geometry"][-1]["lanes"] == []
        image.header.stamp = info.header.stamp = node.get_clock().now().to_msg()
        image.data = []
        image_pub.publish(image)
        info_pub.publish(info)
        wait_for(lambda: received["geometry"][-1]["reason"] ==
                 "malformed image dimensions or data", "malformed image rejection")
        assert not received["geometry"][-1]["valid"]
        stop(detector)
        assert detector.returncode == 0, detector.returncode
        print("PASS: cross-process calibrated lane geometry, debug, stale input, invalid calibration, missing TF and malformed image")
    finally:
        for process in reversed(processes):
            stop(process)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
