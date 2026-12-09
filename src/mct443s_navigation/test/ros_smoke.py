"""Check real ROS traffic from the installed mock on an isolated ROS domain."""

from functools import partial
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage
from rclpy.qos import DurabilityPolicy, QoSProfile

from mct443s_navigation.fixtures.camera import optical_rotation
from mct443s_navigation.fixtures.model import Rig


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("b1_smoke")
    received = {}
    topics = {
        "/b1_mock/camera/image_raw": Image, "/b1_mock/camera/camera_info": CameraInfo,
        "/b1_mock/scan": LaserScan, "/b1_mock/imu/data": Imu,
        "/b1_mock/joint_states": JointState, "/tf_static": TFMessage,
    }

    def receive(topic, msg):
        history = received.setdefault(topic, [])
        history.append(msg)

    for topic, kind in topics.items():
        qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
               if topic == "/tf_static" else qos_profile_sensor_data)
        node.create_subscription(kind, topic, partial(receive, topic), qos)

    prefix = Path(get_package_prefix("mct443s_navigation"))
    executable = prefix / "lib/mct443s_navigation/b1_sensor_mock"
    in_process = "--in-process" in sys.argv
    if in_process:
        from mct443s_navigation.fixtures.mock import FixturePublisher

        mock = FixturePublisher()
    else:
        process = subprocess.Popen([str(executable)])
    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if in_process:
                rclpy.spin_once(mock, timeout_sec=0.01)
            rclpy.spin_once(node, timeout_sec=0.01)
            if not in_process and process.poll() is not None:
                raise RuntimeError(f"Mock exited with status {process.returncode}")
            images = received.get("/b1_mock/camera/image_raw", [])
            infos = received.get("/b1_mock/camera/camera_info", [])
            paired = images and any(info.header.stamp == images[-1].header.stamp for info in infos)
            if paired and len(received) == len(topics) and len(received["/b1_mock/joint_states"]) > 4:
                break
        assert set(received) == set(topics), received.keys()
        image = received["/b1_mock/camera/image_raw"][-1]
        info = next(info for info in received["/b1_mock/camera/camera_info"]
                    if info.header.stamp == image.header.stamp)
        assert image.encoding == "bgr8" and image.width == info.width == 640
        assert image.height == info.height == 480
        assert info.header.frame_id == image.header.frame_id == "b1_mock/camera_optical"
        assert np.isclose(info.k[0], 320 / np.tan(np.pi / 6))
        scan = received["/b1_mock/scan"][-1]
        assert scan.header.frame_id == "b1_mock/lidar"
        assert len(scan.ranges) == 450 and np.isclose(scan.ranges[225], 0.97178)
        assert np.isclose(scan.scan_time, 0.1) and np.isclose(scan.time_increment, 0.1/450)
        imu = received["/b1_mock/imu/data"][-1]
        assert imu.header.frame_id == "b1_mock/imu"
        assert imu.orientation_covariance[0] == -1 and imu.angular_velocity.z == 0
        assert np.isclose(imu.linear_acceleration.z, 9.80665)
        wheels = received["/b1_mock/joint_states"]
        assert wheels[-1].name == ["Left_Wheel_Joint", "Right_Wheel_Joint"]
        assert wheels[-1].position[0] < 0 < wheels[-1].position[1]
        stamps = [msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec for msg in wheels]
        assert all(delta > 0 and delta % 20_000_000 == 0 for delta in np.diff(stamps))
        transforms = received["/tf_static"][-1].transforms
        assert {tf.child_frame_id for tf in transforms} == {
            "b1_mock/imu", "b1_mock/lidar", "b1_mock/camera_optical"}
        assert all(tf.header.frame_id == "b1_mock/base_link" for tf in transforms)
        quat = next(tf.transform.rotation for tf in transforms if
                    tf.child_frame_id == "b1_mock/camera_optical")
        v, w = np.array([quat.x, quat.y, quat.z]), quat.w
        basis = np.eye(3)
        rotated = basis + 2 * np.cross(v, np.cross(v, basis) + w * basis)
        assert np.allclose(rotated.T, optical_rotation(Rig()))
        assert set(dict(node.get_publisher_names_and_types_by_node(
            "sensor_fixtures", "/b1_mock"))) - {"/rosout", "/parameter_events"} == set(topics)
        print("PASS: all five sensor topics and prefixed static TF")
    finally:
        if in_process:
            mock.destroy_node()
        else:
            process.terminate()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
