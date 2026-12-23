"""Fake lane sensor, SIMULATION ONLY: stands in for WP01's camera lane detector.

Samples the Gazebo ground-truth pose at the camera rate (30 Hz), converts it to the track frame
(x_track = x_gazebo + 5 m), and publishes /lane/pose exactly as WP01 will: stamped with the
capture time, released cam_delay [s] later, offset to the nearest lane centre, optional noise and
dropouts. The controller never sees the ground truth itself.

Subscribes: /sim/ground_truth (nav_msgs/Odometry) true pose of the axle centre (Gazebo frame)
Publishes:  /lane/pose (geometry_msgs/PoseStamped) position.y = offset to the lane centre [m, left +],
            yaw = heading to the lane [rad], position.x = 0 (measured at the axle)
Parameters: task (1 | 2), rate [Hz] 30, cam_delay [s] 0.05, noise_y [m] 0, noise_psi [rad] 0,
            dropout [0..1] 0 (probability that a frame is lost), seed 1.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from .course import course_for_task


class FakeLaneSensor(Node):
    def __init__(self) -> None:
        super().__init__("fake_lane_sensor")
        self.course = course_for_task(int(self.declare_parameter("task", 1).value))
        self.period = 1.0 / float(self.declare_parameter("rate", 30.0).value)
        self.delay = float(self.declare_parameter("cam_delay", 0.05).value)
        self.noise_y = float(self.declare_parameter("noise_y", 0.0).value)
        self.noise_psi = float(self.declare_parameter("noise_psi", 0.0).value)
        self.dropout = float(self.declare_parameter("dropout", 0.0).value)
        self.rng = np.random.default_rng(int(self.declare_parameter("seed", 1).value))
        self.latest: Odometry | None = None
        self.next_capture = 0.0
        self.queue: deque[tuple[float, PoseStamped]] = deque()
        self.pub = self.create_publisher(PoseStamped, "/lane/pose", qos_profile_sensor_data)
        self.create_subscription(Odometry, "/sim/ground_truth", self.on_truth, qos_profile_sensor_data)
        self.create_timer(0.002, self.on_timer)  # 500 Hz: capture and release on time
        self.get_logger().info(
            f"Fake lane sensor: task {self.course.task}, {1 / self.period:.0f} Hz, delay {1000 * self.delay:.0f} ms "
            "(simulation only; WP01 detector replaces it).")

    def on_truth(self, msg: Odometry) -> None:
        self.latest = msg

    def on_timer(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.latest is not None and now >= self.next_capture:
            self.next_capture = max(self.next_capture + self.period, now)
            if self.rng.random() >= self.dropout:
                self.queue.append((now + self.delay, self.measure(self.latest)))
        while self.queue and self.queue[0][0] <= now:
            self.pub.publish(self.queue.popleft()[1])

    def measure(self, truth: Odometry) -> PoseStamped:
        """Lane-relative measurement of the true pose, stamped with its capture time."""
        q = truth.pose.pose.orientation
        psi = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        y = truth.pose.pose.position.y
        lanes = np.array(self.course.lanes)
        lane = lanes[int(np.argmin(np.abs(lanes - y)))]
        y_rel = y - lane + self.noise_y * self.rng.standard_normal()
        psi_rel = psi + self.noise_psi * self.rng.standard_normal()
        msg = PoseStamped()
        msg.header.stamp = truth.header.stamp if Time.from_msg(truth.header.stamp).nanoseconds else \
            self.get_clock().now().to_msg()
        msg.header.frame_id = "lane"
        msg.pose.position.x = 0.0
        msg.pose.position.y = float(y_rel)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(psi_rel / 2), math.cos(psi_rel / 2)
        return msg


def main() -> None:
    rclpy.init()
    node = FakeLaneSensor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
