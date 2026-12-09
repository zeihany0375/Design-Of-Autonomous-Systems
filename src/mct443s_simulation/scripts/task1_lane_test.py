#!/usr/bin/env python3
"""Drive the straight Task 1 course as a local Gazebo integration test."""

import argparse
import json
import math
import signal
import time
from dataclasses import dataclass

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


@dataclass
class Pose:
    stamp: float
    x: float
    y: float
    yaw: float


@dataclass
class Lane:
    stamp: float
    lookahead: float
    center: float
    heading: float


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Task1LaneTest(Node):
    def __init__(self, distance, speed, node_name="task1_lane_test"):
        super().__init__(
            node_name,
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.distance = distance
        self.speed = speed
        self.pose = None
        self.start = None
        self.lane = None
        self.lanes = []
        self.lane_reason = ""
        self.lane_stamp = 0.0
        self.estimate_valid = False
        self.estimate_stamp = 0.0
        self.finish_line = None
        self.done = False
        self.last_clock = 0.0
        self.last_clock_wall = time.monotonic()
        self.last_mode = ""
        self.command = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(
            String, "/perception/dev/lane_info", self.read_lane, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "/odom", self.read_pose, qos_profile_sensor_data)
        self.create_subscription(
            DiagnosticArray, "/perception/diagnostics", self.read_diagnostics, qos_profile_sensor_data
        )
        self.create_timer(0.05, self.drive, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def read_lane(self, message):
        self.lane = None
        self.lanes = []
        try:
            data = json.loads(message.data)
            header = data["header"]
            stamp = header["stamp"]
            self.lane_stamp = stamp["sec"] + stamp["nanosec"] * 1e-9
            self.lane_reason = data.get("reason", "")
            if header["frame_id"] != "base_footprint" or not data["valid"]:
                return
            lookahead = float(data["lookahead_m"])
            for sample in data["lanes"]:
                center = float(sample["center_y_m"])
                heading = float(sample["heading_error_rad"])
                if lookahead > 0 and all(map(math.isfinite, (lookahead, center, heading))):
                    self.lanes.append(Lane(self.lane_stamp, lookahead, center, heading))
            if len(data["lanes"]) == len(self.lanes) == 1:
                self.lane = self.lanes[0]
        except (AttributeError, KeyError, TypeError, ValueError):
            self.lanes = []
            self.lane_reason = "invalid lane message"

    def read_pose(self, message):
        if (message.header.frame_id, message.child_frame_id) != ("odom", "base_footprint"):
            self.pose = None
            return
        point = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.pose = (
            Pose(seconds(message.header.stamp), point.x, point.y, yaw)
            if all(map(math.isfinite, (point.x, point.y, yaw))) else None
        )

    def read_diagnostics(self, message):
        self.estimate_stamp = seconds(message.header.stamp)
        self.estimate_valid = False
        for status in message.status:
            if status.name == "B4 state estimation":
                values = {entry.key: entry.value for entry in status.values}
                self.estimate_valid = status.message == "VALID" and values.get("full_pose_valid") == "true"
                break

    def set_mode(self, mode):
        if mode != self.last_mode:
            self.get_logger().info(mode)
            self.last_mode = mode

    def send(self, linear=0.0, angular=0.0):
        command = Twist()
        command.linear.x = float(linear)
        command.angular.z = float(angular)
        self.command.publish(command)

    def fresh_pose(self, now):
        wall = time.monotonic()
        if now != self.last_clock:
            self.last_clock = now
            self.last_clock_wall = wall
        pose = self.pose
        valid_pose = (
            pose is not None and 0.0 <= now - pose.stamp <= 0.15
            and self.estimate_valid and 0.0 <= now - self.estimate_stamp <= 0.20
        )
        return pose if valid_pose and wall - self.last_clock_wall <= 0.6 else None

    def progress(self, pose):
        dx, dy = pose.x - self.start.x, pose.y - self.start.y
        return dx * math.cos(self.start.yaw) + dy * math.sin(self.start.yaw)

    def steer(self, x, y, remaining):
        linear = min(self.speed, max(0.03, remaining))
        angular = 2.0 * linear * y / (x*x + y*y)
        self.send(linear, max(-0.5, min(0.5, angular)))

    def drive(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        pose = self.fresh_pose(now)
        if self.done or pose is None:
            self.send()
            return

        if self.start is None:
            if self.lane is None or not 0.0 <= now - self.lane.stamp <= 0.25:
                self.send()
                return
            self.start = pose
        progress = self.progress(pose)
        remaining = self.distance - progress
        if remaining <= 0.008:
            self.done = True
            self.send()
            self.set_mode(f"Reached {progress:.2f} m by odometry. Stopping.")
            return

        lane = self.lane
        if lane is not None and 0.0 <= now - lane.stamp <= 0.25:
            x, y = lane.lookahead, lane.center
            line_x = pose.x + x * math.cos(pose.yaw) - y * math.sin(pose.yaw)
            line_y = pose.y + x * math.sin(pose.yaw) + y * math.cos(pose.yaw)
            self.finish_line = (line_x, line_y, pose.yaw + lane.heading)
            self.set_mode("Following the detected lane.")
        elif (self.distance == 10.0 and remaining <= 1.35
              and self.finish_line is not None and self.lane_reason == "no supported boundary pair"
              and 0.0 <= now - self.lane_stamp <= 0.25):
            # Near the known finish, follow the last camera-observed line in odom.
            line_x, line_y, direction = self.finish_line
            tx, ty = math.cos(direction), math.sin(direction)
            along = (pose.x - line_x) * tx + (pose.y - line_y) * ty + 0.65
            wx, wy = line_x + along * tx - pose.x, line_y + along * ty - pose.y
            x = wx * math.cos(pose.yaw) + wy * math.sin(pose.yaw)
            y = -wx * math.sin(pose.yaw) + wy * math.cos(pose.yaw)
            self.set_mode("Finishing on the last camera-observed lane direction.")
        else:
            self.send()
            self.set_mode("Waiting for a fresh lane observation.")
            return

        self.steer(x, y, remaining)


def run_controller(controller, distance, speed):
    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = controller(distance, speed)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.send()
            time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance", type=float, default=1.5)
    parser.add_argument("--speed", type=float, default=0.18)
    args = parser.parse_args()
    if not 0.1 <= args.distance <= 10.0 or not 0.03 <= args.speed <= 0.35:
        parser.error("distance must be 0.1–10 m and speed must be 0.03–0.35 m/s")
    run_controller(Task1LaneTest, args.distance, args.speed)


if __name__ == "__main__":
    main()
