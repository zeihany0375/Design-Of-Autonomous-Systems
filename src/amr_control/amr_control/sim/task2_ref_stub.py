"""Task 2 reference stub, TEST ONLY: WP03 owns the real state machine and lane-change logic.

Port of the amrSim LiDAR rule. Every LiDAR scan (10 Hz) the nearest obstacle front face in the
target lane is looked for; after 2 confirmations a quintic lane change to the other lane is planned:
start lc_lead [m] ahead of the robot (and after the last obstacle is cleared), end lc_margin [m]
before the obstacle, length clamped to [lc_min, lc_max] [m].

ROS node (``ros2 run amr_control task2_ref_stub``):
  subscribes  /scan (sensor_msgs/LaserScan), /control/debug (robot pose estimate, see WP04_INTERFACES.md)
  publishes   /planning/path_segments (std_msgs/Float64MultiArray), /task/state (std_msgs/String)
The pose estimate comes from the controller (no ground truth): lane changes use only own sensors.
"""

from __future__ import annotations

import math

import numpy as np

from ..path import lane_change_segments
from .course import Course, course_for_task

NEW_OBSTACLE_GAP = 0.3  # an obstacle closer than this to a handled one is the same obstacle [m]


class LaneChangeRule:
    """amrSim Task 2 rule (MATLAB laneChangeRule.m). Feed it one detection per scan."""

    def __init__(self, course: Course) -> None:
        self.course = course
        self.lane_changes = np.zeros((0, 3))  # [x_start, length, shift] [m]
        self.target = course.start[1]  # lane the robot is heading for [m]
        self.count, self.candidate = 0, float("nan")
        self.clear_x, self.last_x = -math.inf, -math.inf

    def update(self, detection: tuple[float, float] | None, x_robot: float) -> np.ndarray | None:
        """detection = (x_front, y_centre) [m] in the track frame or None. Returns new segments or None."""
        L = self.course.lidar
        if detection is not None and detection[0] <= self.last_x + NEW_OBSTACLE_GAP:
            detection = None  # already handled (passed) obstacle
        if detection is None:
            self.count = 0
            return None
        same = self.count > 0 and abs(detection[0] - self.candidate) < NEW_OBSTACLE_GAP
        self.count = self.count + 1 if same else 1
        self.candidate = detection[0]
        if self.count < L["confirmations"]:
            return None
        x_start = max(x_robot + L["lc_lead"], self.clear_x)
        length = min(max(detection[0] - L["lc_margin"] - x_start, L["lc_min"]), L["lc_max"])
        lanes = np.array(self.course.lanes)
        other = float(lanes[np.abs(lanes - self.target) > 1e-6][0])
        self.lane_changes = np.vstack([self.lane_changes, [x_start, length, other - self.target]])
        self.target, self.count = other, 0
        self.clear_x = detection[0] + L["obstacle_depth"] + L["clearance"]
        self.last_x = detection[0]
        return lane_change_segments(self.course.start[0], self.course.start[1], self.lane_changes, self.course.stop_x)


def nearest_in_lane(points_track: np.ndarray, rule: LaneChangeRule, x_lidar: float) -> tuple[float, float] | None:
    """Nearest obstacle point ahead in the target-lane corridor: (x_front, y) [m] or None.

    points_track = LiDAR hits [x, y] already converted to the track frame with the pose estimate.
    """
    if len(points_track) == 0:
        return None
    L = rule.course.lidar
    ahead = points_track[:, 0] > max(x_lidar, rule.last_x + NEW_OBSTACLE_GAP)
    in_lane = np.abs(points_track[:, 1] - rule.target) < L["corridor"]
    near = points_track[:, 0] - x_lidar <= L["range"]
    on_course = points_track[:, 0] <= rule.course.stop_x  # walls and objects past the track end are ignored
    hits = points_track[ahead & in_lane & near & on_course]
    if len(hits) == 0:
        return None
    front = hits[np.argmin(hits[:, 0])]
    return float(front[0]), float(np.mean(hits[np.abs(hits[:, 0] - front[0]) < 0.05, 1]))


def main() -> None:
    """ROS 2 node wrapper (imports rclpy here so the rule stays usable without ROS)."""
    import rclpy
    import rclpy.executors
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float64MultiArray, String

    class Task2RefStub(Node):
        def __init__(self) -> None:
            super().__init__("task2_ref_stub")
            task = int(self.declare_parameter("task", 2).value)
            self.course = course_for_task(task)
            self.rule = LaneChangeRule(self.course)
            self.pose = np.array(self.course.start, dtype=float)  # estimate [x, y, psi]
            self.path_pub = self.create_publisher(Float64MultiArray, "/planning/path_segments", 1)
            self.state_pub = self.create_publisher(String, "/task/state", 1)
            self.create_subscription(Float64MultiArray, "/control/debug", self.on_debug, 10)
            if task == 2:
                self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
            self.create_timer(0.5, self.publish_start)
            self.started = False

        def publish_start(self) -> None:
            if self.started:
                return
            self.path_pub.publish(Float64MultiArray(data=self.course.initial_segments().tolist()))
            self.state_pub.publish(String(data="RUN"))
            self.get_logger().info(f"Task {self.course.task}: path sent and RUN published.")
            self.started = True

        def on_debug(self, msg: Float64MultiArray) -> None:
            if len(msg.data) >= 10 and not math.isnan(msg.data[5]):
                self.pose = np.array(msg.data[5:8])  # predicted x, y, psi (debug layout)

        def on_scan(self, scan: LaserScan) -> None:
            if not self.started:
                return
            ranges = np.array(scan.ranges)
            angles = scan.angle_min + scan.angle_increment * np.arange(len(ranges))
            ok = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
            x_off = self.course.lidar["x_offset"]
            x, y, psi = self.pose
            lx, ly = x + x_off * math.cos(psi), y + x_off * math.sin(psi)
            px = lx + ranges[ok] * np.cos(psi + angles[ok])
            py = ly + ranges[ok] * np.sin(psi + angles[ok])
            detection = nearest_in_lane(np.column_stack([px, py]), self.rule, lx)
            segments = self.rule.update(detection, x)
            if segments is not None:
                self.path_pub.publish(Float64MultiArray(data=segments.tolist()))
                lc = self.rule.lane_changes[-1]
                self.get_logger().info(
                    f"Obstacle at x = {detection[0]:.2f} m: lane change {lc[0]:.2f}-{lc[0] + lc[1]:.2f} m, shift {lc[2]:+.2f} m.")

    rclpy.init()
    node = Task2RefStub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
