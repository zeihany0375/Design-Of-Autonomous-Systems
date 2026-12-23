"""ROS node: robot position on the track from odometry, corrected by the camera."""

from dataclasses import asdict
from math import atan2, cos, sin

from amr_msgs.msg import LaneInfo, TrackState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .core.kinematics import quaternion, relative
from .core.track_filter import FilterConfig, TrackFilter


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def odometry_pose(msg):
    q = msg.pose.pose.orientation
    return np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, 2*atan2(q.z, q.w)])


class TrackLocalization(Node):
    def __init__(self):
        super().__init__("track_localization")
        self.config = FilterConfig(**{name: self.param(name, value)
                                      for name, value in asdict(FilterConfig()).items()})
        self.min_updates = self.param("min_camera_updates", 5)
        self.max_blind = self.param("max_blind_distance_m", 1.5)
        self.max_sigma_y = self.param("max_sigma_y_m", 0.10)
        self.max_gap = self.param("max_odometry_gap_s", 2.5)  # longer than bridge_gap of state_estimation
        self.filter = TrackFilter(self.config)
        self.previous = None
        self.tf = TransformBroadcaster(self) if self.param("publish_tf", True) else None
        self.publisher = self.create_publisher(TrackState, "track_state", 10)
        self.create_subscription(Odometry, self.param("odom_topic", "/odom"), self.read_odometry, 20)
        self.create_subscription(LaneInfo, "lane_info", self.read_lanes, 10)
        self.create_service(Trigger, "~/reset", self.reset)
        self.published = -1e9
        self.create_timer(.2, self.watch_odometry)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def reset(self, _request=None, response=None):
        self.filter.reset()
        self.previous = None
        if response is not None:
            response.success, response.message = True, "position reset to the start line"
            return response

    def read_odometry(self, msg):
        stamp, pose = seconds(msg.header.stamp), odometry_pose(msg)
        if self.previous is None:
            self.filter.start(stamp)
        else:
            old_stamp, old_pose = self.previous
            if stamp == old_stamp:
                return
            if not 0 < stamp-old_stamp <= self.max_gap:
                self.get_logger().error("Odometry jumped in time. Position on the track starts again from zero.")
                self.reset()
                return
            self.filter.add_odometry(stamp, relative(old_pose, pose))
        self.previous = stamp, pose
        self.publish(msg, pose)

    def watch_odometry(self):
        """Without odometry, still say why there is no position."""
        now = self.get_clock().now()
        if 0 <= now.nanoseconds*1e-9-self.published <= .5:
            return
        f = self.filter
        message = TrackState(valid=False, reason="no odometry. Robot still for 2 s? ESP32 connected? See the launch window",
                             x_m=float(f.mean[0]), y_m=float(f.mean[1]), heading_rad=float(f.mean[2]),
                             lane=f.belief.lane, lane_probability=f.belief.p.tolist())
        message.header.stamp, message.header.frame_id = now.to_msg(), "map"
        self.publisher.publish(message)

    def read_lanes(self, msg):
        if msg.valid:
            self.filter.add_lanes(seconds(msg.header.stamp), msg.lookahead_m,
                                  [(lane.center_y_m, lane.heading_error_rad) for lane in msg.lanes])

    def problem(self):
        f = self.filter
        if f.accepted < self.min_updates:
            return "waiting for the camera to see the lane"
        if f.distance_since_camera > self.max_blind:
            return f"no lane seen for {f.distance_since_camera:.2f} m"
        if f.cov[1, 1]**.5 > self.max_sigma_y:
            return "sideways position is too uncertain"
        return ""

    def publish(self, odometry, pose):
        f = self.filter
        reason = self.problem()
        message = TrackState(
            valid=not reason, reason=reason, x_m=float(f.mean[0]), y_m=float(f.mean[1]),
            heading_rad=float(f.mean[2]), speed_mps=odometry.twist.twist.linear.x,
            yaw_rate_radps=odometry.twist.twist.angular.z-float(f.mean[3]),
            covariance=f.cov[:3, :3].ravel().tolist(), lane=f.belief.lane,
            lane_probability=f.belief.p.tolist(), distance_since_camera_m=f.distance_since_camera,
            camera_updates=f.accepted, camera_rejections=f.rejected)
        message.header.stamp = odometry.header.stamp
        message.header.frame_id = "map"
        self.publisher.publish(message)
        self.published = self.get_clock().now().nanoseconds*1e-9
        if self.tf:
            # REP 105: this node moves the odom frame, state_estimation moves the robot in it.
            yaw = f.mean[2]-pose[2]
            transform = TransformStamped(header=message.header, child_frame_id=odometry.header.frame_id)
            transform.transform.translation.x = float(f.mean[0]-cos(yaw)*pose[0]+sin(yaw)*pose[1])
            transform.transform.translation.y = float(f.mean[1]-sin(yaw)*pose[0]-cos(yaw)*pose[1])
            q = transform.transform.rotation
            q.x, q.y, q.z, q.w = quaternion(yaw)
            self.tf.sendTransform(transform)


def main():
    rclpy.init()
    node = TrackLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
