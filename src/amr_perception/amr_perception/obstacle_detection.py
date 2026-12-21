"""ROS node: is the corridor straight ahead of the robot blocked?"""

from dataclasses import asdict

from amr_msgs.msg import ObstacleInfo
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from .core.obstacle import Config, Confirmation, Evidence, Result, inspect
from .obstacle_debug import markers
from .transforms import rotation_matrix, scan_from_message


class ObstacleDetection(Node):
    def __init__(self):
        super().__init__("obstacle_detection")
        self.config = Config(**{key: self.declare_parameter(key, value).value
                                for key, value in asdict(Config()).items()})
        self.target = self.declare_parameter("base_frame", "base_footprint").value
        debug = self.declare_parameter("debug_topic", "debug/obstacles").value
        self.output = self.create_publisher(ObstacleInfo, "obstacle_info", 5)
        self.debug = (self.create_publisher(MarkerArray, debug, 1)
                      if self.declare_parameter("publish_debug", False).value else None)
        self.history = Confirmation(self.config)
        self.last = None
        self.active = False
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(LaserScan, self.declare_parameter("scan_topic", "/scan").value,
                                 self.process, qos_profile_sensor_data)
        self.create_timer(min(.05, self.config.stale_s/2), self.watchdog)
        self.jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True), post_callback=self.reset_clock)

    def reset_clock(self, _jump):
        if self.last and self.active:
            self.publish(self.last, Result(), Evidence(reason="clock reset"))
        self.history.reset()
        self.last = None
        self.active = False

    def watchdog(self):
        if not self.active:
            return
        if (self.get_clock().now()-Time.from_msg(self.last)).nanoseconds > self.config.stale_s*1e9:
            self.active = False
            self.history.reset()
            self.publish(self.last, Result(), Evidence(reason="stale scan"))

    def process(self, msg):
        stamp = msg.header.stamp
        try:
            source_ns = Time.from_msg(stamp).nanoseconds
        except ValueError:
            self.history.reset()
            self.active = False
            self.publish(stamp, Result(), Evidence(reason="invalid scan timestamp"))
            return
        now = self.get_clock().now().nanoseconds
        age = (now-source_ns)/1e9
        if not source_ns or not 0 <= age <= self.config.stale_s:
            # Ignore old reordered traffic without erasing a newer observation.
            if self.last and source_ns <= Time.from_msg(self.last).nanoseconds and age >= 0:
                return
            self.history.reset()
            self.active = False
            self.publish(stamp, Result(), Evidence(reason="invalid scan timestamp"))
            return
        if self.last and source_ns <= Time.from_msg(self.last).nanoseconds:
            return
        evidence = Evidence(reason="invalid scan metadata or transform")
        try:
            tf = self.buffer.lookup_transform(self.target, msg.header.frame_id, Time.from_msg(stamp)).transform
            t = tf.translation
            evidence = inspect(scan_from_message(msg), rotation_matrix(tf.rotation), [t.x, t.y, t.z], self.config)
        except (TransformException, ValueError):
            pass
        result = self.history.update(evidence, source_ns/1e9, now/1e9)
        if result is not None:
            self.last, self.active = stamp, True
            self.publish(stamp, result, evidence)

    def publish(self, stamp, result, evidence):
        if self.debug:
            self.debug.publish(markers(stamp, self.target, self.config, result, evidence))
        message = ObstacleInfo(
            corridor_state=int(result.state), instantaneous_state=int(evidence.state),
            distance_valid=result.distance_valid, nearest_clearance_m=float(result.clearance),
            uncertain_valid=result.uncertain_distance_valid,
            uncertain_clearance_m=float(result.uncertain_clearance),
            footprint_overlap=bool(result.overlap), unknown_gap_rad=float(evidence.unknown_gap_rad),
            reason=evidence.reason)
        message.header.stamp = stamp
        message.header.frame_id = self.target
        self.output.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        node = ObstacleDetection()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
