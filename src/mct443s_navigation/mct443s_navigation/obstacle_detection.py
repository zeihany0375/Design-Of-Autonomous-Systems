"""Stamp-preserving ROS adapter for independent obstacle perception."""

from dataclasses import asdict
import json
from time import perf_counter_ns

import numpy as np
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from .core.obstacle import Config, Confirmation, Evidence, Result, Scan, inspect
from .obstacle_debug import markers
from .obstacle_transport import uncertain_fields


def rotation_matrix(q):
    vector = np.array([q.x, q.y, q.z])
    if not np.isclose(np.linalg.norm([*vector, q.w]), 1., atol=1e-5):
        raise ValueError("invalid TF rotation")
    basis = np.eye(3)
    return (basis + 2*np.cross(vector, np.cross(vector, basis)+q.w*basis)).T


class ObstacleDetection(Node):
    def __init__(self, trace=None):
        super().__init__("obstacle_detection")
        self.trace = trace
        self.config = Config(**{key: self.declare_parameter(key, value).value
                                for key, value in asdict(Config()).items()})
        self.target = self.declare_parameter("base_frame", "base_link").value
        output = self.declare_parameter("development_topic", "/b3_dev/obstacle_info").value
        debug = self.declare_parameter("debug_topic", "/b3_dev/debug_markers").value
        if not all(topic.startswith("/b3_dev/") for topic in (output, debug)):
            raise ValueError("development topics must be under /b3_dev/")
        self.output = (self.create_publisher(String, output, 5)
                       if self.declare_parameter("publish_development", False).value else None)
        self.debug = (self.create_publisher(MarkerArray, debug, 1)
                      if self.declare_parameter("publish_debug", False).value else None)
        self.include_clusters = self.declare_parameter("include_clusters", False).value
        self.timing = self.declare_parameter("include_timing", False).value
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
        start = perf_counter_ns()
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
        scan = Scan(msg.ranges, msg.angle_min, msg.angle_max, msg.angle_increment,
                    msg.range_min, msg.range_max, msg.scan_time, msg.time_increment, msg.intensities)
        evidence = Evidence(reason="invalid scan metadata or transform")
        elapsed = None
        try:
            tf = self.buffer.lookup_transform(self.target, msg.header.frame_id, Time.from_msg(stamp)).transform
            t = tf.translation
            rotation = rotation_matrix(tf.rotation)
            begin = perf_counter_ns()
            evidence = inspect(scan, rotation, [t.x, t.y, t.z], self.config)
            elapsed = (perf_counter_ns()-begin)/1e6
        except (TransformException, ValueError):
            pass
        result = self.history.update(evidence, source_ns/1e9, now/1e9)
        if result is not None:
            self.last, self.active = stamp, True
            self.publish(stamp, result, evidence, scan, elapsed, start, age)
            if self.trace:
                self.trace(source_ns, (perf_counter_ns()-start)/1e6)

    def publish(self, stamp, result, evidence, scan=None, core_ms=None, start=None, age=None):
        if self.debug:
            self.debug.publish(markers(stamp, self.target, self.config, result, evidence))
        if not self.output:
            return
        payload = dict(header=dict(stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec), frame_id=self.target),
                       corridor_state=int(result.state), instantaneous_state=int(evidence.state),
                       reason=evidence.reason, distance_valid=result.distance_valid,
                       nearest_clearance_m=result.clearance if result.distance_valid else None,
                       footprint_overlap=result.overlap, surface=result.surface,
                       coverage=evidence.coverage, unknown_gap_rad=evidence.unknown_gap_rad)
        payload.update(uncertain_fields(result))
        if scan:
            payload.update(scan_time=scan.scan_time if np.isfinite(scan.scan_time) else None,
                           time_increment=scan.time_increment if np.isfinite(scan.time_increment) else None)
        if self.include_clusters:
            payload["clusters"] = [dict(asdict(c), point_count=c.count, observed_extent_m=c.extent)
                                   for c in evidence.clusters]
        if self.timing and start is not None:
            payload.update(core_ms=core_ms, callback_before_output_ms=(perf_counter_ns()-start)/1e6,
                           source_age_ms=age*1000)
        self.output.publish(String(data=json.dumps(payload, allow_nan=False)))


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
