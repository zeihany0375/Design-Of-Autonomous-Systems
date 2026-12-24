"""ROS 2 wrapper for the calibrated lane detector."""

from dataclasses import asdict

from amr_msgs.msg import LaneEstimate, LaneInfo, TrackState
import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
import numpy as np
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from .core.lane import GroundCamera, LaneConfig, LaneResult, detect, prepare_directions
from .lane_debug import overlay
from .transforms import rotation_matrix


def lane_message(stamp, frame, result):
    message = LaneInfo(valid=result.valid, lookahead_m=float(result.lookahead_m), reason=result.reason,
                       lanes=[LaneEstimate(**asdict(lane)) for lane in result.lanes])
    message.header.stamp = stamp
    message.header.frame_id = frame
    return message


class LaneDetection(Node):
    def __init__(self, trace=None):
        super().__init__("lane_detection")
        self.trace = trace
        self.config = LaneConfig(**{
            name: self.declare_parameter(name, value).value
            for name, value in asdict(LaneConfig()).items()
        })
        self.base = self.declare_parameter("base_frame", "base_footprint").value
        self.max_age = Duration(seconds=self.declare_parameter("max_age_s", 0.25).value)
        if self.max_age.nanoseconds <= 0:
            raise ValueError("max_age_s must be positive")
        self.bridge = CvBridge()
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.last_stamp = None
        self.expired = True
        self.track = None
        self.prepared = False
        self.create_subscription(TrackState, "track_state", self.read_track, 5)
        debug_topic = self.declare_parameter("debug_topic", "debug/lane").value
        self.debug = (self.create_publisher(Image, debug_topic,
                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
                      if self.declare_parameter("publish_debug", False).value else None)
        self.output = self.create_publisher(LaneInfo, "lane_info", 5)
        # Keep only the newest picture. If one takes long, a queue would make all the following ones late.
        image = message_filters.Subscriber(
            self, Image, self.declare_parameter("image_topic", "/camera/image_raw").value,
            qos_profile=QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        info = message_filters.Subscriber(
            self, CameraInfo, self.declare_parameter("info_topic", "/camera/camera_info").value,
            qos_profile=qos_profile_sensor_data)
        if trace:
            image.registerCallback(lambda msg: trace("image", msg.header.stamp))
            info.registerCallback(lambda msg: trace("info", msg.header.stamp))
        self.sync = message_filters.TimeSynchronizer([image, info], 5)
        self.sync.registerCallback(self.process)
        self.jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True), post_callback=self.reset_clock)
        self.create_timer(min(0.05, self.max_age.nanoseconds / 1e9), self.watchdog)

    def reset_clock(self, _jump):
        if self.last_stamp is not None and not self.expired:
            self.publish(self.last_stamp.to_msg(), self.invalid("clock reset"))
        self.last_stamp = None
        self.expired = True
        with self.sync.lock:
            for queue in self.sync.queues:
                queue.clear()

    def read_track(self, msg):
        self.track = msg

    def direction(self, stamp):
        """Where the lane pointed, seen from the robot, when the picture was taken. 0 if not known."""
        if self.track is None:
            return 0.
        gap = (Time.from_msg(self.track.header.stamp)-stamp).nanoseconds*1e-9
        return self.track.yaw_rate_radps*gap-self.track.heading_rad if abs(gap) < .5 else 0.

    def invalid(self, reason):
        return LaneResult(self.config.lookahead_m, reason=reason)

    def publish(self, stamp, result):
        self.output.publish(lane_message(stamp, self.base, result))

    def watchdog(self):
        if self.last_stamp is not None and not self.expired:
            if self.get_clock().now() - self.last_stamp > self.max_age:
                self.expired = True
                self.publish(self.last_stamp.to_msg(), self.invalid("stale camera input"))

    def process(self, image, info):
        trace = self.trace
        source = image.header.stamp
        if trace:
            trace("start", source)
        try:
            stamp = Time.from_msg(image.header.stamp)
        except ValueError:
            self.publish(image.header.stamp, self.invalid("invalid camera timestamp"))
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        age = self.get_clock().now() - stamp
        self.expired = age > self.max_age or age.nanoseconds < 0 or not stamp.nanoseconds
        frame, evidence, camera = None, {}, None
        try:
            if self.expired:
                raise ValueError("invalid or stale camera timestamp")
            if image.encoding not in ("mono8", "bgr8", "rgb8"):
                raise ValueError("unsupported image encoding")
            mono = image.encoding == "mono8"
            channels = 1 if mono else 3
            if (not image.width or not image.height or image.step < image.width * channels or
                    len(image.data) != image.step * image.height):
                raise ValueError("malformed image dimensions or data")
            frame = self.bridge.imgmsg_to_cv2(image, "mono8" if mono else "bgr8")
            if ((image.width, image.height) != (info.width, info.height) or
                    not image.header.frame_id or image.header.frame_id != info.header.frame_id or
                    info.binning_x > 1 or info.binning_y > 1 or
                    info.roi.x_offset or info.roi.y_offset or
                    info.roi.width not in (0, image.width) or
                    info.roi.height not in (0, image.height)):
                raise ValueError("camera calibration does not match image")
            if trace:
                trace("converted", source)
            transform = self.buffer.lookup_transform(self.base, image.header.frame_id, stamp).transform
            if trace:
                trace("tf_done", source)
            t = transform.translation
            if info.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
                raise ValueError("unsupported camera distortion model")
            coefficients = np.array(info.d)
            expected = {"plumb_bob": 5, "rational_polynomial": 8}.get(info.distortion_model, 0)
            if not np.isfinite(coefficients).all() or len(coefficients) not in (0, expected):
                raise ValueError("invalid camera distortion coefficients")
            camera = GroundCamera(np.reshape(info.k, (3, 3)), rotation_matrix(transform.rotation),
                                  [t.x, t.y, t.z], coefficients)
            if trace:
                trace("prepared", source)
            if not self.prepared:
                self.prepared = True
                prepare_directions(frame.shape, camera, self.config)
            result = detect(frame, camera, self.config, evidence if self.debug else None, self.direction(stamp))
            if trace:
                trace("core_done", source)
        except (ValueError, TransformException, CvBridgeError, cv2.error) as error:
            result = self.invalid(str(error))
        if trace:
            trace("geometry_start", source)
        self.publish(image.header.stamp, result)
        if trace:
            trace("geometry_done", source)
        if self.debug and frame is not None:
            rendered = overlay(frame, result, evidence, camera, self.config)
            if trace:
                trace("overlay_done", source)
            msg = self.bridge.cv2_to_imgmsg(rendered, "bgr8")
            if trace:
                trace("debug_converted", source)
            msg.header = image.header
            self.debug.publish(msg)
        if trace:
            trace("end", source)


def main():
    rclpy.init()
    node = None
    try:
        node = LaneDetection()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        # SIGTERM can invalidate a publisher while a frame is being processed.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
