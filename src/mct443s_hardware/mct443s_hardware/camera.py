"""Stationary IMX219 raw image and exact CameraInfo publisher."""

from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

from .calibration import load_info
from .capture import acquisition_ns, capture, controls


def messages(bridge, frame, info, stamp_ns):
    if frame.shape != (info.height, info.width, 3) or frame.dtype != np.uint8:
        raise ValueError("Unexpected camera array shape or dtype")
    image = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
    image.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
    image.header.frame_id = "camera_optical_frame"
    info.header = image.header
    return image, info


class VisionCamera(Node):
    def __init__(self):
        super().__init__("vision_camera")
        if self.get_parameter("use_sim_time").value:
            raise ValueError("Physical camera requires use_sim_time:=false")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.index = param("camera_index", 0)
        self.size = param("width", 640), param("height", 480)
        if min(self.size) <= 0:
            raise ValueError("Width and height must be positive")
        # [0, 0] keeps libcamera's choice (central crop at 640x480).
        sensor = list(param("sensor_size", [0, 0]))
        self.sensor_size = tuple(sensor) if min(sensor) > 0 else None
        self.fps = param("fps", 30.)
        self.settings = controls(self.fps, param("auto_exposure", True),
                                 param("exposure_us", 0), param("analogue_gain", 0.))
        path = param("calibration_file", "")
        collect = param("collect_calibration", False)
        if collect and not path:
            self.get_logger().warning("Calibration collection only. Publishing uncalibrated K=0.")
            self.info = CameraInfo(width=self.size[0], height=self.size[1])
        else:
            self.info = load_info(path, self.size)
        self.bridge = CvBridge()
        self.images = self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
        self.infos = self.create_publisher(CameraInfo, "/camera/camera_info", qos_profile_sensor_data)
        self.last = 0
        self.next_log = 0

    def publish_latest(self, frames):
        if not frames:
            return
        frame, metadata = frames.popleft()
        stamp = acquisition_ns(metadata)
        if stamp <= self.last:
            raise ValueError("Non-increasing acquisition stamp. Check system clock and restart.")
        if not self.last:
            self.get_logger().info(f"First request metadata {metadata}")
        if stamp >= self.next_log:
            sample = {key: metadata.get(key) for key in
                      ("ExposureTime", "AnalogueGain", "FrameDuration", "ScalerCrop")}
            self.get_logger().info(f"Acquisition {stamp} ns {sample}")
            self.next_log = stamp + 1_000_000_000
        self.last = stamp
        image, info = messages(self.bridge, frame, self.info, stamp)
        self.infos.publish(info)
        self.images.publish(image)


def main():
    rclpy.init()
    node = None
    try:
        node = VisionCamera()
        with capture(node.index, node.size, node.settings, node.sensor_size) as frames:
            node.create_timer(0.25 / node.fps, lambda: node.publish_latest(frames))
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()
