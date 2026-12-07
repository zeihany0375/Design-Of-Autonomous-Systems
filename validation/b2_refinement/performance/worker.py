"""Single-process roles for the isolated lane transport benchmark."""

import argparse
import json
import signal
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from mct443s_navigation.fixtures.lane_cases import make_cases
from mct443s_navigation.fixtures.mock import FixturePublisher, camera_messages
from mct443s_navigation.fixtures.model import Rig
from mct443s_navigation.lane_detection import LaneDetection


IMAGE = "/b1_mock/camera/image_raw"
INFO = "/b1_mock/camera/camera_info"
DEBUG = "/b2_perf/debug"
GEOMETRY = "/b2_dev/lane_info"
BASE = "b1_mock/base_link"
OPTICAL = "b1_mock/camera_optical"
SCENES = ("centered", "two_lanes", "low_light", "uneven_light", "clutter_with_lane", "noise")


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class CameraFeed(Node):
    """Replay prebuilt B1-style calibrated messages with a bounded scene schedule."""

    def __init__(self, options, records):
        super().__init__("performance_camera", namespace="/b1_mock")
        self.options, self.records = options, records
        self.image = self.create_publisher(Image, IMAGE, qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, INFO, qos_profile_sensor_data)
        rig = Rig()
        cases = make_cases(rig)
        self.frames = {name: camera_messages(cases[name][0], rig) for name in SCENES}
        self.static = StaticTransformBroadcaster(self)
        import math
        c, s = math.cos(rig.camera_pitch/2), math.sin(rig.camera_pitch/2)
        self.static.sendTransform(FixturePublisher.transform(
            self, "camera_optical", rig.camera_xyz,
            [-(c+s)/2, (c+s)/2, -(c-s)/2, (c-s)/2]))
        self.start = None
        self.done = False
        self.create_timer(1/options.rate, self.send)

    def send(self):
        now = time.monotonic_ns()
        if self.start is None:
            if not (self.image.get_subscription_count() and self.info.get_subscription_count()):
                return
            self.start = now
        elapsed = (now-self.start)/1e9
        stop = self.options.warmup + self.options.duration
        if elapsed < self.options.warmup:
            phase = "warmup"
        elif elapsed < stop:
            phase = "measured"
        elif elapsed < stop + .65:
            return
        elif elapsed < stop + 1.65:
            phase = "recovery"
        else:
            self.done = True
            return
        # Equal-time scene slots, independent of the configured frame rate.
        index = int(max(0., elapsed-self.options.warmup) / (self.options.duration/len(SCENES)))
        name = SCENES[min(index, len(SCENES)-1)] if phase == "measured" else SCENES[0]
        image, info = self.frames[name]
        stamp = self.get_clock().now()
        for msg in (image, info):
            msg.header.stamp = stamp.to_msg()
            msg.header.frame_id = OPTICAL
        image_start = time.monotonic_ns()
        self.image.publish(image)
        image_done = time.monotonic_ns()
        self.info.publish(info)
        self.records.append([stamp.nanoseconds, phase, name, image_start, image_done,
                             time.monotonic_ns()])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=("camera", "detector", "geometry", "debug"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--duration", type=float, default=31.)
    parser.add_argument("--warmup", type=float, default=3.)
    parser.add_argument("--rate", type=int, default=30)
    parser.add_argument("--threshold", type=int, default=100)
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("--untraced", action="store_true")
    options = parser.parse_args()
    records = []

    def trace(event, stamp):
        records.append([stamp_ns(stamp), event, time.monotonic_ns()])

    args = []
    if options.role == "detector":
        params = dict(image_topic=IMAGE, info_topic=INFO, base_frame=BASE, debug_topic=DEBUG,
                      publish_development_geometry="true",
                      publish_debug=str(options.debug).lower(), threshold=options.threshold)
        args = ["--ros-args"] + [part for key, val in params.items()
                                 for part in ("-p", f"{key}:={val}")]
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False

    def request_stop(_signal, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    started = time.process_time()
    if options.role == "camera":
        node = CameraFeed(options, records)
    elif options.role == "detector":
        node = LaneDetection(trace=None if options.untraced else trace)
    else:
        node = Node("performance_" + options.role)
        if options.role == "geometry":
            def geometry(msg):
                arrived = node.get_clock().now().nanoseconds
                monotonic = time.monotonic_ns()
                records.append([arrived, monotonic, json.loads(msg.data)])
            node.create_subscription(String, GEOMETRY, geometry, 5)
        else:
            def debug(msg):
                records.append([stamp_ns(msg.header.stamp), time.monotonic_ns(), msg.header.frame_id])
            node.create_subscription(Image, DEBUG, debug, qos_profile_sensor_data)
    try:
        if options.role == "camera":
            deadline = time.monotonic() + options.duration + options.warmup + 16
            while not node.done and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            if not node.done:
                raise RuntimeError("Camera session did not complete")
        else:
            while not stop_requested:
                rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        cpu_seconds = time.process_time()-started
        node.destroy_node()
        rclpy.try_shutdown()
        options.output.write_text(json.dumps(dict(cpu_seconds=cpu_seconds, records=records)))


if __name__ == "__main__":
    main()
