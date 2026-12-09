"""Inspect the external ROS 2 inputs expected by the integration launch."""
import argparse
from collections import Counter, defaultdict, deque
from dataclasses import dataclass, field
import json
import math
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, QoSCompatibility, QoSProfile, ReliabilityPolicy,
                       qos_check_compatible, qos_profile_sensor_data)
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from mct443s_navigation.core.inertial import imu_sample
from mct443s_navigation.core.kinematics import wheel_positions
from mct443s_navigation.core.lane import GroundCamera
from mct443s_navigation.core.obstacle import Scan, validate as validate_scan
from mct443s_navigation.lane_detection import rotation_matrix


NS = 1_000_000_000
CLOCK_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
INPUTS = {
    "image": ("/camera/image_raw", Image),
    "camera_info": ("/camera/camera_info", CameraInfo),
    "scan": ("/scan", LaserScan),
    "joint": ("/joint_states", JointState),
    "imu": ("/imu/data", Imu),
}
CHANNELS = {"mono8": 1, "bgr8": 3, "rgb8": 3}
TF_INPUTS = ("image", "scan", "imu")


@dataclass
class Stream:
    samples: deque = field(default_factory=lambda: deque(maxlen=8192))
    issues: Counter = field(default_factory=Counter)
    encodings: Counter = field(default_factory=Counter)
    last: dict = field(default_factory=dict)


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def vector(value):
    return [value.x, value.y, value.z]


def inspect_message(role, msg, names, expected):
    findings = []
    frame = msg.header.frame_id
    data = {}
    encodings = {}
    try:
        if role == "image":
            width = CHANNELS.get(msg.encoding)
            if not width:
                findings.append("Unsupported image encoding")
            elif not msg.width or not msg.height or msg.step < width*msg.width or len(msg.data) != msg.step*msg.height:
                findings.append("Malformed image dimensions, stride or payload")
            data = dict(encoding=msg.encoding, size=[msg.width, msg.height])
        elif role == "camera_info":
            matrix = np.asarray(msg.k).reshape(3, 3)
            data = dict(size=[msg.width, msg.height], K=list(msg.k), distortion_model=msg.distortion_model)
            GroundCamera(matrix, np.eye(3), np.zeros(3))
            sizes = {"": 0, "plumb_bob": 5, "rational_polynomial": 8}
            if (msg.distortion_model not in sizes or not np.isfinite(msg.d).all() or
                    len(msg.d) not in (0, sizes[msg.distortion_model])):
                findings.append("Unsupported distortion model or coefficients")
            if (not msg.width or not msg.height or msg.binning_x > 1 or msg.binning_y > 1 or
                    msg.roi.x_offset or msg.roi.y_offset or msg.roi.width not in (0, msg.width) or
                    msg.roi.height not in (0, msg.height)):
                findings.append("Unsupported CameraInfo dimensions, binning or ROI")
        elif role == "scan":
            numeric = {key: getattr(msg, key) for key in ("angle_min", "angle_max", "angle_increment",
                       "range_min", "range_max", "scan_time", "time_increment")}
            data = dict(ranges=len(msg.ranges), **numeric)
            values = np.asarray(msg.ranges)
            finite = np.isfinite(values)
            encodings = {"+inf": int(np.isposinf(values).sum()), "-inf": int(np.isneginf(values).sum()),
                         "nan": int(np.isnan(values).sum()), "finite_outside_range": int(
                             (finite & ((values < msg.range_min) | (values > msg.range_max) | (values <= 0))).sum())}
            validate_scan(Scan(msg.ranges, **numeric, intensities=msg.intensities))
        elif role == "joint":
            data = dict(names=list(msg.name), positions=len(msg.position), velocities=len(msg.velocity))
            wheel_positions(msg.name, msg.position, *names)
            if msg.velocity and (len(msg.velocity) != len(msg.name) or not np.isfinite(msg.velocity).all()):
                findings.append("Malformed optional joint velocities")
        elif role == "imu":
            data = dict(angular_velocity=vector(msg.angular_velocity), linear_acceleration=vector(msg.linear_acceleration),
                        orientation_available=msg.orientation_covariance[0] != -1,
                        angular_velocity_covariance=list(msg.angular_velocity_covariance),
                        linear_acceleration_covariance=list(msg.linear_acceleration_covariance),
                        orientation_covariance=list(msg.orientation_covariance))
            imu_sample(1., data["angular_velocity"], data["linear_acceleration"],
                       msg.angular_velocity_covariance, np.eye(3))
            if msg.linear_acceleration_covariance[0] == -1 or not np.isfinite(msg.linear_acceleration_covariance).all():
                findings.append("Acceleration unavailable or covariance invalid")
            if not np.isfinite(msg.orientation_covariance).all():
                findings.append("Invalid orientation covariance")
    except ValueError as error:
        findings.append(str(error))
    if role != "joint" and (not frame or frame.startswith("/") or (expected and frame != expected)):
        findings.append("Missing or unexpected sensor frame")
    return data, findings, encodings


def camera_pairs(image, info):
    images = {sample[0]: sample[3:5] for sample in image if sample[0] > 0}
    infos = {sample[0]: sample[3:5] for sample in info if sample[0] > 0}
    matched = images.keys() & infos.keys()
    if not matched:
        return dict(exact_matches=0, mismatched_metadata=0, interior_unmatched=None)
    lo, hi = min(matched), max(matched)
    return dict(exact_matches=len(matched), mismatched_metadata=sum(images[key] != infos[key] for key in matched),
                interior_unmatched=sum(lo < stamp < hi for stamp in images.keys() ^ infos.keys()))


def progression(samples):
    return all(first < second for first, second in zip(samples, samples[1:]))


def publisher_id(info):
    gid = info.get("publisher_gid")
    if isinstance(gid, dict):
        gid = gid.get("data")
    return bytes(gid).hex() if gid and any(gid) else ""


class InputChecker(Node):
    def __init__(self, args):
        super().__init__("integration_input_checker",
                         parameter_overrides=[Parameter("use_sim_time", value=not args.wall_time)])
        self.options = args
        self.tf = Buffer(node=self, cache_time=Duration(seconds=args.seconds+2))
        self.listener = TransformListener(self.tf, self)
        self.streams = {role: Stream() for role in INPUTS}
        self.clock = Stream()
        self.authorities = defaultdict(set)
        self.profiles = {}
        for role, (_, msg_type) in INPUTS.items():
            topic = getattr(args, role + "_topic")
            self.profiles[role] = (topic, f"sensor_msgs/msg/{msg_type.__name__}", qos_profile_sensor_data)
            self.create_subscription(msg_type, topic, self.sensor_callback(role), qos_profile_sensor_data)
        if not args.wall_time:
            self.create_subscription(Clock, "/clock", self.observe_clock, CLOCK_QOS)
        for topic, qos in (("/tf", QoSProfile(depth=100)),
                           ("/tf_static", QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))):
            self.create_subscription(TFMessage, topic, self.tf_callback(topic), qos)

    def observe_clock(self, message):
        self.clock.samples.append((stamp_ns(message.clock), time.monotonic()))

    def tf_callback(self, topic):
        def observe(message, info):
            gid = publisher_id(info)
            for item in message.transforms:
                self.authorities[item.child_frame_id].add((item.header.frame_id, gid, topic))
        return observe

    def sensor_callback(self, role):
        def observe(msg):
            tick = time.monotonic()
            now = self.get_clock().now().nanoseconds
            expected = getattr(self.options, "optical_frame" if role == "camera_info" else role+"_frame", "")
            stream = self.streams[role]
            stream.last, issues, encodings = inspect_message(
                role, msg, (self.options.left_joint, self.options.right_joint), expected)
            stream.issues.update(issues)
            stream.encodings.update(encodings)
            stream.samples.append((stamp_ns(msg.header.stamp), tick, now, msg.header.frame_id, stream.last.get("size")))
        return observe

    def stream_report(self, role):
        topic, expected_type, qos = self.profiles[role]
        return summarize_stream(self.streams[role], topic, expected_type, qos,
                                self.get_publishers_info_by_topic(topic))

    def report(self):
        report = {role: self.stream_report(role) for role in self.streams}
        pairs = camera_pairs(self.streams["image"].samples, self.streams["camera_info"].samples)
        report["camera_pairing"] = {
            "status": "BLOCKED" if not all(self.streams[role].samples for role in ("image", "camera_info"))
            else "FAIL" if (not pairs["exact_matches"] or pairs["mismatched_metadata"] or pairs["interior_unmatched"])
            else "PASS", **pairs}
        for role in TF_INPUTS:
            samples = self.streams[role].samples
            attempts = list(samples)[-5:]
            failures = []
            for stamp, _, _, frame, _ in attempts:
                try:
                    if stamp <= 0 or not frame:
                        raise ValueError("Missing source timestamp or frame")
                    transform = self.tf.lookup_transform(self.options.base_frame, frame, Time(nanoseconds=stamp))
                    rotation = rotation_matrix(transform.transform.rotation)
                    if role == "image":
                        # Check the optical-axis convention against the proposed body axes.
                        if rotation[1, 0] >= 0 or rotation[2, 1] >= 0 or rotation[0, 2] <= 0:
                            raise ValueError("Optical axes do not point right, down and forward in the proposed mounting")
                except (ValueError, TransformException) as error:
                    failures.append(str(error))
            report[role+"_tf"] = dict(status="BLOCKED" if not attempts else "FAIL" if failures else "PASS",
                                     checked=len(attempts), failures=list(dict.fromkeys(failures)))

        if self.options.wall_time:
            report["clock"] = dict(status="PASS", mode="explicit wall time")
        else:
            stamps = [r[0] for r in self.clock.samples]
            offered = self.get_publishers_info_by_topic("/clock")
            advances = len(stamps) >= 2 and stamps[-1] > stamps[0] and all(
                a <= b for a, b in zip(stamps, stamps[1:]))
            incompatible = (offered and not any(endpoint.topic_type == "rosgraph_msgs/msg/Clock" and
                            qos_check_compatible(endpoint.qos_profile, CLOCK_QOS)[0]
                            != QoSCompatibility.ERROR for endpoint in offered))
            report["clock"] = dict(status="FAIL" if len(offered)>1 or incompatible else
                                   "BLOCKED" if len(stamps)<2 else "PASS" if advances else "FAIL",
                                   publishers=len(offered), observed=len(stamps), advancing=advances)
        relevant = {self.options.base_frame}
        relevant.update(row[3] for role in TF_INPUTS for row in self.streams[role].samples if row[3])
        report["tf_authorities"] = authority_report(self.authorities, relevant)
        return report


def authority_report(authorities, relevant):
    observed = {child: sorted(authorities[child]) for child in sorted(relevant & authorities.keys())}
    duplicates = [child for child, sources in observed.items()
                  if len({parent for parent, _, _ in sources}) > 1
                  or len({gid for _, gid, _ in sources if gid}) > 1]
    observable = observed and all(any(gid for _, gid, _ in sources) for sources in observed.values())
    return dict(status="FAIL" if duplicates else "PASS" if observable else "BLOCKED",
                duplicates=duplicates, observed=observed,
                note="Observed direct child authorities. Confirm configured intermediate and odometry owners with Member A.")


def summarize_stream(stream, topic, expected_type, qos, endpoints):
    offers = [{"node": endpoint.node_namespace.rstrip("/") + "/" + endpoint.node_name,
               "type": endpoint.topic_type, "reliability": endpoint.qos_profile.reliability.name,
               "durability": endpoint.qos_profile.durability.name,
               "compatibility": qos_check_compatible(endpoint.qos_profile, qos)[0].name}
              for endpoint in endpoints]
    compatible = any(offer["type"] == expected_type and offer["compatibility"] != "ERROR" for offer in offers)
    samples = stream.samples
    stamps = [sample[0] for sample in samples]
    ages = [(now-stamp)/1e6 for stamp, _, now, _, _ in samples if now and stamp]
    elapsed = samples[-1][1]-samples[0][1] if len(samples)>1 else 0.
    issues = list(stream.issues)
    if offers and (not compatible or any(offer["type"] != expected_type for offer in offers)):
        issues.append("Unexpected type or incompatible publisher QoS")
    if any(stamp <= 0 for stamp in stamps) or not progression(stamps):
        issues.append("Nonpositive, duplicate or non-increasing source stamp")
    # Report age without changing any adapter freshness policy.
    if ages and min(abs(age) for age in ages) > 5000:
        issues.append("Observed stamps disagree with the selected ROS clock by more than five seconds")
    return dict(status="FAIL" if issues else "BLOCKED" if len(samples)<2 or not ages else "PASS",
                topic=topic, expected_type=expected_type, publishers=offers, samples=len(samples),
                receive_hz=round((len(samples)-1)/elapsed, 2) if elapsed else None,
                age_ms=[round(min(ages), 3), round(max(ages), 3)] if ages else None,
                frames=sorted({row[3] for row in samples}), issues=issues, latest=stream.last,
                observed_range_encodings=dict(stream.encodings) if stream.encodings else None)


def options():
    parser = argparse.ArgumentParser(description=__doc__)
    for role, (default, _) in INPUTS.items():
        parser.add_argument("--"+role.replace("_","-")+"-topic", default=default)
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--optical-frame", dest="image_frame", default="")
    parser.add_argument("--scan-frame", default="")
    parser.add_argument("--imu-frame", default="")
    parser.add_argument("--left-joint", default="Left_Wheel_Joint")
    parser.add_argument("--right-joint", default="Right_Wheel_Joint")
    parser.add_argument("--wall-time", action="store_true")
    parser.add_argument("--seconds", type=float, default=5.)
    args = parser.parse_args()
    args.optical_frame = args.image_frame
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 30:
        parser.error("--seconds must be between 1 and 30")
    return args


def main():
    args = options()
    rclpy.init(args=[])
    node = InputChecker(args)
    try:
        end = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.05, max(0., end-time.monotonic())))
        report = node.report()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(json_values(report), indent=2, allow_nan=False))
    statuses = {result["status"] for result in report.values()}
    return 1 if "FAIL" in statuses else 2 if "BLOCKED" in statuses else 0


def json_values(value):
    if isinstance(value, np.generic):
        return json_values(value.item())
    if isinstance(value, dict):
        return {key: json_values(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_values(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return value


if __name__ == "__main__":
    raise SystemExit(main())
