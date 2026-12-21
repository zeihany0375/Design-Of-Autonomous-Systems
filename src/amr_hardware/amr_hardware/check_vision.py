"""Watch the camera and the lane detector on the bench. Sends nothing."""

import argparse
from collections import Counter
import json
import math
import time

from amr_msgs.msg import LaneInfo
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener

from .check_inputs import (
    INPUTS, NS, Stream, camera_pairs, inspect_message, json_values, rotation_matrix,
    stamp_ns, summarize_stream,
)


OPTICAL = "camera_optical_frame"
BASE = "base_footprint"
SENSORS = {key: INPUTS[key] for key in ("image", "camera_info")}
MAX_AGE_MS = 250.


def timing(stamps, fps):
    intervals = np.diff(stamps) / 1e6
    if not len(intervals) or min(intervals) <= 0:
        return dict(source_hz=None, estimated_missing_frames=None)
    return dict(source_hz=1000 / intervals.mean(),
                estimated_missing_frames=int(np.maximum(np.rint(intervals * fps / 1000) - 1, 0).sum()),
                interval_std_ms=intervals.std(), longest_interval_ms=intervals.max())


def score(results, reference):
    """References are (center y at x=0, tangent angle in degrees) from left to right."""
    lateral, heading = [], []
    wrong_count = 0
    for result in results:
        if len(result["lanes"]) != len(reference):
            wrong_count += 1
            continue
        for lane, (y0, angle) in zip(result["lanes"], reference):
            y = y0 + result["lookahead_m"] * math.tan(math.radians(angle))
            lateral.append(abs(lane["center_y_m"] - y))
            heading.append(abs(math.degrees(lane["heading_error_rad"]) - angle))
    dy, da = max(lateral, default=None), max(heading, default=None)
    passed = not wrong_count and (not reference or (dy is not None and dy <= .03 and da <= 3.))
    return dict(status="BLOCKED" if not results else "PASS" if passed else "FAIL",
                references_m_deg=reference, wrong_lane_count_frames=wrong_count,
                comparisons=len(lateral), max_abs_center_m=dy, max_abs_heading_deg=da)


class Checker(Node):
    def __init__(self, args):
        super().__init__("vision_bench_checker")
        self.args = args
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.streams = {role: Stream() for role in SENSORS}
        self.results = {}
        self.debug = set()
        self.errors = Counter()
        self.watchdogs = 0
        self.start = self.end = 0
        for role, (topic, typ) in SENSORS.items():
            self.create_subscription(typ, topic, self.observer(role), qos_profile_sensor_data)
        self.create_subscription(LaneInfo, "/lane_info", self.geometry, 5)
        self.create_subscription(Image, "/debug/lane", self.overlay, qos_profile_sensor_data)

    def observer(self, role):
        def observe(msg):
            now = time.time_ns()
            stamp = stamp_ns(msg.header.stamp)
            if not self.start <= stamp < self.end:
                # A broken clock or delayed publisher must not disappear silently.
                if self.start <= now < self.end and not 0 <= now-stamp <= MAX_AGE_MS*1e6:
                    self.errors["out-of-window stale or future frame"] += 1
                return
            stream = self.streams[role]
            stream.last, issues, _ = inspect_message(role, msg, (), OPTICAL)
            stream.issues.update(issues)
            if stream.last.get("size") != self.args.size:
                stream.issues["Unexpected resolution"] += 1
            if not 0 <= now - stamp <= MAX_AGE_MS * 1e6:
                stream.issues["Stale or future input"] += 1
            stream.samples.append((stamp, time.monotonic(), now, msg.header.frame_id, stream.last["size"]))
        return observe

    def geometry(self, msg):
        now = time.time_ns()
        try:
            stamp = stamp_ns(msg.header.stamp)
            result = dict(valid=msg.valid, lookahead_m=msg.lookahead_m, reason=msg.reason,
                          lanes=[dict(center_y_m=lane.center_y_m, heading_error_rad=lane.heading_error_rad)
                                 for lane in msg.lanes])
            if result["reason"] == "stale camera input":
                if self.start <= now < self.end or self.start <= stamp < self.end:
                    self.watchdogs += 1
                return  # Reuses the previous source stamp. Never count as another detection.
            if not self.start <= stamp < self.end:
                return
            if (msg.header.frame_id != BASE or stamp in self.results or
                    result["valid"] != bool(result["lanes"]) or
                    not math.isfinite(result["lookahead_m"]) or result["lookahead_m"] <= 0 or
                    any(not math.isfinite(lane[key]) for lane in result["lanes"]
                        for key in ("center_y_m", "heading_error_rad"))):
                raise ValueError
            if not result["valid"] and result["reason"] != "no supported boundary pair":
                self.errors[result["reason"]] += 1
            self.results[stamp] = (result, (now - stamp) / 1e6)
        except (ValueError, TypeError, KeyError):
            self.errors["malformed or duplicate lane result"] += 1

    def overlay(self, image):
        stamp = stamp_ns(image.header.stamp)
        if self.start <= stamp < self.end:
            if (image.header.frame_id != OPTICAL or image.encoding != "bgr8" or
                    [image.width, image.height] != self.args.size):
                self.errors["unexpected debug metadata"] += 1
            self.debug.add(stamp)

    def report(self):
        report = {}
        for role, (topic, typ) in SENSORS.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            report[role] = summarize_stream(self.streams[role], topic, f"sensor_msgs/msg/{typ.__name__}",
                                            qos_profile_sensor_data, endpoints)
            if len(endpoints) > 1:
                self.errors["multiple publishers on " + topic] += 1
        images, infos = (self.streams[role].samples for role in ("image", "camera_info"))
        stamps = [row[0] for row in images]
        pairs = camera_pairs(images, infos)
        matched = set(stamps) & {row[0] for row in infos}
        unmatched = len(images) + len(infos) - 2 * len(matched)
        cadence = timing(stamps, self.args.fps)
        report["capture"] = dict(**cadence, **pairs, unmatched_messages=unmatched,
                                 expected_hz=self.args.fps)
        if unmatched or pairs["mismatched_metadata"]:
            self.errors["pairing"] += 1
        if cadence["estimated_missing_frames"]:
            self.errors["source gaps"] += 1
        if stamps and (self.end - stamps[-1] > MAX_AGE_MS * 1e6 or
                       stamps[0] - self.start > MAX_AGE_MS * 1e6):
            self.errors["camera silent at window edge"] += 1
        for stamp in stamps:
            try:
                tf = self.tf.lookup_transform(BASE, OPTICAL, Time(nanoseconds=stamp)).transform
                rotation = rotation_matrix(tf.rotation)
                if (not np.isfinite([tf.translation.x, tf.translation.y, tf.translation.z]).all()
                        or rotation[1, 0] >= 0 or rotation[2, 1] >= 0 or rotation[0, 2] <= 0
                        or not tf.translation.z > 0):
                    raise ValueError
            except (TransformException, ValueError):
                self.errors["missing or invalid optical TF"] += 1
        report["tf"] = dict(checked=len(stamps), failures=self.errors["missing or invalid optical TF"])

        data = [self.results[key] for key in sorted(matched & self.results.keys())]
        results = [result for result, _ in data]
        ages = [age for _, age in data]
        if matched != self.results.keys():
            self.errors["unmatched geometry"] += 1
        if ages and (min(ages) < 0 or max(ages) > MAX_AGE_MS):
            self.errors["future or stale geometry"] += 1
        if matched and not matched & self.debug:
            self.errors["no matching overlay"] += 1
        report["lane"] = dict(matched=len(data), missing=len(matched)-len(data),
                              valid=sum(r["valid"] for r in results), watchdogs=self.watchdogs,
                              debug_matches=len(matched & self.debug),
                              reasons=Counter(r["reason"] for r in results if not r["valid"]),
                              latency_ms=dict(zip(("median", "p95", "max"),
                                                  np.percentile(ages, [50, 95, 100]))) if ages else None)
        if self.args.reference is not None:
            report["accuracy"] = score(results, self.args.reference)
        statuses = {item.get("status") for item in report.values()}
        report["issues"] = self.errors
        report["status"] = ("FAIL" if self.errors or self.watchdogs or "FAIL" in statuses else
                            "BLOCKED" if "BLOCKED" in statuses or not data else "PASS")
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.)
    parser.add_argument("--fps", type=float, default=30.)
    parser.add_argument("--size", type=int, nargs=2, default=[640, 480])
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--reference", action="append", type=float, nargs=2, metavar=("Y0_M", "DEG"))
    group.add_argument("--expect-empty", action="store_const", const=[], dest="reference")
    args = parser.parse_args()
    if not 1 <= args.seconds <= 60 or not 0 < args.fps <= 120 or min(args.size) <= 0:
        parser.error("Use 1-60 s, 0 < fps <= 120 and positive dimensions")
    if args.reference and any(not math.isfinite(y) or not -90 < a < 90 for y, a in args.reference):
        parser.error("Use finite y0 and a forward tangent angle (-90, 90)")
    rclpy.init(args=[])
    node = Checker(args)
    try:
        # Use a common acquisition window including edge pairs. Allow discovery
        # before it opens and drain in-flight samples after it closes.
        node.start = time.time_ns() + NS
        node.end = node.start + int(args.seconds * NS)
        deadline = time.monotonic() + 1 + args.seconds + .5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        report = node.report()
        print(json.dumps(json_values(report), indent=2, allow_nan=False))
        return {"PASS": 0, "FAIL": 1, "BLOCKED": 2}[report["status"]]
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
