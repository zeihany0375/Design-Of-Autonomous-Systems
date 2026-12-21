"""Check live simulator topics and compare same-stamp clean and delivered samples."""

import argparse
from collections import Counter, defaultdict
from functools import partial
import json
from math import tau
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import String
from mct443s_simulation.noise_config import load_profile


STREAMS = {
    "image": (Image, "/camera/image_raw", "/sim/camera/image_raw", "camera_optical_frame", 30),
    "info": (CameraInfo, "/camera/camera_info", None, "camera_optical_frame", 30),
    "scan": (LaserScan, "/scan", "/sim/scan", "LiDAR_Link", 10),
    "joint": (JointState, "/joint_states", "/sim/joint_states/raw", "", 50),
    "imu": (Imu, "/imu/data", "/sim/imu/raw", "IMU_Link", 100),
}


def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def vector(msg):
    return np.array([msg.x, msg.y, msg.z])


class SmokeProbe(Node):
    def __init__(self, profile):
        super().__init__("sensor_noise_smoke")
        self.profile = profile
        self.noise = load_profile(Path(__file__).resolve().parents[2] / "src/mct443s_simulation/config/sensor_noise.yaml", profile)
        self.noisy = profile != "baseline"
        self.stamps = defaultdict(list)
        self.raw_stamps = defaultdict(list)
        self.pending = defaultdict(dict)
        self.pairs = Counter()
        self.counts = Counter()
        self.errors = Counter()
        self.residuals = defaultdict(list)
        for role, (kind, topic, raw, _, _) in STREAMS.items():
            self.create_subscription(kind, topic, self.callback(role, False), qos_profile_sensor_data)
            if raw and (self.noisy or role in ("imu", "scan")):
                self.create_subscription(kind, raw, self.callback(role, True), qos_profile_sensor_data)
        self.create_subscription(String, "/perception/dev/lane_info", self.lane, 5)
        self.create_subscription(String, "/perception/dev/obstacle_info", self.obstacle, 5)
        self.create_subscription(DiagnosticArray, "/perception/diagnostics", self.estimator, 5)
        self.create_subscription(Odometry, "/odom", partial(self.count, "odom"), 5)

    def count(self, key, _msg):
        self.counts[key] += 1

    def lane(self, msg):
        result = json.loads(msg.data)
        self.counts["lane_" + ("valid" if result["valid"] else result["reason"])] += 1

    def obstacle(self, msg):
        self.counts["obstacle_" + str(json.loads(msg.data)["reason"])] += 1

    def estimator(self, msg):
        for status in msg.status:
            method = next(value.value for value in status.values if value.key == "method")
            self.counts[f"estimator_{json.loads(method)}_{status.message}"] += 1
            values = {item.key: item.value for item in status.values}
            if values.get("encoder_available") == "true" and values.get("imu_available") == "true":
                self.counts["estimator_both_inputs_fresh"] += 1

    def callback(self, role, clean):
        def observe(msg):
            t = stamp(msg)
            _, _, raw, frame, _ = STREAMS[role]
            if msg.header.frame_id != frame:
                self.errors[role + "_frame"] += 1
            (self.raw_stamps if clean else self.stamps)[role].append(t)
            if not raw or (not self.noisy and role in ("image", "joint")):
                return
            pending = self.pending[role, clean]
            peer = self.pending[role, not clean].pop(t, None)
            if peer is not None:
                first, second = (msg, peer) if clean else (peer, msg)
                self.compare(role, first, second)
                self.pairs[role] += 1
            else:
                pending[t] = msg
                if len(pending) > 6:
                    del pending[next(iter(pending))]
        return observe

    def compare(self, role, clean, noisy):
        if role == "imu":
            self.residuals["gyro"].append(vector(noisy.angular_velocity) - vector(clean.angular_velocity))
            self.residuals["accel"].append(vector(noisy.linear_acceleration) - vector(clean.linear_acceleration))
            if noisy.orientation_covariance[0] != -1:
                self.errors["orientation"] += 1
            for key, sigma in (("angular_velocity_covariance", self.noise.gyro.white_sigma),
                               ("linear_acceleration_covariance", self.noise.accel.white_sigma)):
                expected = np.asarray(getattr(clean, key)).reshape(3, 3) + np.diag(np.square(sigma))
                if not np.allclose(np.asarray(getattr(noisy, key)).reshape(3, 3), expected):
                    self.errors[key] += 1
        elif role == "scan":
            geometry = ("angle_min", "angle_max", "angle_increment", "range_min", "range_max", "intensities")
            if (any(getattr(clean, name) != getattr(noisy, name) for name in geometry)
                    or noisy.time_increment != 0.0 or not np.isclose(noisy.scan_time, .1)):
                self.errors["scan_metadata"] += 1
            raw, delivered = np.array(clean.ranges), np.array(noisy.ranges)
            if not np.array_equal(raw[np.isposinf(raw)], delivered[np.isposinf(raw)]):
                self.errors["scan_no_returns"] += 1
            valid = np.isfinite(raw) & (raw >= clean.range_min) & (raw < clean.range_max - 1e-6)
            returned = valid & np.isfinite(delivered)
            self.counts["scan_valid"] += int(valid.sum())
            self.counts["scan_hits_to_nan"] += int((valid & np.isnan(delivered)).sum())
            self.residuals[role].append(delivered[returned] - raw[returned])
            if not self.noisy and not np.array_equal(raw, delivered, equal_nan=True):
                self.errors["baseline_scan_identity"] += 1
        elif role == "joint":
            step = tau / 600
            error = np.subtract(noisy.position, clean.position)
            ticks = np.asarray(noisy.position) / step
            if (clean.name != noisy.name or not np.allclose(ticks, np.rint(ticks), rtol=0, atol=1e-9)
                    or np.any(np.abs(error) > step / 2 + 1e-9)):
                self.errors["wheel_quantization"] += 1
            self.residuals[role].append(error)
        else:
            metadata = ("width", "height", "step", "encoding", "is_bigendian")
            if any(getattr(clean, name) != getattr(noisy, name) for name in metadata):
                self.errors["image_metadata"] += 1
                return
            raw = np.frombuffer(clean.data, dtype=np.uint8)[::17]
            delivered = np.frombuffer(noisy.data, dtype=np.uint8)[::17]
            # Exclude source values near the rails so clipping does not bias this estimate.
            interior = (raw > 32) & (raw < 223)
            self.residuals[role].append(delivered[interior].astype(float) - raw[interior])

    def report(self):
        def rate(stamps):
            duration = (stamps[-1] - stamps[0]) / 1e9 if len(stamps) > 1 else 0.0
            return (len(stamps) - 1) / duration if duration > 0 else 0.0

        streams = {}
        for role, (_, topic, _, _, expected) in STREAMS.items():
            owners = [ep.node_name for ep in self.get_publishers_info_by_topic(topic)]
            owner = "ros_gz_bridge"
            if role in ("scan", "imu", "joint"):
                owner = "sensor_measurements"
            if self.noisy and role == "image":
                owner = "camera_measurements"
            if owners != [owner]:
                self.errors[role + "_ownership"] += 1
            stamps = self.stamps[role]
            hz = rate(stamps)
            clean_hz = rate(self.raw_stamps[role])
            # Harmonic's joint-state publication rate depends on its plugin build.
            target = expected or clean_hz or hz
            streams[role] = dict(owner=owners, count=len(stamps), hz_sim=round(hz, 2),
                                 clean_hz_sim=round(clean_hz, 2) if clean_hz else None,
                                 paired_clean=self.pairs[role])
            if len(stamps) < 6 or np.any(np.diff(stamps) <= 0) or not .85 * target <= hz <= 1.05 * target:
                self.errors[role + "_rate_or_stamps"] += 1
            if (role in ("imu", "scan") or self.noisy and role in ("image", "joint")) and self.pairs[role] < 5:
                self.errors[role + "_pairing"] += 1
        calibration_pairs = len(set(self.stamps["image"]) & set(self.stamps["info"]))
        if calibration_pairs < .85 * len(self.stamps["image"]):
            self.errors["calibration_pairing"] += 1
        stats = {}
        for role, samples in self.residuals.items():
            data = np.vstack(samples) if role in ("gyro", "accel") else np.concatenate(samples)
            if len(data):
                stats[role] = dict(samples=len(data), mean=np.asarray(data.mean(axis=0)).tolist(),
                                   std=np.asarray(data.std(axis=0)).tolist(),
                                   peak=float(np.max(np.abs(data))))
        if not self.noisy and any(stats.get(key, {}).get("peak", 0) for key in ("gyro", "accel")):
            self.errors["baseline_imu_identity"] += 1
        if not (self.counts["lane_valid"] or self.counts["lane_no supported boundary pair"]):
            self.errors["lane_processing"] += 1
        if not self.counts["estimator_both_inputs_fresh"]:
            self.errors["estimator_input"] += 1
        if not (self.counts["odom"] and self.counts["estimator_M2_VALID"]):
            self.errors["estimator_pose"] += 1
        if not any(key.startswith("obstacle_") for key in self.counts):
            self.errors["obstacle_output"] += 1
        return dict(streams=streams, calibration_pairs=calibration_pairs, stats=stats,
                    counts=dict(self.counts), errors=dict(self.errors))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=("baseline", "nominal", "stress"))
    parser.add_argument("--seconds", type=float, default=6.0, help="Wall time to collect messages.")
    args = parser.parse_args()
    rclpy.init()
    probe = SmokeProbe(args.profile)
    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=.1)
        report = probe.report()
        print(json.dumps(report, indent=2))
        return bool(report["errors"])
    finally:
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
