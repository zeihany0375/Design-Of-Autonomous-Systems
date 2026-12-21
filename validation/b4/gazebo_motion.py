"""Capture Gazebo truth separately, inspect ROS bags, and replay recorded estimator inputs."""

import argparse
from collections import Counter
import csv
from dataclasses import fields
import json
from pathlib import Path
import sys

import numpy as np
import yaml

from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.inertial import imu_sample
from mct443s_navigation.core.kinematics import Geometry, wheel_positions
from mct443s_navigation.fixtures.estimation_cases import Recording
from motion_noise import align_truth, compare, identify, summarize, wheel_residuals
from run import replay, write


NS = 1_000_000_000
BASE_LINK_OFFSET_M = .057226
TOPICS = ("/joint_states", "/imu/data", "/odom", "/perception/diagnostics")


def json_messages(stream):
    decoder = json.JSONDecoder()
    pending = ""
    for line in stream:
        pending = (pending + line).lstrip()
        while pending:
            try:
                message, end = decoder.raw_decode(pending)
            except json.JSONDecodeError:
                break
            yield message
            pending = pending[end:].lstrip()
    if pending:
        raise ValueError("incomplete Gazebo JSON message")


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def truth_rows(stream, entity):
    """Extract the named planar pose and Pose_V acquisition time."""
    last = -1
    for message in json_messages(stream):
        selected = [pose for pose in message.get("pose", ()) if pose.get("name") == entity]
        if not selected:
            continue
        stamp = message["header"]["stamp"]
        when = int(stamp.get("sec", 0)) * NS + int(stamp.get("nsec", 0))
        if len(selected) != 1 or when < last:
            raise ValueError("ambiguous entity or Gazebo clock rollback in trial")
        if when == last:
            continue
        last = when
        pose = selected[0]
        xyz, q = pose.get("position", {}), pose.get("orientation", {"w": 1.})
        x, y, z, w = (q.get(axis, 0.) for axis in "xyzw")
        if not np.isclose(x*x + y*y + z*z + w*w, 1., atol=1e-5):
            raise ValueError("invalid Gazebo truth orientation")
        yaw = np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        yield when, entity, xyz.get("x", 0.), xyz.get("y", 0.), yaw


def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path)), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types() if item.name in TOPICS}
    if set(types) != set(TOPICS):
        raise ValueError(f"recording is missing topics: {sorted(set(TOPICS) - types.keys())}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    while reader.has_next():
        topic, payload, arrival = reader.read_next()
        yield topic, arrival, deserialize_message(payload, types[topic])


def rate_report(stamps):
    intervals = np.diff(stamps) / NS
    return dict(samples=len(stamps), non_increasing=int(np.count_nonzero(intervals <= 0)),
                acquisition_hz=float(len(intervals) / intervals.sum()) if intervals.sum() > 0 else None,
                median_interval_ms=float(np.median(intervals) * 1000) if len(intervals) else None)


def imu_bracket_coverage(odom, imu):
    odom, imu = np.asarray(odom), np.unique(imu)
    if not len(odom) or not len(imu):
        return 0.
    right = np.searchsorted(imu, odom)
    exact = imu[np.minimum(right, len(imu) - 1)] == odom
    interior = (right > 0) & (right < len(imu))
    hi = right[interior]
    exact[interior] |= imu[hi] - imu[hi - 1] <= .025 * NS
    return 100 * float(exact.mean())


def readiness(path, encoder_counts, estimator_ticks, disturbance_available):
    stamps = {topic: [] for topic in TOPICS}
    states, fused, fresh = Counter(), 0, 0
    for topic, _, msg in read_bag(path):
        stamps[topic].append(stamp_ns(msg.header.stamp))
        if topic == "/perception/diagnostics":
            for status in msg.status:
                values = {v.key: json.loads(v.value) for v in status.values}
                if values.get("method") == "M2":
                    states[status.message] += 1
                    fused += values.get("gyro_weight") == 1.
                    fresh += bool(values.get("encoder_available") and values.get("imu_available"))
    streams = {topic: rate_report(times) for topic, times in stamps.items()}
    wheel, odom = (streams[topic]["acquisition_hz"] for topic in ("/joint_states", "/odom"))
    matched = len(set(stamps["/odom"]) & set(stamps["/joint_states"]))
    imu_brackets = imu_bracket_coverage(stamps["/odom"], stamps["/imu/data"])
    reasons = []
    if not all(rate and 45 <= rate <= 55 for rate in (wheel, odom)):
        reasons.append("wheel or accepted odometry rate outside the 45–55 Hz readiness band")
    if any(streams[topic]["non_increasing"] for topic in TOPICS[:3]):
        reasons.append("non-increasing sensor or odometry acquisition stamps")
    if not states["VALID"] or not fused or not fresh or imu_brackets < 95.:
        reasons.append("insufficient IMU brackets or valid M2 gyro fusion")
    if encoder_counts != estimator_ticks:
        reasons.append("encoder counts and estimator ticks differ")
    if not disturbance_available:
        reasons.append("controlled Gazebo motion disturbance is unavailable")
    return dict(streams=streams, matched_odometry=matched, odometry_imu_bracket_pct=imu_brackets, states=dict(states),
                m2_gyro_fused_diagnostics=fused, m2_fresh_input_diagnostics=fresh,
                encoder_counts=encoder_counts, estimator_ticks=estimator_ticks, ready=not reasons, blockers=reasons)


def trial(directory):
    meta = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
    config = yaml.safe_load((directory / "gazebo_perception.yaml").read_text(encoding="utf-8"))
    parameters = config["/**/state_estimation"]["ros__parameters"]
    geometry = Geometry(**{f.name: parameters[f.name] for f in fields(Geometry) if f.name in parameters})
    settings = Settings(**{f.name: parameters[f.name] for f in fields(Settings) if f.name in parameters})
    alignment = dict(wait=parameters["alignment_wait_s"], wheel_stale=parameters["wheel_stale_s"],
                     imu_stale=parameters["imu_stale_s"])
    if geometry.ticks != meta["encoder_counts"] or geometry.offset != 0.:
        raise ValueError("Gazebo replay requires matching encoder counts and axle-centred odometry")
    shifts = {"base_footprint": 0., "base_link": -BASE_LINK_OFFSET_M}
    imu_events, wheels, joints, events = [], [], [], []
    origin = None
    for topic, arrival, msg in read_bag(directory / "bag"):
        if topic == "/odom":
            if (msg.header.frame_id, msg.child_frame_id) != ("odom", "base_footprint"):
                raise ValueError("unexpected odometry frames in recording")
        if topic not in TOPICS[:2]:
            continue
        when = stamp_ns(msg.header.stamp)
        origin = min(when, arrival) if origin is None else origin
        acquisition, received = ((value - origin) / NS + 1. for value in (when, arrival))
        if topic == "/joint_states":
            position = wheel_positions(msg.name, msg.position, parameters["left_joint"], parameters["right_joint"])
            if msg.velocity and (len(msg.velocity) != len(msg.name) or not np.isfinite(msg.velocity).all()):
                raise ValueError("invalid optional velocity in recorded wheel input")
            wheels.append(when)
            joints.append(position)
            events.append((received, "wheel", acquisition, position, 0.))
        else:
            # IMU_Link and base_footprint have aligned axes in the supplied Gazebo URDF.
            if msg.header.frame_id != "IMU_Link" or msg.linear_acceleration_covariance[0] == -1.:
                raise ValueError("missing aligned Gazebo IMU input")
            sample = imu_sample(acquisition, [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z],
                                [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z],
                                msg.angular_velocity_covariance, np.eye(3))
            imu_events.append(when)
            events.append((received, "imu", acquisition, (sample.yaw_rate, sample.acceleration), sample.variance))
    if len(wheels) < 2 or len(imu_events) < 2 or np.any(np.diff(imu_events) <= 0):
        raise ValueError("missing or non-monotonic sensor data in Gazebo trial")
    with (directory / "truth.csv").open(encoding="utf-8") as source:
        truth = list(csv.DictReader(source))
    stamps = np.array([int(row["stamp_ns"]) - origin for row in truth]) / NS
    poses = np.array([[float(row[key]) for key in ("x_m", "y_m", "yaw_rad")] for row in truth])
    time = (np.asarray(wheels) - origin) / NS
    targets = align_truth(stamps, poses, time, shift_m=shifts[meta["truth_point"]])
    data = Recording(tuple(events), time + 1., targets, np.zeros(len(time)),
                     meta["trajectory"], float(time[-1] - time[0]), meta["seed"])
    return meta, geometry, settings, alignment, data, targets, joints


def capture_check(directory):
    meta, geometry, settings, alignment, data, targets, _ = trial(directory)
    estimator, align, rows, _, _ = replay(data, settings, geometry, initial_yaw=0., **alignment)
    return dict(readiness=readiness(directory / "bag", meta["encoder_counts"], geometry.ticks,
                                    meta.get("disturbance_model") == "gz::sim::systems::WheelSlip"),
                sensor_events=len(data.events), truth_matched_wheels=int(np.isfinite(targets).all(axis=1).sum()),
                replay_states=dict(Counter(row[0].status for row in rows.values())),
                replay_discontinuities=estimator.discontinuities, replay_reason=estimator.reason,
                replay_rejected_wheels=align.rejected_wheels, replay_rejected_imu=align.rejected_imu)


def live_identification(directories, output):
    trials, signature = {}, None
    for path in directories:
        meta, geometry, _, _, data, targets, joints = trial(path)
        current = geometry, meta["sensor_noise"], meta["trajectory"]
        signature = current if signature is None else signature
        key = meta["distance_m"], meta["condition"], data.seed
        if current != signature or key in trials or meta["condition"] not in ("reference", "disturbed"):
            raise ValueError("identification requires matched configurations and unique trials")
        residual, exposure, _ = wheel_residuals(targets, joints, geometry)
        trials[key] = np.stack((residual, exposure), axis=-1)
    groups = {}
    for distance in sorted({key[0] for key in trials}):
        ref = {seed: v for (d, condition, seed), v in trials.items() if d == distance and condition == "reference"}
        disturbed = {seed: v for (d, c, seed), v in trials.items() if d == distance and c == "disturbed"}
        if ref.keys() != disturbed.keys() or len(ref) < 2:
            raise ValueError("each distance needs at least two matched reference and disturbance seed pairs")
        groups[distance] = np.array(list(ref.values())), np.array([disturbed[seed] for seed in ref])
    rows, fit = identify(groups, "gazebo")
    output.mkdir(parents=True, exist_ok=True)
    write(output / "identification.csv", rows)
    fit["identification_seeds"] = sorted({key[2] for key in trials})
    (output / "fit.json").write_text(json.dumps(fit, indent=2) + "\n", encoding="utf-8")


def live_replay(directories, output, fit_path):
    fit = json.loads(fit_path.read_text(encoding="utf-8")) if fit_path else None
    coefficient = float(fit["coefficient_m"]) if fit else 1e-5
    if not np.isfinite(coefficient) or coefficient < 0:
        raise ValueError("invalid comparison coefficient")
    recordings, seeds, signature = [], set(), None
    for path in directories:
        meta, geometry, settings, alignment, data, truth, _ = trial(path)
        current = geometry, settings, alignment, meta["sensor_noise"], meta["trajectory"]
        signature = current if signature is None else signature
        if (current != signature or meta["condition"] != "disturbed" or data.seed in seeds
                or fit and data.seed in fit["identification_seeds"]):
            raise ValueError("held-out trials must be matched, disturbed, and use distinct held-out seeds")
        seeds.add(data.seed)
        recordings.append((data, truth))
    results, _ = compare(recordings, geometry, coefficient, settings, **alignment)
    label = "gazebo_fitted" if fit else "gazebo_provisional_sensitivity"
    output.mkdir(parents=True, exist_ok=True)
    write(output / "replays.csv", [dict(comparison=label, **row) for row in results])
    write(output / "comparison.csv", [dict(comparison=label, **row) for row in summarize(results)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    truth = commands.add_parser("truth", help="Extract a named pose from gz topic JSON on stdin.")
    truth.add_argument("entity")
    truth.add_argument("output", type=Path)
    ready = commands.add_parser("readiness", help="Check an observed rosbag before collecting motion trials.")
    ready.add_argument("bag", type=Path)
    ready.add_argument("--encoder-counts", type=int, required=True)
    ready.add_argument("--estimator-ticks", type=int, required=True)
    ready.add_argument("--disturbance-available", action="store_true")
    capture = commands.add_parser("capture-check", help="Check truth pairing and replay a stationary readiness capture.")
    capture.add_argument("trial", type=Path)
    identify_cmd = commands.add_parser("identify", help="Fit on matched reference/disturbed recordings.")
    replay_cmd = commands.add_parser("replay", help="Compare M1/M2/M6 on held-out recordings.")
    for command in (identify_cmd, replay_cmd):
        command.add_argument("output", type=Path)
        command.add_argument("trials", nargs="+", type=Path)
    replay_cmd.add_argument("--fit", type=Path)
    args = parser.parse_args()
    if args.command == "truth":
        with args.output.open("w", newline="", encoding="utf-8") as destination:
            writer = csv.writer(destination)
            writer.writerow(("stamp_ns", "entity", "x_m", "y_m", "yaw_rad"))
            for row in truth_rows(sys.stdin, args.entity):
                writer.writerow(row)
                destination.flush()
    elif args.command == "readiness":
        report = readiness(args.bag, args.encoder_counts, args.estimator_ticks, args.disturbance_available)
        print(json.dumps(report, indent=2))
        return 0 if report["ready"] else 2
    elif args.command == "capture-check":
        print(json.dumps(capture_check(args.trial), indent=2))
    elif args.command == "identify":
        live_identification(args.trials, args.output)
    else:
        live_replay(args.trials, args.output, args.fit)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
