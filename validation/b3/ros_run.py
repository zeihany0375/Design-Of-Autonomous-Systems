"""Isolated Cyclone DDS smoke and repeated obstacle measurement bench."""

import argparse
from collections import defaultdict
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray

from mct443s_navigation.fixtures.mock import FixturePublisher, scan_message
from mct443s_navigation.fixtures.model import Rig
from mct443s_navigation.fixtures.obstacle_cases import BASIC, sample
from mct443s_navigation.obstacle_detection import ObstacleDetection
from mct443s_navigation.core.obstacle import Config, Confirmation, Scan, inspect

SCAN = "/b1_mock/scan"
OUT = "/b3_dev/obstacle_info"
DEBUG = "/b3_dev/debug_markers"
SCENES = ("clear", "ahead", "beside", "invalid", "multiple", "spike")


def synthetic(name):
    a, r, _, _, _ = sample(BASIC.get(name, ()))
    if name == "invalid":
        r[len(a)//2-4:len(a)//2+4] = np.nan
    if name == "spike":
        r[len(a)//2] = .6
    return a, r


def stamp(header):
    return header.stamp.sec*10**9 + header.stamp.nanosec


class Feed(Node):
    def __init__(self, options, rows):
        super().__init__("b3_scan_fixture")
        self.options, self.rows = options, rows
        rig = Rig()
        self.messages = {name: scan_message(*synthetic(name), rig) for name in SCENES}
        self.publisher = self.create_publisher(LaserScan, SCAN, qos_profile_sensor_data)
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform(FixturePublisher.transform(
            self, "lidar", rig.lidar_xyz, [0., 0., 0., 1.]))
        self.start = None
        self.done = False
        self.create_timer(.1, self.send)

    def send(self):
        mono = time.monotonic_ns()
        if self.start is None:
            if not self.publisher.get_subscription_count():
                return
            self.start = mono
        elapsed = (mono-self.start)/1e9
        warmup = 2.
        stop = warmup+self.options.duration
        if elapsed < warmup:
            phase, name = "warmup", "clear"
        elif elapsed < stop:
            phase = "measured"
            name = SCENES[min(int((elapsed-warmup)/self.options.duration*len(SCENES)), len(SCENES)-1)]
        elif elapsed < stop+.65:
            return
        elif elapsed < stop+1.45:
            phase, name = "recovery", "clear"
        else:
            self.done = True
            return
        msg = self.messages[name]
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "b1_mock/lidar"
        self.publisher.publish(msg)
        self.rows.append([stamp(msg.header), mono, phase, name])


def worker(options):
    rows = []
    stopping = False

    def stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    args = detector_args(options.debug) if options.role == "detector" else []
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    if options.role == "detector":
        node = ObstacleDetection(trace=lambda ns, ms: rows.append([ns, ms]))
    elif options.role == "feed":
        node = Feed(options, rows)
    else:
        node = Node("b3_bench_"+options.role)
    if options.role == "geometry":
        def receive(msg):
            now, mono = node.get_clock().now().nanoseconds, time.monotonic_ns()
            rows.append([now, mono, json.loads(msg.data)])
        node.create_subscription(String, OUT, receive, 5)
    elif options.role == "debug":
        node.create_subscription(MarkerArray, DEBUG,
                                 lambda msg: rows.append(stamp(msg.markers[0].header)), 1)
    deadline = time.monotonic()+options.duration+25
    try:
        while not stopping and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if options.role == "feed" and node.done:
                break
        if options.role == "feed" and not node.done:
            raise RuntimeError("scan feed did not complete")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        options.output.write_text(json.dumps(rows))


def summary(values):
    if not values:
        return dict(mean=None, median=None, p95=None, max=None)
    return dict(mean=float(np.mean(values)), median=float(np.median(values)),
                p95=float(np.percentile(values,95)), max=float(np.max(values)))


def detector_args(debug):
    return ["--ros-args", "-p", f"scan_topic:={SCAN}", "-p", "base_frame:=b1_mock/base_link",
            "-p", "publish_development:=true", "-p", "include_timing:=true",
            "-p", "no_return:='inf'", "-p", f"publish_debug:={str(debug).lower()}"]


def run(output, duration, repeat, debug):
    output.mkdir(parents=True, exist_ok=True)
    processes = []
    logs = []

    def launch(role, command=None):
        if command is None:
            command = [sys.executable, "-B", __file__, str(output/(role+".json")),
                       "--role", role, "--duration", str(duration)]
        log = (output/(role+".log")).open("w")
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=log)
        processes.append((role, process))
        return process

    try:
        launch("geometry")
        if debug:
            launch("debug")
        launch("detector", [sys.executable, "-B", __file__, str(output/"detector.json"),
                            "--role", "detector", "--duration", str(duration),
                            *(["--debug"] if debug else [])])
        producer = launch("feed")
        if producer.wait(timeout=duration+26):
            raise RuntimeError(f"feed failed: {output}")
        time.sleep(.15)
    finally:
        for role, process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.close()

    return analyze_run(output, duration, repeat, debug)


def analyze_run(output, duration, repeat, debug):
    callback_times = dict(json.loads((output/"detector.json").read_text()))
    sent = json.loads((output/"feed.json").read_text())
    received = json.loads((output/"geometry.json").read_text())
    source = {r[0]: r for r in sent}
    geometry = {}
    watchdog = []
    for now, mono, msg in received:
        header = msg["header"]
        ns = header["stamp"]["sec"]*10**9+header["stamp"]["nanosec"]
        assert ns in source and header["frame_id"] == "b1_mock/base_link"
        assert msg["distance_valid"] == (msg["nearest_clearance_m"] is not None)
        if msg["reason"] == "stale scan":
            assert msg["corridor_state"] == 0 and not msg["distance_valid"]
            watchdog.append((ns, mono, now))
        else:
            assert ns not in geometry
            geometry[ns] = (now, mono, msg)
    measured = [row for row in sent if row[2] == "measured"]
    matched = [(row, geometry[row[0]]) for row in measured if row[0] in geometry]
    assert len(measured) and len(matched) >= .95*len(measured)
    cfg = Config(no_return="inf")
    history = Confirmation(cfg)
    targets = {}
    for name in SCENES:
        a, r = synthetic(name)
        # Match the float32 transport precision for ray-angle and range inputs.
        a, r = a.astype(np.float32), r.astype(np.float32)
        targets[name] = inspect(Scan(r, float(a[0]), float(a[-1]), float(np.float32(2*np.pi/450)),
                                     .02, 12., .1, .1/450),
                                np.eye(3), Rig().lidar_xyz, cfg)
    same = True
    for ns, _, _, name in sent:
        if ns not in geometry:
            continue
        msg = geometry[ns][2]
        if msg["reason"] == "invalid scan timestamp":
            history.reset()
            continue
        goal = history.update(targets[name], ns/1e9, ns/1e9)
        if goal is None:
            same = False
            continue
        same &= msg["corridor_state"] == goal.state and msg["distance_valid"] == goal.distance_valid
        if goal.distance_valid and msg["distance_valid"]:
            same &= abs(msg["nearest_clearance_m"]-goal.clearance) < 2e-5
    first_resume = next(row for row in sent if row[2] == "recovery")
    pause = [x for x in watchdog if measured[-1][1] < x[1] < first_resume[1]]
    pause_pass = bool(pause) and pause[0][0] == measured[-1][0] and pause[0][2]-pause[0][0] >= 3e8
    recovery_clear = sum(geometry[row[0]][2]["corridor_state"] == 1
                         for row in sent if row[2]=="recovery" and row[0] in geometry)
    observed_debug = json.loads((output/"debug.json").read_text()) if debug else []
    measured_stamps = {row[0] for row in measured}
    counts = defaultdict(int)
    metrics = defaultdict(list)
    windows = defaultdict(list)
    for row, (now, mono, msg) in matched:
        latency = (now-row[0])/1e6
        proxy = (mono-row[1])/1e6
        counts[msg["corridor_state"]] += 1
        counts["distance_valid"] += msg["distance_valid"]
        counts["timestamp_rejected"] += msg["reason"] == "invalid scan timestamp"
        metrics["ros_latency_ms"].append(latency)
        metrics["monotonic_proxy_ms"].append(proxy)
        windows[int((row[1]-measured[0][1])/1e9)].append(latency)
        if abs(latency-proxy) > 2:
            counts["clock_disagreement"] += 1
        if row[0] in callback_times:
            metrics["callback_complete_ms"].append(callback_times[row[0]])
        for key in ("core_ms", "callback_before_output_ms", "source_age_ms"):
            if msg.get(key) is not None:
                metrics[key].append(msg[key])
    def rate(times):
        return (len(times)-1)/((times[-1]-times[0])/1e9) if len(times)>1 else 0.
    # Published but not received includes transport and processing. It bounds
    # the observable in-flight count without claiming access to the DDS queue.
    events = [(row[1], 1) for row in measured]
    events.extend((mono, -1) for _, (_,mono,_) in matched)
    depth, peak = 0, 0
    for _, delta in sorted(events):
        depth += delta
        peak = max(peak, depth)
    report = dict(repeat=repeat, debug=debug, measured_s=duration,
                  input=len(measured), processed=len(metrics["core_ms"]), output=len(matched),
                  input_hz=rate([r[1] for r in measured]), output_hz=rate([g[1] for _,g in matched]),
                  clear=counts[1], blocked=counts[2], unknown=counts[0],
                  distance_valid=counts["distance_valid"], distance_invalid=len(matched)-counts["distance_valid"],
                  source_rejects=counts["timestamp_rejected"], missing_output=len(measured)-len(matched),
                  peak_in_flight_upper=peak,
                  debug_output=sum(ns in measured_stamps for ns in set(observed_debug)),
                  clock_disagreement=counts["clock_disagreement"], pause_pass=pause_pass,
                  pause_ros_gap_ms=(first_resume[0]-measured[-1][0])/1e6,
                  recovery_clear=recovery_clear, offline_equivalence=bool(same))
    for key, values in metrics.items():
        report.update({key+"_"+stat: value for stat,value in summary(values).items()})
    report["windows"] = [dict(second=s, count=len(v), **summary(v)) for s,v in sorted(windows.items())]
    print(report | {"windows": len(report["windows"])}, flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--role", choices=("feed", "geometry", "debug", "detector"))
    parser.add_argument("--duration", type=float, default=31.)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--analyze-only", action="store_true")
    options = parser.parse_args()
    if options.role:
        worker(options)
        return
    expected = dict(RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", ROS_DOMAIN_ID="91",
                    ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET")
    if not options.analyze_only and any(os.environ.get(k) != v for k,v in expected.items()):
        raise SystemExit(f"Set isolated ROS environment to {expected}")
    results = []
    windows = []
    for i in range(1, (1 if options.smoke else options.repeat)+1):
        for debug in (False, True):
            method = analyze_run if options.analyze_only else run
            row = method(options.output/f"{i}_{debug}", 6. if options.smoke else options.duration, i, debug)
            windows.extend(dict(repeat=i, debug=debug, **w) for w in row.pop("windows"))
            results.append(row)
    for name, rows in (("ros_runs.csv", results), ("ros_windows.csv", windows)):
        with (options.output/name).open("w", newline="") as file:
            fields = list(dict.fromkeys(k for row in rows for k in row))
            writer = csv.DictWriter(file, fieldnames=fields, lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    if options.smoke:
        assert all(row["offline_equivalence"] and row["recovery_clear"] for row in results)
        assert results[1]["debug_output"] > 0
        print("PASS: cross-process scan, source TF, geometry, recovery and markers")


if __name__ == "__main__":
    main()
