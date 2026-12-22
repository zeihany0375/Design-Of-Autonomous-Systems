#!/usr/bin/env python3
"""Latency measurements (hardware kit step 3).

--camera:    for --seconds, compares each /lane/pose stamp (capture time) with its arrival time.
             Result: perception latency = arrival - stamp [ms] (mean, 95th percentile, max) and the
             frame rate. This misses the time before the image is stamped: check that once with the
             LED test in hardware_kit.md.
--actuation: robot on blocks. Sends a duty step from rest on /motor/cmd_duty and measures the time to
             the first wheel speed above --threshold rad/s, --repeats times.
             Result: actuation delay [ms] -> controller.yaml actuation_delay (in seconds).

Usage:  ros2 run amr_control measure_latency.py --camera --seconds 20
        ros2 run amr_control measure_latency.py --actuation --duty 0.4 --repeats 10
The controller must not run during --actuation (both publish /motor/cmd_duty).
"""

from __future__ import annotations

import argparse

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class LatencyProbe(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("measure_latency")
        self.args = args
        self.samples: list[float] = []
        self.arrivals: list[float] = []
        self.t_start = self.now()
        if args.camera:
            self.create_subscription(PoseStamped, "/lane/pose", self.on_lane, qos_profile_sensor_data)
        else:
            self.pub = self.create_publisher(Float64MultiArray, "/motor/cmd_duty", 10)
            self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
            self.phase, self.t_step, self.repeat = "rest", self.now(), 0
        self.create_timer(0.002, self.on_timer)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lane(self, msg: PoseStamped) -> None:
        arrival = self.now()
        self.samples.append(arrival - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))
        self.arrivals.append(arrival)

    def on_joints(self, msg: JointState) -> None:
        if self.phase == "step" and msg.velocity and max(abs(v) for v in msg.velocity) > self.args.threshold:
            self.samples.append(self.now() - self.t_step)
            self.phase, self.t_step = "rest", self.now()

    def on_timer(self) -> None:
        t = self.now()
        if self.args.camera:
            if t - self.t_start > self.args.seconds:
                raise SystemExit
            return
        if self.phase == "rest":
            self.pub.publish(Float64MultiArray(data=[0.0, 0.0]))
            if t - self.t_step > 1.5:  # wheels at rest again
                if self.repeat >= self.args.repeats:
                    raise SystemExit
                self.phase, self.t_step, self.repeat = "step", t, self.repeat + 1
        if self.phase == "step":
            self.pub.publish(Float64MultiArray(data=[self.args.duty, self.args.duty]))
            if t - self.t_step > 1.0:  # no motion within 1 s
                self.get_logger().warn("No wheel motion within 1 s: duty too small or encoders not published.")
                self.phase, self.t_step = "rest", t

    def report(self) -> None:
        if not self.samples:
            print("No samples: check that the topics are published.")
            return
        ms = 1000 * np.array(self.samples)
        name = "perception latency" if self.args.camera else "actuation delay"
        print(f"\n{name} ({len(ms)} samples)\n{'statistic':<22}{'value':>10}  unit")
        for label, value in (("mean", ms.mean()), ("95th percentile", np.percentile(ms, 95)), ("max", ms.max())):
            print(f"{label:<22}{value:>10.1f}  ms")
        if self.args.camera and len(self.arrivals) > 1:
            print(f"{'frame rate':<22}{1 / np.median(np.diff(self.arrivals)):>10.1f}  Hz")
            print("Use mean + time before stamping (LED test) as the camera delay in the simulations.")
        else:
            print(f"-> controller.yaml  actuation_delay: {ms.mean() / 1000:.3f}   # measured [s]")


def main() -> None:
    parser = argparse.ArgumentParser(description="Measure camera and actuation latency.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--camera", action="store_true")
    mode.add_argument("--actuation", action="store_true")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--duty", type=float, default=0.4)
    parser.add_argument("--repeats", type=int, default=10)
    parser.add_argument("--threshold", type=float, default=0.5, help="wheel speed counted as motion [rad/s]")
    args = parser.parse_args()
    rclpy.init()
    node = LatencyProbe(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if args.actuation and rclpy.ok():
            node.pub.publish(Float64MultiArray(data=[0.0, 0.0]))
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
