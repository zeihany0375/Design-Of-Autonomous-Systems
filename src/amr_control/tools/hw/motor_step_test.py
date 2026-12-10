#!/usr/bin/env python3
"""Motor step test on the real robot (hardware kit step 1). Logs what fit_motor.py needs.

Sends constant duty-cycle steps on /motor/cmd_duty and records the wheel speeds (/joint_states)
and the battery voltage (/battery/state) to a CSV file. Run it once with the wheels on blocks
and once on the floor (floor: keep the steps short, the robot drives straight!).

Usage:
    ros2 run amr_control motor_step_test.py --mode blocks --out blocks.csv
    ros2 run amr_control motor_step_test.py --mode floor --out floor.csv --max-duty 0.6
    ros2 run amr_control motor_step_test.py --mode reversal --out reversal.csv   (slow +-, backlash)
CSV columns: time_s, duty_R, duty_L, V_bat_V, w_R_radps, w_L_radps.
The path_tracking_controller must NOT run at the same time (both publish /motor/cmd_duty).
"""

from __future__ import annotations

import argparse
import csv
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Float64MultiArray

STEP_DUTIES = {"blocks": [0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0, -0.3, -0.6, -1.0],
               "floor": [0.2, 0.35, 0.5, 0.6]}
STEP_TIME = {"blocks": 3.0, "floor": 2.5}  # seconds per step [s]; floor: about 6 m in total
REST_TIME = 1.5  # zero duty between steps [s]


class StepTest(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("motor_step_test")
        self.args = args
        self.schedule = self.build_schedule()
        self.rows: list[list[float]] = []
        self.duty = (0.0, 0.0)
        self.V_bat = math.nan
        self.t0 = None
        self.pub = self.create_publisher(Float64MultiArray, "/motor/cmd_duty", 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/battery/state", lambda m: setattr(self, "V_bat", m.voltage), 10)
        self.create_timer(0.01, self.on_timer)
        total = self.schedule[-1][0]
        self.get_logger().info(f"Step test '{args.mode}': {len(self.schedule)} segments, {total:.0f} s. Ctrl-C stops.")

    def build_schedule(self) -> list[tuple[float, float, float]]:
        """(end time [s], duty_R, duty_L) segments."""
        t, out = 0.0, []
        if self.args.mode == "reversal":  # slow square wave around zero: backlash and dead time
            for _ in range(6):
                for d in (0.25, -0.25):
                    t += 2.0
                    out.append((t, d, d))
            return out + [(t + REST_TIME, 0.0, 0.0)]
        for d in STEP_DUTIES[self.args.mode]:
            d = max(-self.args.max_duty, min(self.args.max_duty, d))
            t += REST_TIME
            out.append((t, 0.0, 0.0))
            t += STEP_TIME[self.args.mode]
            out.append((t, d, d))
        return out + [(t + REST_TIME, 0.0, 0.0)]

    def now(self) -> float:
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def on_timer(self) -> None:
        t = self.now()
        segment = next((s for s in self.schedule if t < s[0]), None)
        if segment is None:
            self.pub.publish(Float64MultiArray(data=[0.0, 0.0]))
            raise SystemExit
        self.duty = segment[1:]
        self.pub.publish(Float64MultiArray(data=list(self.duty)))

    def on_joints(self, msg: JointState) -> None:
        names = list(msg.name)
        try:
            w_R = msg.velocity[names.index(self.args.right_joint)] * self.args.right_sign
            w_L = msg.velocity[names.index(self.args.left_joint)] * self.args.left_sign
        except (ValueError, IndexError):
            return
        self.rows.append([self.now(), *self.duty, self.V_bat, w_R, w_L])


def main() -> None:
    parser = argparse.ArgumentParser(description="Constant-duty motor steps, logged for fit_motor.py.")
    parser.add_argument("--mode", choices=["blocks", "floor", "reversal"], required=True)
    parser.add_argument("--out", required=True, help="CSV file to write")
    parser.add_argument("--max-duty", type=float, default=1.0, help="largest |duty| used [0..1]")
    parser.add_argument("--right-joint", default="Right_Wheel_Joint")
    parser.add_argument("--left-joint", default="Left_Wheel_Joint")
    parser.add_argument("--right-sign", type=float, default=1.0, help="+1 if positive velocity = forward")
    parser.add_argument("--left-sign", type=float, default=1.0)
    args = parser.parse_args()
    rclpy.init()
    node = StepTest(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Float64MultiArray(data=[0.0, 0.0]))
        with open(args.out, "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["time_s", "duty_R", "duty_L", "V_bat_V", "w_R_radps", "w_L_radps"])
            writer.writerows(node.rows)
        print(f"{len(node.rows)} samples written to {args.out}. Next: fit_motor.py --blocks ... --floor ...")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
