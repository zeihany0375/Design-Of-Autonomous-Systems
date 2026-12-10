#!/usr/bin/env python3
"""Encoder and track-width calibration (hardware kit step 2).

--straight: push the robot by hand exactly --distance metres (default 5 m) along a tape line.
            Result: encoder wheel radius r_enc = distance / mean wheel angle [m].
--turn:     turn the robot in place --turns times (default 10) by hand or with low duty.
            Result: effective track width b = r_enc (angle_R - angle_L) / yaw from the IMU [m].
Wheel angles are integrated from /joint_states velocities; yaw from /imu/data angular_velocity.z.
Press Ctrl-C when the motion is finished.

Usage:  ros2 run amr_control calib_encoders.py --straight --distance 5.0
        ros2 run amr_control calib_encoders.py --turn --turns 10 --r-enc 0.0331
"""

from __future__ import annotations

import argparse
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState


class Calibration(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("calib_encoders")
        self.args = args
        self.angle = [0.0, 0.0]  # integrated wheel angles R, L [rad]
        self.yaw = 0.0  # integrated IMU yaw [rad]
        self.t_joint = self.t_imu = None
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.get_logger().info("Recording. Move the robot now; press Ctrl-C when done.")

    @staticmethod
    def stamp(msg) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_joints(self, msg: JointState) -> None:
        names = list(msg.name)
        try:
            w = (msg.velocity[names.index(self.args.right_joint)] * self.args.right_sign,
                 msg.velocity[names.index(self.args.left_joint)] * self.args.left_sign)
        except (ValueError, IndexError):
            return
        t = self.stamp(msg)
        if self.t_joint is not None:
            for i in (0, 1):
                self.angle[i] += w[i] * (t - self.t_joint)
        self.t_joint = t

    def on_imu(self, msg: Imu) -> None:
        t = self.stamp(msg)
        if self.t_imu is not None:
            self.yaw += msg.angular_velocity.z * (t - self.t_imu)
        self.t_imu = t

    def report(self) -> None:
        a_R, a_L = self.angle
        print(f"\n{'quantity':<30}{'value':>12}  unit")
        print(f"{'wheel angle right':<30}{a_R:>12.3f}  rad")
        print(f"{'wheel angle left':<30}{a_L:>12.3f}  rad")
        print(f"{'IMU yaw':<30}{math.degrees(self.yaw):>12.1f}  deg")
        if self.args.straight:
            mean = (a_R + a_L) / 2
            if abs(mean) < 1.0:
                print("Wheels hardly turned: check the joint names and that /joint_states has velocities.")
                return
            r_enc = self.args.distance / mean
            diff = 100 * (a_R - a_L) / mean
            print(f"{'encoder wheel radius r_enc':<30}{r_enc:>12.5f}  m   -> controller.yaml encoder_wheel_radius")
            print(f"{'right/left angle difference':<30}{diff:>11.2f}%   {'PASS' if abs(diff) < 2 else 'CHECK (> 2 %)'}")
        else:
            expected = 2 * math.pi * self.args.turns
            b = self.args.r_enc * (a_R - a_L) / self.yaw if abs(self.yaw) > 1 else math.nan
            ok = abs(abs(self.yaw) - expected) < 0.05 * expected
            print(f"{'expected yaw':<30}{math.degrees(expected):>12.1f}  deg  {'PASS' if ok else 'CHECK IMU scale'}")
            print(f"{'effective track width b':<30}{b:>12.4f}  m   -> robot_params.yaml track_width")


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate encoder radius and track width.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--straight", action="store_true")
    mode.add_argument("--turn", action="store_true")
    parser.add_argument("--distance", type=float, default=5.0, help="pushed distance [m]")
    parser.add_argument("--turns", type=float, default=10.0, help="number of full turns")
    parser.add_argument("--r-enc", type=float, default=0.0325, help="encoder radius from --straight [m]")
    parser.add_argument("--right-joint", default="Right_Wheel_Joint")
    parser.add_argument("--left-joint", default="Left_Wheel_Joint")
    parser.add_argument("--right-sign", type=float, default=1.0)
    parser.add_argument("--left-sign", type=float, default=1.0)
    args = parser.parse_args()
    rclpy.init()
    node = Calibration(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
