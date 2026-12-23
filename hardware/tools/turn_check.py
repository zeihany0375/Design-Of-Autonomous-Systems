#!/usr/bin/env python3
"""Compare the gyro with the wheels while the robot is turned by hand. Motor battery off.

Needs the ESP32 bridge running (robot.launch.py or imu_bench.launch.py). Sends nothing to the robot.
Keep the robot still for 3 s, then turn it exactly 90 degrees left on the floor. Ctrl+C prints the result.
"""

import math

from amr_hardware.geometry import default_file, load_geometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, JointState

STILL_S = 3.


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


class TurnCheck(Node):
    def __init__(self):
        super().__init__("turn_check")
        geometry = load_geometry(default_file(), ["imu"], drive=True)
        self.up = Rotation.from_euler("xyz", geometry["imu"]["rpy_deg"], degrees=True).as_matrix()[2]
        self.radius, self.track = (geometry["robot"][k] for k in ("wheel_radius_m", "track_width_m"))
        self.still, self.bias, self.last, self.gyro, self.lost = [], None, None, 0., 0
        self.start = self.wheels = None
        self.create_subscription(Imu, "/imu/data", self.read_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.read_wheels, qos_profile_sensor_data)
        self.create_timer(.5, self.show)

    def read_imu(self, msg):
        rate = msg.angular_velocity
        rate, stamp = float(self.up @ [rate.x, rate.y, rate.z]), seconds(msg.header.stamp)
        if self.bias is None:
            self.still.append((stamp, rate))
            if stamp-self.still[0][0] >= STILL_S:
                self.bias = sum(r for _, r in self.still)/len(self.still)
        else:
            dt = stamp-self.last[0]
            self.lost += dt > .05
            self.gyro += (rate+self.last[1]-2*self.bias)/2*dt
        self.last = stamp, rate

    def read_wheels(self, msg):
        angle = dict(zip(msg.name, msg.position))
        turn = (angle["Right_Wheel_Joint"]-angle["Left_Wheel_Joint"])*self.radius/self.track
        if self.bias is None or self.start is None:
            self.start = turn
        self.wheels = turn-self.start

    def show(self):
        if self.last is None or self.wheels is None:
            text = "No data yet. Is the launch running?"
        elif self.bias is None:
            text = "Keep the robot still..."
        else:
            text = f"Turned left: gyro {math.degrees(self.gyro):+7.1f} deg   wheels {math.degrees(self.wheels):+7.1f} deg"
        print(f"\r{text:75}", end="", flush=True)


def main():
    rclpy.init()
    node = TurnCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if node.bias is not None and node.wheels is not None:
        print(f"\nRESULT gyro {math.degrees(node.gyro):+.1f} deg, wheels {math.degrees(node.wheels):+.1f} deg, "
              f"data gaps {node.lost}, gyro at rest {math.degrees(node.bias):+.3f} deg/s")


if __name__ == "__main__":
    main()
