"""Motor emulator, SIMULATION ONLY: turns the controller's motor voltages into realistic motion.

Gazebo's DiffDrive system only understands velocity commands. This node integrates the robot
dynamics with the DC motors (amrSim ``robot()``, RK4 with 2 ms steps) under the commanded voltages
and sends the resulting body speed v [m/s] and yaw rate Omega [rad/s] to DiffDrive on /cmd_vel.
So the robot in Gazebo accelerates, saturates and lags like the modelled motors.

Subscribes: /motor/cmd_voltage (std_msgs/Float64MultiArray) [V_R, V_L] [V]
Publishes:  /cmd_vel (geometry_msgs/Twist) linear.x = v [m/s], angular.z = Omega [rad/s]
            /sim/motor_currents (std_msgs/Float64MultiArray) [I_R, I_L] [A] (for the metrics)
Parameter:  config_dir (folder with robot_params.yaml), step [s] = 0.002, rate [Hz] = 100.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from ..feedforward import robot, wheel_speeds
from ..params import default_config_dir, load_params


class MotorEmulator(Node):
    def __init__(self) -> None:
        super().__init__("motor_emulator")
        folder = Path(self.declare_parameter("config_dir", "").value or default_config_dir())
        self.P = load_params(folder / "robot_params.yaml")
        self.h = float(self.declare_parameter("step", 0.002).value)
        rate = float(self.declare_parameter("rate", 100.0).value)
        self.X = np.zeros(7)  # [x, y, psi, v, Omega, phi_R, phi_L]; only v and Omega are used
        self.U = np.zeros(2)
        self.t_last: float | None = None
        self.twist_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.current_pub = self.create_publisher(Float64MultiArray, "/sim/motor_currents", 10)
        self.create_subscription(Float64MultiArray, "/motor/cmd_voltage", self.on_voltage, 10)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info("Motor emulator running: voltage -> motor dynamics -> /cmd_vel.")

    def on_voltage(self, msg: Float64MultiArray) -> None:
        if len(msg.data) == 2:
            self.U = np.clip(np.array(msg.data, dtype=float), -self.P.V_bat, self.P.V_bat)

    def on_timer(self) -> None:
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t_last is None or t <= self.t_last:
            self.t_last = t
            return
        elapsed = min(t - self.t_last, 0.1)  # never integrate a huge gap after a pause
        self.t_last = t
        steps = max(1, round(elapsed / self.h))
        h = elapsed / steps
        for _ in range(steps):  # RK4 with the voltage held over the interval
            k1 = robot(self.X, self.U, self.P)
            k2 = robot(self.X + h / 2 * k1, self.U, self.P)
            k3 = robot(self.X + h / 2 * k2, self.U, self.P)
            k4 = robot(self.X + h * k3, self.U, self.P)
            self.X = self.X + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        twist = Twist()
        twist.linear.x, twist.angular.z = float(self.X[3]), float(self.X[4])
        self.twist_pub.publish(twist)
        w = wheel_speeds(self.P, self.X[3], self.X[4])
        currents = (self.U - self.P.k_e * w) / self.P.R_a
        self.current_pub.publish(Float64MultiArray(data=[float(i) for i in currents]))


def main() -> None:
    rclpy.init()
    node = MotorEmulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.twist_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
