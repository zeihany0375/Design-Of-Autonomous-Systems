"""ROS node: follow the path from the task manager.

``mode`` selects the setup:
  speed_loop  pure pursuit. The ESP32 receives wheel speeds only.
  hybrid      LQR. The ESP32 also receives the motor voltage the model expects, so its
              speed loop only has to correct the small remaining error.
"""

from dataclasses import MISSING, asdict, fields

from amr_msgs.msg import PathReference, TrackState, WheelCommand
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .core.lqr import PathLqr
from .core.motion import Limits, MotionController, Track
from .core.params import build_params, load_yaml
from .core.pure_pursuit import PurePursuit
from .core.reference import Path


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


class MotionControllerNode(Node):
    def __init__(self):
        super().__init__("motion_controller")
        self.mode = self.param("mode", "speed_loop")
        rate = self.param("rate_hz", 50.)
        limits = Limits(**{f.name: self.param(f.name, 0. if f.default is MISSING else f.default)
                           for f in fields(Limits)})
        self.max_path_age = self.param("max_path_age_s", 0.30)
        motor_file = self.param("motor_model_file", "")
        if self.mode == "speed_loop":
            steering = PurePursuit(**{k: self.param(k, v) for k, v in asdict(PurePursuit()).items()})
            motor = None
        elif self.mode == "hybrid":
            steering = PathLqr(1/rate, self.param("allowed_e_y", 0.02), self.param("allowed_e_psi_deg", 4.),
                               self.param("allowed_turn_rate", 0.6))
            motor = self.motor_model(motor_file, limits)
        else:
            raise ValueError('mode must be "speed_loop" or "hybrid"')
        self.controller = MotionController(steering, limits, motor)
        self.track = self.path = self.path_stamp = None
        self.settings = f"{self.mode} {asdict(limits)} " + (str(asdict(steering)) if motor is None else str(
            {k: self.get_parameter(k).value for k in ("allowed_e_y", "allowed_e_psi_deg", "allowed_turn_rate")}))
        self.twist = self.create_publisher(Twist, "/cmd_vel", 10)
        self.wheels = self.create_publisher(WheelCommand, "wheel_command", 10)
        self.create_subscription(TrackState, "track_state", self.read_track, 10)
        self.create_subscription(PathReference, "path_reference", self.read_path, 10)
        self.create_timer(1/rate, self.step)
        self.get_logger().info(f"Motion controller ready in {self.mode} mode.")

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def motor_model(self, filename, limits):
        raw = load_yaml(filename)
        # Size comes from the robot configuration, so it is written down only once.
        raw.update(wheel_radius=limits.wheel_radius, track_width=limits.track_width)
        if raw.get("identified_k_e") is None:
            self.get_logger().warning("Motor model uses datasheet values. Measure the motors before raising the speed.")
        return build_params(raw)

    def read_track(self, m):
        self.track = Track(seconds(m.header.stamp), m.valid, m.x_m, m.y_m, m.heading_rad, m.speed_mps, m.yaw_rate_radps)

    def read_path(self, m):
        self.path = Path(m.x_start_m, m.length_m, m.y_from_m, m.y_to_m, m.speed_mps, m.x_stop_m)
        self.path_stamp = seconds(m.header.stamp)

    def step(self):
        now = self.get_clock().now().nanoseconds*1e-9
        fresh = self.path is not None and 0 <= now-self.path_stamp <= self.max_path_age
        self.send(self.controller.step(now, self.track, self.path if fresh else None))

    def send(self, command):
        if command.speed > 0 and self.settings:  # once per drive, so the recording shows what was used
            self.get_logger().info(f"Driving with {self.settings}")
            self.settings = ""
        twist = Twist()
        twist.linear.x, twist.angular.z = command.speed, command.turn_rate
        self.twist.publish(twist)
        message = WheelCommand(left_radps=command.left, right_radps=command.right,
                               left_feedforward_v=command.left_voltage, right_feedforward_v=command.right_voltage)
        message.header.stamp = self.get_clock().now().to_msg()
        self.wheels.publish(message)


def main():
    rclpy.init()
    node = MotionControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.send(node.controller.stop())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
