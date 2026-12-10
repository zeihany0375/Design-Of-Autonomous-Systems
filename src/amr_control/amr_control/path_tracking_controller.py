"""ROS 2 node ``path_tracking_controller``: controller C1 at 100 Hz (wraps core.ControllerCore).

Subscribes (callbacks only fill time-stamped buffers):
  /lane/pose (geometry_msgs/PoseStamped)   stamp = capture time; position.y = offset to the seen lane
                                           centre [m, left +]; yaw = heading to the lane [rad];
                                           position.x = look-ahead of the measurement [m]
  /joint_states (sensor_msgs/JointState)   wheel velocities [rad/s] -> v = r_enc (w_R + w_L) / 2 [m/s]
  /imu/data (sensor_msgs/Imu)              angular_velocity.z = yaw rate [rad/s]
  /battery/state (sensor_msgs/BatteryState) voltage [V] for the duty cycle
  /planning/path_segments (std_msgs/Float64MultiArray)  buildPath segments (track frame)
  /task/state (std_msgs/String)            IDLE / RUN / STOP
Publishes:
  /motor/cmd_voltage (Float64MultiArray)   [V_R, V_L] [V] after protection
  /motor/cmd_duty (Float64MultiArray)      [d_R, d_L] = V / V_bat, clipped to [-1, 1]
  /control/diagnostics (diagnostic_msgs/DiagnosticArray)  readable key/values at 10 Hz
  /control/debug (Float64MultiArray), 100 Hz, layout (index: value [unit]):
    0 t [s] | 1-4 e_y [m], e_psi [rad], e_v [m/s], e_Omega [rad/s] |
    5-9 predicted x [m], y [m], psi [rad], v [m/s], Omega [rad/s] | 10 v_ref [m/s] | 11 kappa [1/m] |
    12 V_R [V] | 13 V_L [V] | 14 saturated [0/1] | 15 camera age [s] | 16 compute time [s]
Parameters: config_dir (folder with the 3 YAML files; default: package share), plus overrides
task, encoder_wheel_radius [m], auto_run (negative / empty = use controller.yaml).
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np
import rclpy
import rclpy.executors
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import Float64MultiArray, String

from .core import ControllerCore
from .gains import load_gains
from .params import core_config, default_config_dir, load_params, load_yaml
from .path import lane_change_segments


def stamp_seconds(stamp) -> float:
    """builtin_interfaces/Time -> seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quaternion(q) -> float:
    """Heading [rad] from a quaternion (rotation about z)."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class PathTrackingController(Node):
    """100 Hz timer around ControllerCore; publishes commands, diagnostics and debug."""

    def __init__(self) -> None:
        super().__init__("path_tracking_controller")
        folder = Path(self.declare_parameter("config_dir", "").value or default_config_dir())
        self.cfg = load_yaml(folder / "controller.yaml")
        for key, default in (("task", -1), ("encoder_wheel_radius", -1.0), ("auto_run", "")):
            value = self.declare_parameter(key, default).value
            if value not in (-1, -1.0, ""):
                self.cfg[key] = value if key != "auto_run" else str(value).lower() == "true"
        P = load_params(folder / "robot_params.yaml")
        v_grid, K_sched = load_gains(folder / "lqr_gains.yaml")
        self.core = ControllerCore(P, v_grid, K_sched, core_config(self.cfg))
        self.P = P
        self.yaw_rate: float | None = None
        self.battery = (float(self.cfg["battery_voltage_default"]), -math.inf)  # (voltage, time)
        self.path_received = False
        self.compute_time = 0.0
        self.step_count = 0

        self.voltage_pub = self.create_publisher(Float64MultiArray, "/motor/cmd_voltage", 10)
        self.duty_pub = self.create_publisher(Float64MultiArray, "/motor/cmd_duty", 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, "/control/debug", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/control/diagnostics", 10)
        self.create_subscription(PoseStamped, "/lane/pose", self.on_lane, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/battery/state", self.on_battery, 10)
        self.create_subscription(Float64MultiArray, "/planning/path_segments", self.on_path, 10)
        self.create_subscription(String, "/task/state", self.on_task_state, 10)
        self.create_timer(P.Ts, self.on_timer)
        self.diag_every = max(1, round(1.0 / (P.Ts * float(self.cfg["diagnostics_rate"]))))
        self.get_logger().info(
            f"Controller C1 ready: task {self.cfg['task']}, v_top {P.v_top:.2f} m/s, V_bat {P.V_bat:.1f} V. "
            "Waiting for RUN, camera, encoders and IMU.")

    # ------------------------------------------------------------------ callbacks: fill buffers only
    def on_lane(self, msg: PoseStamped) -> None:
        self.core.add_camera(stamp_seconds(msg.header.stamp), msg.pose.position.y,
                             yaw_from_quaternion(msg.pose.orientation), msg.pose.position.x)

    def on_imu(self, msg: Imu) -> None:
        self.yaw_rate = msg.angular_velocity.z

    def on_joints(self, msg: JointState) -> None:
        names = list(msg.name)
        try:
            w_R = msg.velocity[names.index(self.cfg["right_wheel_joint"])] * float(self.cfg["right_wheel_sign"])
            w_L = msg.velocity[names.index(self.cfg["left_wheel_joint"])] * float(self.cfg["left_wheel_sign"])
        except (ValueError, IndexError):
            return  # other joints or no velocities in this message
        if self.yaw_rate is None:
            return  # the predictor needs both v and Omega
        t = stamp_seconds(msg.header.stamp) or self.now_seconds()
        self.core.add_encoder(t, float(self.cfg["encoder_wheel_radius"]) * (w_R + w_L) / 2, self.yaw_rate)

    def on_battery(self, msg: BatteryState) -> None:
        if msg.voltage > 1.0:
            self.battery = (float(msg.voltage), self.now_seconds())

    def on_path(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 7 or (len(msg.data) - 3) % 4:
            self.get_logger().warn(f"Path message with {len(msg.data)} values ignored: need 3 + 4 per segment.")
            return
        self.core.set_path(np.array(msg.data))
        self.path_received = True

    def on_task_state(self, msg: String) -> None:
        self.start_default_path()
        for event in self.core.set_task_state(msg.data.strip().upper(), self.now_seconds()):
            self.get_logger().info(event)

    # ------------------------------------------------------------------ 100 Hz step
    def on_timer(self) -> None:
        t = self.now_seconds()
        if self.cfg.get("auto_run") and not self.core.running and not self.core.done and self.core.camera is not None:
            self.on_task_state(String(data="RUN"))
        start = time.perf_counter()
        result = self.core.step(t)
        self.compute_time = time.perf_counter() - start
        self.core.report_compute_time(self.compute_time)
        for event in result.events:
            self.get_logger().info(event)

        V_bat = self.battery[0] if t - self.battery[1] < float(self.cfg["battery_timeout"]) else float(
            self.cfg["battery_voltage_default"])
        duty = np.clip(result.U / V_bat, -1.0, 1.0)
        self.voltage_pub.publish(Float64MultiArray(data=[float(u) for u in result.U]))
        self.duty_pub.publish(Float64MultiArray(data=[float(d) for d in duty]))
        self.debug_pub.publish(Float64MultiArray(data=[
            t, *map(float, result.e), *map(float, result.X_pred), float(result.ref[0]), result.kappa,
            float(result.U[0]), float(result.U[1]), float(result.saturated), result.camera_age, self.compute_time]))
        self.step_count += 1
        if self.step_count % self.diag_every == 0:
            self.publish_diagnostics(result, V_bat)

    def publish_diagnostics(self, result, V_bat: float) -> None:
        """Readable key/values: ros2 topic echo /control/diagnostics."""
        def fmt(value: float, scale: float = 1.0, digits: int = 2) -> str:
            return "n/a" if value is None or math.isnan(value) else f"{value * scale:.{digits}f}"

        values = {
            "state": result.mode, "e_y [mm]": fmt(result.e[0], 1e3, 1), "e_psi [deg]": fmt(result.e[1], 180 / math.pi),
            "v_ref [m/s]": fmt(result.ref[0]), "v [m/s]": fmt(result.X_pred[3]),
            "V_R [V]": fmt(result.U[0]), "V_L [V]": fmt(result.U[1]), "V_bat [V]": fmt(V_bat, digits=1),
            "saturated": str(result.saturated), "camera age [ms]": fmt(result.camera_age, 1e3, 0),
            "compute time [ms]": fmt(self.compute_time, 1e3, 3), "path received": str(self.path_received),
        }
        level = DiagnosticStatus.OK if result.mode in ("TRACK", "DONE", "WAIT") else DiagnosticStatus.WARN
        if result.mode == "FAULT":
            level = DiagnosticStatus.ERROR
        status = DiagnosticStatus(level=level, name="amr_control: path tracking", message=result.mode,
                                  values=[KeyValue(key=k, value=v) for k, v in values.items()])
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(array)

    # ------------------------------------------------------------------ helpers
    def start_default_path(self) -> None:
        """Without a WP03 path, drive straight along the start lane (Task 1 needs nothing else)."""
        if self.path_received or not self.cfg.get("default_path", True):
            return
        y_start = 0.0 if int(self.cfg["task"]) == 1 else float(self.cfg["lane_centres_task2"][0])
        self.core.set_path(lane_change_segments(0.0, y_start, np.zeros((0, 3)), float(self.cfg["stop_x"])))
        self.path_received = True
        self.get_logger().info(f"No planner path: using the straight start lane y = {y_start:+.2f} m.")

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main() -> None:
    rclpy.init()
    node = PathTrackingController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.voltage_pub.publish(Float64MultiArray(data=[0.0, 0.0]))  # leave the motors off
        node.destroy_node()
        rclpy.try_shutdown()
