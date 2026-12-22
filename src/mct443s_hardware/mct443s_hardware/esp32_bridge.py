"""ESP32 USB-serial bridge: publishes the BMI160 IMU as sensor_msgs/Imu on /imu/data.

The firmware (hardware/esp32_firmware/mct443s_esp32) sends NMEA-style ASCII lines:
    $IMU,<seq>,<t_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>*HH
Values are raw counts in the IMU's own axes. This node keeps them in the
``imu_link`` frame; the base_link -> imu_link mounting rotation is a static TF,
so consumers such as state_estimation rotate them into the robot frame.

Timestamps: each sample carries the ESP32 clock (micros). The node maps it onto
ROS time with a minimum-latency filter, so USB delivery jitter does not reach
the stamps, stamps never lie in the future and always increase.
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

G = 9.80665
WRAP_US = 1 << 32


def parse_line(raw):
    """Return (kind, fields) for a valid line, None for a corrupted one."""
    line = raw.strip()
    if not line.startswith("$") or len(line) < 5 or line[-3] != "*":
        return None
    body = line[1:-3]
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    try:
        if checksum != int(line[-2:], 16):
            return None
    except ValueError:
        return None
    kind, *fields = body.split(",")
    return kind, fields


def parse_info(fields):
    return dict(field.split("=", 1) for field in fields if "=" in field)


class ClockMap:
    """Map a device microsecond counter onto host seconds.

    offset = host_receive - device_time is smallest for the least-delayed
    messages; tracking that minimum (allowing slow positive drift) removes
    transport jitter. A large backwards jump of the device clock means the
    ESP32 rebooted, so the map restarts.
    """

    def __init__(self, drift=2e-4):
        self.drift = drift
        self.reset()

    def reset(self):
        self.last_raw = None
        self.device = 0.0
        self.offset = None
        self.last_host = None
        self.last_stamp = None

    def stamp(self, raw_us, host):
        if self.last_raw is not None:
            delta = (raw_us - self.last_raw) % WRAP_US
            if delta > WRAP_US // 2 or delta > 5_000_000:  # backwards or >5 s gap: reboot or stall
                self.reset()
        if self.last_raw is None:
            self.device = raw_us * 1e-6
        else:
            self.device += ((raw_us - self.last_raw) % WRAP_US) * 1e-6
        self.last_raw = raw_us
        offset = host - self.device
        if self.offset is None:
            self.offset = offset
        else:
            allowed = self.offset + self.drift * max(host - self.last_host, 0.0)
            self.offset = min(offset, allowed)
        self.last_host = host
        value = self.device + self.offset
        if self.last_stamp is not None and value <= self.last_stamp:
            # The offset estimate just dropped by more than one sample period
            # (start-up only). Moving this stamp forward would put it in the
            # future, so the sample is skipped instead.
            return None
        self.last_stamp = value
        return value


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__("esp32_bridge")
        p = self.declare_parameter
        self.port_name = p("port", "/dev/serial/by-id/"
                           "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0").value
        self.baud = p("baud", 460800).value
        self.frame_id = p("frame_id", "imu_link").value
        self.acc_lsb = float(p("default_acc_lsb_per_g", 8192.0).value)
        self.gyr_lsb = float(p("default_gyr_lsb_per_dps", 65.6).value)
        # Measured at rest on the robot, 2026-12-21, 3000 samples at 200 Hz:
        # gyro std 0.0020/0.0049/0.0024 rad/s, accel std 0.065/0.032/0.033 m/s^2 (x/y/z).
        self.gyro_var = float(p("gyro_variance", 2.5e-5).value)  # (rad/s)^2, worst axis
        self.accel_var = float(p("accel_variance", 4.2e-3).value)  # (m/s^2)^2, worst axis
        self.publisher = self.create_publisher(Imu, p("imu_topic", "/imu/data").value,
                                               qos_profile_sensor_data)
        self.clock_map = ClockMap()
        self.counts = dict(imu=0, bad=0, gaps=0, errors=0, skipped=0)
        self.last_seq = None
        self.last_stat = ""
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()
        self.report_time = time.monotonic()
        self.create_timer(5.0, self.report)

    def host_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def read_loop(self):
        import serial  # imported here so the parsing helpers work without pyserial
        while not self.stop.is_set():
            try:
                with serial.Serial(self.port_name, self.baud, timeout=0.2) as port:
                    self.get_logger().info(f"Opened {self.port_name} at {self.baud} baud")
                    self.clock_map.reset()
                    self.last_seq = None
                    port.reset_input_buffer()
                    while not self.stop.is_set():
                        raw = port.readline()
                        if raw:
                            self.handle_line(raw.decode("ascii", errors="replace"), self.host_now())
            except (OSError, serial.SerialException) as error:
                if not self.stop.is_set():
                    self.get_logger().warning(f"Serial port problem ({error}); retrying in 1 s",
                                              throttle_duration_sec=10.0)
                    time.sleep(1.0)

    def handle_line(self, raw, host):
        parsed = parse_line(raw)
        if parsed is None:
            self.counts["bad"] += 1
            return
        kind, fields = parsed
        if kind == "IMU" and len(fields) == 8:
            self.publish_imu(fields, host)
        elif kind == "INFO":
            info = parse_info(fields)
            self.acc_lsb = float(info.get("acc_lsb_per_g", self.acc_lsb))
            self.gyr_lsb = float(info.get("gyr_lsb_per_dps", self.gyr_lsb))
            self.get_logger().info("ESP32 " + ",".join(fields))
        elif kind == "STAT":
            self.last_stat = ",".join(fields)
        elif kind == "ERR":
            self.counts["errors"] += 1
            self.get_logger().warning("ESP32 error: " + ",".join(fields))
        else:
            self.counts["bad"] += 1

    def publish_imu(self, fields, host):
        try:
            seq, t_us = int(fields[0]), int(fields[1])
            ax, ay, az, gx, gy, gz = (int(v) for v in fields[2:])
        except ValueError:
            self.counts["bad"] += 1
            return
        if self.last_seq is not None and seq != self.last_seq + 1:
            self.counts["gaps"] += 1
        self.last_seq = seq
        stamp = self.clock_map.stamp(t_us, host)
        if stamp is None:
            self.counts["skipped"] += 1
            return
        msg = Imu()
        msg.header.frame_id = self.frame_id
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9)) % 1_000_000_000
        msg.orientation_covariance[0] = -1.0  # no orientation estimate from this sensor
        acc = G / self.acc_lsb
        gyr = math.radians(1.0) / self.gyr_lsb
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (
            ax * acc, ay * acc, az * acc)
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (
            gx * gyr, gy * gyr, gz * gyr)
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = self.gyro_var
            msg.linear_acceleration_covariance[i] = self.accel_var
        self.publisher.publish(msg)
        self.counts["imu"] += 1

    def report(self):
        now = time.monotonic()
        rate = self.counts["imu"] / (now - self.report_time)
        self.get_logger().info(
            f"imu {rate:.1f} Hz, seq gaps {self.counts['gaps']}, bad lines {self.counts['bad']}, "
            f"esp32 errors {self.counts['errors']}, start-up skips {self.counts['skipped']}, esp32 stat [{self.last_stat}]")
        self.counts["imu"] = 0
        self.report_time = now

    def destroy_node(self):
        self.stop.set()
        self.thread.join(timeout=1.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
