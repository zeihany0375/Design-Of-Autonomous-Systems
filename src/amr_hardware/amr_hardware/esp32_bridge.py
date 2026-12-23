"""ESP32 USB-serial bridge: IMU on /imu/data, wheels on /joint_states, motors from /wheel_command.

The firmware (hardware/esp32_firmware/mct443s_esp32) sends NMEA-style ASCII lines:
    $IMU,<seq>,<t_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>*HH
    $ENC,<seq>,<t_us>,<m1_count>,<m2_count>,<m1_cps>,<m2_cps>,<m1_mV>,<m2_mV>,<state>*HH
and receives
    $CMD,<seq>,<m1_cps>,<m2_cps>,<m1_volt>,<m2_volt>*HH
The ESP32 only knows motors M1 and M2 and encoder counts. Which one is left, its direction and
the counts per wheel turn come from robot_geometry.yaml. The ESP32 stops the motors when no
command arrives for 0.2 s, so this node never repeats an old command.

IMU values are raw counts in the IMU's own axes. This node keeps them in the
``imu_link`` frame; the base_link -> imu_link mounting rotation is a static TF,
so consumers such as state_estimation rotate them into the robot frame.

Timestamps: each sample carries the ESP32 clock (micros). The node maps it onto
the Pi's raw clock with a minimum-latency filter, so USB delivery jitter does not
reach the stamps, and converts to ROS time last. Time sync over a phone hotspot moves
the normal clock by 0.2 s within minutes. The raw clock is never adjusted.
"""

import math
import threading
import time

from amr_msgs.msg import WheelCommand
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray

G = 9.80665
WRAP_US = 1 << 32
JOINTS = ["Left_Wheel_Joint", "Right_Wheel_Joint"]
DRIVE_STATES = ["released", "driving", "braking", "stalled", "turning the wrong way"]
MAX_COMMAND_AGE = 0.1  # s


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


def frame_line(body):
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    return f"${body}*{checksum:02X}\n".encode("ascii")


class Watchdog:
    """After the Pi was switched on, the ESP32 sometimes sends only unreadable data until it is reset.

    Never acts once a good line came, so it cannot reset the ESP32 during a drive.
    """

    WAIT, TRIES = 3., 3  # s without a good line, resets before giving up

    def __init__(self, now):
        self.since, self.resets, self.alive = now, 0, False

    def reset_due(self, now, good):
        self.alive = self.alive or good
        if self.alive or self.resets >= self.TRIES or now-self.since < self.WAIT:
            return False
        self.since, self.resets = now, self.resets+1
        return True


def reset_esp32(port):
    """The same signals the upload tool uses: RTS pulls the EN pin low, DTR would choose upload mode."""
    port.dtr = False
    port.rts = True
    time.sleep(.1)
    port.rts = False
    port.reset_input_buffer()


class Wheels:
    """Translate between left/right wheels in radians and motors M1/M2 in encoder counts."""

    TOP_SPEED = 60.  # rad/s. The motors reach about 50, so more than this is electrical noise on the encoder wire
    FORGIVE = 5  # false readings in a row. After more, the encoder is really broken and the robot has to stop

    def __init__(self, left_motor, left_direction, right_direction, counts_per_turn):
        if left_motor not in ("M1", "M2") or {left_direction, right_direction}-{-1, 1} or counts_per_turn <= 0:
            raise ValueError("left_motor must be M1 or M2, directions 1 or -1, counts_per_turn positive")
        self.motor = (0, 1) if left_motor == "M1" else (1, 0)  # motor index of the left and right wheel
        self.direction = (left_direction, right_direction)
        self.counts_per_rad = counts_per_turn/(2*math.pi)
        self.total = [0, 0]
        self.last = None
        self.rate = [0., 0.]  # last believable counts per second of M1 and M2
        self.false_in_a_row = [0, 0]
        self.noisy = []  # motors with a false reading in the last call

    def restart(self):
        """The ESP32 counts from zero again. Keep the wheel angles continuous."""
        self.last = None

    def positions(self, counts, seconds=None):
        """Wheel angles. `seconds` since the previous counts makes it replace false readings."""
        self.noisy = []
        if self.last is not None:
            for m in (0, 1):
                change = counts[m]-self.last[m]
                if seconds is not None and 0 < seconds < .5:
                    if abs(change) > self.TOP_SPEED*self.counts_per_rad*seconds:
                        self.noisy.append(m)
                        self.false_in_a_row[m] += 1
                        if self.false_in_a_row[m] <= self.FORGIVE:
                            change = self.rate[m]*seconds
                    else:
                        self.false_in_a_row[m] = 0
                        self.rate[m] = change/seconds
                self.total[m] += change
        self.last = list(counts)
        return self.to_wheels(self.total)

    def believable(self, speeds):
        """The reported speeds, with the last good value for a wheel whose reading was false."""
        return [self.rate[m] if m in self.noisy and self.false_in_a_row[m] <= self.FORGIVE else speeds[m]
                for m in (0, 1)]

    def side(self, motor):
        return ("left", "right")[self.motor.index(motor)]

    def to_wheels(self, motors):
        return [motors[m]*d/self.counts_per_rad for m, d in zip(self.motor, self.direction)]

    def to_volts(self, millivolts):
        return [millivolts[m]*d/1000 for m, d in zip(self.motor, self.direction)]

    def command(self, speeds, volts):
        """[m1_cps, m2_cps, m1_volt, m2_volt] for left and right wheel speeds and voltages."""
        out = [0.]*4
        for m, d, speed, volt in zip(self.motor, self.direction, speeds, volts):
            out[m], out[2+m] = d*speed*self.counts_per_rad, d*volt
        if not all(map(math.isfinite, out)):
            raise ValueError("wheel command is not finite")
        return out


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


class HostClock:
    """The Pi's raw clock, and its conversion to ROS time at this moment."""

    def __init__(self, ros_now, raw_now=lambda: time.clock_gettime(time.CLOCK_MONOTONIC_RAW)):
        self.ros_now, self.raw_now = ros_now, raw_now

    def to_ros(self, raw):
        return raw + self.ros_now() - self.raw_now()


def set_stamp(header, stamp):
    header.stamp.sec, header.stamp.nanosec = divmod(int(round(stamp*1e9)), 1_000_000_000)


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
        self.host_clock = HostClock(self.host_now)
        self.clock_map = ClockMap()
        self.wheel_clock = ClockMap()  # its own, because IMU and wheel lines may arrive out of order
        self.port = None
        self.command_seq = 0
        self.drive_state = 0
        self.wheels = None
        self.wheel_us = None  # ESP32 time of the last wheel line
        left = p("left_motor", "").value
        directions = p("left_direction", 1).value, p("right_direction", 1).value
        counts = p("counts_per_turn", 0).value
        if left:
            self.wheels = Wheels(left, *directions, counts)
            self.joints = self.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
            self.voltage = self.create_publisher(Float32MultiArray, "/motor_voltage", qos_profile_sensor_data)
            self.create_subscription(WheelCommand, "/wheel_command", self.send_command, 1)
        else:
            self.get_logger().warning("drive.left_motor is not set in robot_geometry.yaml. IMU only, no wheels.")
        self.counts = dict(imu=0, wheels=0, bad=0, gaps=0, errors=0, skipped=0)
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
                with serial.Serial(self.port_name, self.baud, timeout=0.2, write_timeout=0.05) as port:
                    self.get_logger().info(f"Opened {self.port_name} at {self.baud} baud")
                    self.restart()
                    port.reset_input_buffer()
                    self.port = port
                    watchdog = Watchdog(time.monotonic())
                    while not self.stop.is_set():
                        raw = port.readline()
                        good = bool(raw) and self.handle_line(raw.decode("ascii", errors="replace"),
                                                              self.host_clock.raw_now())
                        if watchdog.reset_due(time.monotonic(), good):
                            self.get_logger().warning("No readable data from the ESP32. Resetting it "
                                                      f"({watchdog.resets} of {watchdog.TRIES}).")
                            reset_esp32(port)
                            self.restart()
            except (OSError, serial.SerialException) as error:
                self.port = None
                if not self.stop.is_set():
                    self.get_logger().warning(f"Serial port problem ({error}); retrying in 1 s",
                                              throttle_duration_sec=10.0)
                    time.sleep(1.0)

    def restart(self):
        self.clock_map.reset()
        self.wheel_clock.reset()
        self.last_seq = None
        if self.wheels:
            self.wheels.restart()

    def send_command(self, msg):
        age = self.host_now()-(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
        if not -0.01 <= age <= MAX_COMMAND_AGE:
            self.get_logger().warning(f"Ignored a wheel command that is {age:.2f} s old", throttle_duration_sec=2.0)
            return
        try:
            values = self.wheels.command((msg.left_radps, msg.right_radps),
                                         (msg.left_feedforward_v, msg.right_feedforward_v))
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=2.0)
            return
        self.write(values)

    def write(self, values):
        port = self.port
        if port is None:
            return
        self.command_seq += 1
        line = frame_line(f"CMD,{self.command_seq},{values[0]:.1f},{values[1]:.1f},{values[2]:.3f},{values[3]:.3f}")
        try:
            port.write(line)
        except (OSError, TypeError) as error:  # port closed or unplugged. The ESP32 stops by itself
            self.get_logger().warning(f"Could not send a wheel command ({error})", throttle_duration_sec=2.0)

    def handle_line(self, raw, host):
        parsed = parse_line(raw)
        if parsed is None:
            self.counts["bad"] += 1
            return False
        kind, fields = parsed
        if kind == "IMU" and len(fields) == 8:
            self.publish_imu(fields, host)
        elif kind == "ENC" and len(fields) == 9:
            self.publish_wheels(fields, host)
        elif kind == "INFO":
            info = parse_info(fields)
            if "boot" in info:
                self.restart()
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
        return True

    def publish_wheels(self, fields, host):
        try:
            t_us, m1, m2 = (int(v) for v in fields[1:4])
            speeds = [float(v) for v in fields[4:6]]
            millivolts = [float(v) for v in fields[6:8]]
            state = int(fields[8])
        except ValueError:
            self.counts["bad"] += 1
            return
        if state != self.drive_state and 0 <= state < len(DRIVE_STATES):
            self.drive_state = state
            if state >= 3:
                self.get_logger().error(f"ESP32 stopped the motors: wheel {DRIVE_STATES[state]}. "
                                        "It drives again after a zero command (/stop).")
        if self.wheels is None:
            return
        seconds = None if self.wheel_us is None else ((t_us-self.wheel_us) % 2**32)*1e-6
        self.wheel_us = t_us
        positions = self.wheels.positions((m1, m2), seconds)
        for motor in self.wheels.noisy:
            self.get_logger().warning(f"False encoder pulses on the {self.wheels.side(motor)} wheel. Check its "
                                      "encoder cable. Using the last good speed.", throttle_duration_sec=1.0)
        stamp = self.wheel_clock.stamp(t_us, host)
        if stamp is None:
            self.counts["skipped"] += 1
            return
        msg = JointState(name=JOINTS, position=positions, velocity=self.wheels.to_wheels(self.wheels.believable(speeds)))
        set_stamp(msg.header, self.host_clock.to_ros(stamp))
        self.joints.publish(msg)
        self.voltage.publish(Float32MultiArray(data=self.wheels.to_volts(millivolts)))  # left, right
        self.counts["wheels"] += 1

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
        set_stamp(msg.header, self.host_clock.to_ros(stamp))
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
            f"imu {rate:.1f} Hz, wheels {self.counts['wheels'] / (now - self.report_time):.1f} Hz "
            f"({DRIVE_STATES[self.drive_state]}), seq gaps {self.counts['gaps']}, bad lines {self.counts['bad']}, "
            f"esp32 errors {self.counts['errors']}, start-up skips {self.counts['skipped']}, esp32 stat [{self.last_stat}]")
        self.counts["imu"] = self.counts["wheels"] = 0
        self.report_time = now

    def destroy_node(self):
        self.write([0.]*4)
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
