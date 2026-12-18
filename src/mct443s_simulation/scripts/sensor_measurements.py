#!/usr/bin/env python3
"""Adapt clean Gazebo sensor messages to the operational ROS interfaces."""

import json

import rclpy
import yaml
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan

from mct443s_simulation.noise_config import WHEEL_TOPICS, NoiseConfig, parse_seed
from mct443s_simulation.sensor_noise import (
    EncoderNoise, ImuNoise, LidarNoise, add_white_covariance,
)


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def vector_components(vector):
    return vector.x, vector.y, vector.z


class SensorMeasurements(Node):
    def __init__(self):
        super().__init__("sensor_measurements")
        config = NoiseConfig.from_layers(json.loads(self.declare_parameter("sensor_noise", "{}").value))
        seed = parse_seed(self.declare_parameter("sensor_noise_seed", "443").value)
        self.encoder = EncoderNoise(config.encoder)
        self.imu = ImuNoise(config.gyro, config.accel, seed)
        self.lidar = LidarNoise(config.lidar, seed)
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=False),
            post_callback=self.reset_noise,
        )
        self.imu_publisher = self.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        self.create_subscription(
            Imu, "/sim/imu/raw", self.publish_measurement, qos_profile_sensor_data
        )

        lidar_config = self.declare_parameter("lidar_config", "").value
        with open(lidar_config, encoding="utf-8") as settings:
            rate_hz = float(yaml.safe_load(settings)["update_rate_hz"])
        self.scan_period_s = 1.0 / rate_hz if rate_hz > 0.0 else 0.0
        self.scan_publisher = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, "/sim/scan", self.publish_scan, qos_profile_sensor_data
        )
        if self.encoder.step:
            output, clean = WHEEL_TOPICS
            self.wheel_publisher = self.create_publisher(JointState, output, 10)
            self.create_subscription(JointState, clean, self.publish_wheels, 10)

    def reset_noise(self, _jump):
        for sensor in (self.encoder, self.imu, self.lidar):
            sensor.reset()

    def publish_wheels(self, msg):
        msg.position, msg.velocity = self.encoder.measure(
            stamp_ns(msg), msg.name, msg.position, msg.velocity
        )
        self.wheel_publisher.publish(msg)

    def publish_scan(self, scan):
        # Gazebo computes all the rays from one scene snapshot.
        scan.scan_time = self.scan_period_s
        scan.time_increment = 0.0
        if self.lidar.active:
            scan.ranges = self.lidar.measure(stamp_ns(scan), scan.ranges, scan.range_min, scan.range_max)
        self.scan_publisher.publish(scan)

    def publish_measurement(self, raw):
        measurement = Imu()
        measurement.header = raw.header
        measurement.angular_velocity = raw.angular_velocity
        measurement.angular_velocity_covariance = raw.angular_velocity_covariance
        measurement.linear_acceleration = raw.linear_acceleration
        measurement.linear_acceleration_covariance = raw.linear_acceleration_covariance
        measurement.orientation.w = 1.0
        measurement.orientation_covariance[0] = -1.0
        if self.imu.gyro_active or self.imu.accel_active:
            rates, acceleration = self.imu.measure(
                stamp_ns(raw), vector_components(raw.angular_velocity), vector_components(raw.linear_acceleration)
            )
            if self.imu.gyro_active and raw.angular_velocity_covariance[0] != -1.0:
                measurement.angular_velocity.x, measurement.angular_velocity.y, measurement.angular_velocity.z = map(float, rates)
                measurement.angular_velocity_covariance = add_white_covariance(
                    raw.angular_velocity_covariance, self.imu.gyro.white_sigma
                )
            if self.imu.accel_active and raw.linear_acceleration_covariance[0] != -1.0:
                measurement.linear_acceleration.x, measurement.linear_acceleration.y, measurement.linear_acceleration.z = map(
                    float, acceleration
                )
                measurement.linear_acceleration_covariance = add_white_covariance(
                    raw.linear_acceleration_covariance, self.imu.accel.white_sigma
                )
        self.imu_publisher.publish(measurement)


def main():
    rclpy.init()
    node = SensorMeasurements()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
