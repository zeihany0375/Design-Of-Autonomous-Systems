#!/usr/bin/env python3
"""Publish simulated IMU measurements and LaserScan timing metadata."""

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan


class SensorMeasurements(Node):
    def __init__(self):
        super().__init__("sensor_measurements")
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

    def publish_scan(self, scan):
        # Gazebo computes all the rays from one scene snapshot.
        scan.scan_time = self.scan_period_s
        scan.time_increment = 0.0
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
