#!/usr/bin/env python3
"""Apply image noise without competing with wheel and IMU callbacks."""

import json

import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from mct443s_simulation.noise_config import IMAGE_TOPICS, NoiseConfig, parse_seed
from mct443s_simulation.sensor_noise import CameraNoise


class CameraMeasurements(Node):
    def __init__(self):
        super().__init__("camera_measurements")
        config = NoiseConfig.from_layers(json.loads(self.declare_parameter("sensor_noise", "{}").value))
        seed = parse_seed(self.declare_parameter("sensor_noise_seed", "443").value)
        self.camera = CameraNoise(config.camera, seed)
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=False),
            post_callback=self.reset_noise,
        )
        output, clean = IMAGE_TOPICS
        self.images = self.create_publisher(Image, output, qos_profile_sensor_data)
        self.create_subscription(Image, clean, self.publish_image, qos_profile_sensor_data)

    def reset_noise(self, _jump):
        self.camera.reset()

    def publish_image(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        try:
            self.camera.measure(
                stamp_ns, msg.data, msg.width, msg.height, msg.step, msg.encoding, in_place=True
            )
        except ValueError as error:
            self.get_logger().warning(f"Passing image through: {error}", once=True)
        self.images.publish(msg)


def main():
    rclpy.init()
    node = CameraMeasurements()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
