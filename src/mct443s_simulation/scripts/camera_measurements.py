#!/usr/bin/env python3
"""Apply image noise and delay without competing with wheel and IMU callbacks."""

import json

from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from mct443s_simulation.camera_delay import CameraDelay
from mct443s_simulation.measurement_runtime import run_measurements
from mct443s_simulation.noise_config import CAMERA_INFO_TOPICS, IMAGE_TOPICS, NoiseConfig, parse_seed
from mct443s_simulation.sensor_noise import CameraNoise


class CameraMeasurements(Node):
    def __init__(self):
        super().__init__("camera_measurements")
        config = NoiseConfig.from_layers(json.loads(self.declare_parameter("sensor_noise", "{}").value))
        seed = parse_seed(self.declare_parameter("sensor_noise_seed", "443").value)
        self.camera = CameraNoise(config.camera, seed)
        self.delay = CameraDelay(config.camera.delivery_delay_s) if config.camera.delivery_delay_s else None
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=False),
            post_callback=self.reset_noise,
        )
        output, clean = IMAGE_TOPICS
        self.images = self.create_publisher(Image, output, qos_profile_sensor_data)
        self.create_subscription(Image, clean, self.publish_image, qos_profile_sensor_data)
        if self.delay:
            info_output, info_input = CAMERA_INFO_TOPICS
            self.info = self.create_publisher(CameraInfo, info_output, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, info_input, self.receive_info, qos_profile_sensor_data)
            self.create_timer(.005, self.release_pairs)

    def reset_noise(self, _jump):
        self.camera.reset()
        if self.delay:
            self.delay.reset()

    def publish_image(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        try:
            self.camera.measure(
                stamp_ns, msg.data, msg.width, msg.height, msg.step, msg.encoding, in_place=True
            )
        except ValueError as error:
            self.get_logger().warning(f"Passing image through: {error}", once=True)
        if self.delay:
            self.delay.receive(stamp_ns, "image", msg)
        else:
            self.images.publish(msg)

    def receive_info(self, msg):
        stamp = msg.header.stamp
        self.delay.receive(stamp.sec * 1_000_000_000 + stamp.nanosec, "info", msg)

    def release_pairs(self):
        # The stamps stay at the time the picture was taken, as on the robot.
        for image, info in self.delay.release(self.get_clock().now().nanoseconds):
            self.info.publish(info)
            self.images.publish(image)


def main():
    run_measurements(CameraMeasurements)


if __name__ == "__main__":
    main()
