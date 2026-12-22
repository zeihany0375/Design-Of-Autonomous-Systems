"""ESP32 bridge (BMI160 IMU on /imu/data) plus the base_link -> imu_link mounting TF.

Mount, as measured on the robot (2026-12-21): IMU 10.24 mm behind the robot
centre, on the centre line; IMU X points backward, Y left, Z down, i.e. a 180 deg
rotation about the robot's Y axis (pitch = pi). The height (z) has not been
measured; state_estimation uses only the rotation, so it does not affect results.
"""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MOUNT = {"imu_x": "-0.01024", "imu_y": "0.0", "imu_z": "0.0",
         "imu_roll": "0.0", "imu_pitch": str(math.pi), "imu_yaw": "0.0"}


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=value) for name, value in MOUNT.items()]
    args.append(DeclareLaunchArgument("port", default_value="/dev/serial/by-id/"
                                      "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"))
    tf_args = []
    for flag, name in (("--x", "imu_x"), ("--y", "imu_y"), ("--z", "imu_z"),
                       ("--roll", "imu_roll"), ("--pitch", "imu_pitch"), ("--yaw", "imu_yaw")):
        tf_args += [flag, LaunchConfiguration(name)]
    tf_args += ["--frame-id", "base_link", "--child-frame-id", "imu_link"]
    return LaunchDescription(args + [
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=tf_args,
             output="screen"),
        Node(package="mct443s_hardware", executable="esp32_bridge", output="screen",
             parameters=[{"port": LaunchConfiguration("port")}]),
    ])
