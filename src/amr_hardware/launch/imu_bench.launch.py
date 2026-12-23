"""ESP32 bridge (IMU, wheel encoders, wheel commands) and the IMU mounting transform.

The mounting position comes from config/robot_geometry.yaml. IMU x points backward,
y left and z down, which is half a turn about the robot's y axis.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from amr_hardware.geometry import (FRAMES, default_file, load_geometry, sensor_pose, transform_arguments,
                                   wheel_parameters)


def mount(context):
    geometry = load_geometry(LaunchConfiguration("geometry").perform(context), ["imu"])
    return [Node(package="tf2_ros", executable="static_transform_publisher", name="imu_mount", output="screen",
                 arguments=transform_arguments(sensor_pose(geometry, "imu"), FRAMES["imu"])),
            Node(package="amr_hardware", executable="esp32_bridge", output="screen",
                 parameters=[{"port": LaunchConfiguration("esp32_port"), **wheel_parameters(geometry)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("esp32_port", default_value="/dev/serial/by-id/"
                              "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"),
        DeclareLaunchArgument("geometry", default_value=str(default_file())),
        OpaqueFunction(function=mount),
    ])
