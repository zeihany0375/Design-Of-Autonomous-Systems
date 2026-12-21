"""LD06 LiDAR on the Pi GPIO UART (/dev/ttyAMA0) plus the base_link -> LiDAR_Link mounting TF.

Requires the ldlidar_stl_ros2 driver in the workspace (see hardware/pi_setup).

Mount: yaw = -90 deg was measured on the robot (2026-12-21): the robot front appears
at the LD06's +90 deg, and the scan is not mirrored. x and z are still the CAD values
from the URDF (0.07822 m, 0.1003 m) and have not been measured on the real robot.
"""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MOUNT = {"lidar_x": "0.07822", "lidar_y": "0.0", "lidar_z": "0.1003",
         "lidar_roll": "0.0", "lidar_pitch": "0.0", "lidar_yaw": str(-math.pi / 2)}


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=value) for name, value in MOUNT.items()]
    args.append(DeclareLaunchArgument("port", default_value="/dev/ttyAMA0"))
    tf_args = []
    for flag, name in (("--x", "lidar_x"), ("--y", "lidar_y"), ("--z", "lidar_z"),
                       ("--roll", "lidar_roll"), ("--pitch", "lidar_pitch"), ("--yaw", "lidar_yaw")):
        tf_args += [flag, LaunchConfiguration(name)]
    tf_args += ["--frame-id", "base_link", "--child-frame-id", "LiDAR_Link"]
    return LaunchDescription(args + [
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=tf_args,
             output="screen"),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="ld06",
             output="screen",
             parameters=[{"product_name": "LDLiDAR_LD06", "topic_name": "scan",
                          "frame_id": "LiDAR_Link", "port_name": LaunchConfiguration("port"),
                          "port_baudrate": 230400, "laser_scan_dir": True,
                          "enable_angle_crop_func": False}]),
    ])
