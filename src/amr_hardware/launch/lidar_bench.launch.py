"""LD06 LiDAR on the Pi GPIO UART (/dev/ttyAMA0) and its mounting transform.

Needs the ldlidar_stl_ros2 driver in the workspace (see hardware/pi_setup).
The mounting position comes from config/robot_geometry.yaml.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from amr_hardware.geometry import FRAMES, default_file, load_geometry, sensor_pose, transform_arguments


def mount(context):
    geometry = load_geometry(LaunchConfiguration("geometry").perform(context), ["lidar"])
    return [Node(package="tf2_ros", executable="static_transform_publisher", name="lidar_mount", output="screen",
                 arguments=transform_arguments(sensor_pose(geometry, "lidar"), FRAMES["lidar"]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyAMA0"),
        DeclareLaunchArgument("geometry", default_value=str(default_file())),
        OpaqueFunction(function=mount),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="ld06",
             output="screen",
             parameters=[{"product_name": "LDLiDAR_LD06", "topic_name": "scan",
                          "frame_id": FRAMES["lidar"], "port_name": LaunchConfiguration("lidar_port"),
                          "port_baudrate": 230400, "laser_scan_dir": True,
                          "enable_angle_crop_func": False}]),
    ])
