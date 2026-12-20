"""Stationary raw camera, measured optical TF and B2 only."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from mct443s_hardware.calibration import load_info
from mct443s_hardware.mount import optical_pose


def bench(context):
    def filename(name):
        return Path(LaunchConfiguration(name).perform(context)).expanduser().resolve(strict=True)

    camera = filename("camera_config")
    calibration = filename("calibration")
    params = yaml.safe_load(camera.read_text())["vision_camera"]["ros__parameters"]
    load_info(calibration, (params["width"], params["height"]))
    pose = optical_pose(filename("mount"))
    args = []
    for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), pose):
        args.extend(["--" + key, str(value)])
    args.extend(["--frame-id", "base_footprint", "--child-frame-id", "camera_optical_frame"])
    nav = Path(get_package_share_directory("mct443s_navigation"))
    common = {"use_sim_time": False}
    return [
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=args,
             parameters=[common], output="screen"),
        Node(package="mct443s_navigation", executable="lane_detection", name="lane_detection",
             parameters=[str(nav / "config/perception_estimation.yaml"),
                         dict(common, base_frame="base_footprint", floor_z=0.0,
                              publish_debug=True, publish_development_geometry=True)],
             output="screen"),
        Node(package="mct443s_hardware", executable="vision_camera",
             parameters=[str(camera), dict(common, calibration_file=str(calibration),
                                          collect_calibration=False)],
             output="screen", on_exit=Shutdown(reason="Camera exited")),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory("mct443s_hardware")) / "config"
    local = Path.home() / ".ros/mct443s"
    return LaunchDescription([
        DeclareLaunchArgument("camera_config", default_value=str(config / "camera.yaml")),
        DeclareLaunchArgument("calibration", default_value=str(local / "imx219.yaml")),
        DeclareLaunchArgument("mount", default_value=str(local / "mount.yaml")),
        OpaqueFunction(function=bench),
    ])
