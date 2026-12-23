"""Camera, its mounting transform and lane detection only."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from amr_hardware.calibration import load_info
from amr_hardware.geometry import FRAMES, default_file, load_geometry, sensor_pose, transform_arguments
from amr_hardware.mount import optical_pose


def bench(context):
    def filename(name):
        return Path(LaunchConfiguration(name).perform(context)).expanduser().resolve(strict=True)

    camera = filename("camera_config")
    calibration = filename("calibration")
    params = yaml.safe_load(camera.read_text())["vision_camera"]["ros__parameters"]
    load_info(calibration, (params["width"], params["height"]))
    if LaunchConfiguration("mount").perform(context):
        pose = optical_pose(filename("mount"))
    else:
        pose = sensor_pose(load_geometry(filename("geometry"), ["camera"]), "camera")
    args = transform_arguments(pose, FRAMES["camera"])
    settings = filename("perception_config")
    common = {"use_sim_time": False}
    return [
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=args,
             parameters=[common], output="screen"),
        Node(package="amr_perception", executable="lane_detection", name="lane_detection",
             parameters=[str(settings), dict(common, publish_debug=True)],
             output="screen"),
        Node(package="amr_hardware", executable="vision_camera",
             parameters=[str(camera), dict(common, calibration_file=str(calibration),
                                          collect_calibration=False)],
             output="screen", on_exit=Shutdown(reason="Camera exited")),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory("amr_hardware")) / "config"
    local = Path.home() / ".ros/mct443s"
    return LaunchDescription([
        DeclareLaunchArgument("camera_config", default_value=str(config / "camera.yaml")),
        DeclareLaunchArgument("calibration", default_value=str(local / "imx219.yaml")),
        DeclareLaunchArgument("geometry", default_value=str(default_file())),
        DeclareLaunchArgument("mount", default_value="",
                              description="Optional pose file that replaces the camera pose in geometry"),
        DeclareLaunchArgument("perception_config", default_value=str(config / "lane_detection.yaml")),
        OpaqueFunction(function=bench),
    ])
