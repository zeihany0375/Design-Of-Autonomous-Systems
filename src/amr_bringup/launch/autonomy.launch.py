"""Perception, localization, planning and control. Same nodes on the robot and in simulation.

Later parameter files win: common settings, then the task, then the robot.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = Path(get_package_share_directory("amr_bringup"))/"config"
NODES = [("amr_perception", "lane_detection"), ("amr_localization", "state_estimation"),
         ("amr_localization", "track_localization"), ("amr_planning", "task_manager"),
         ("amr_control", "motion_controller")]


def nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    debug = value("debug") == "true"
    files = [CONFIG/"localization.yaml", CONFIG/f"control_{value('control')}.yaml",
             CONFIG/f"tasks/{value('task')}.yaml"]
    files += [Path(name).expanduser() for name in value("robot_config").split(",") if name]
    for name in files:
        if not name.is_file():
            raise FileNotFoundError(f"Configuration file not found: {name}")
    settings = {"use_sim_time": value("use_sim_time") == "true", "publish_debug": debug,
                "motor_model_file": str(CONFIG/"motor_model.yaml")}
    if value("speed"):
        settings["speed"] = float(value("speed"))
    if value("distance"):
        settings["course_length"] = float(value("distance"))
        settings["finish_overrun"] = 0.
    wanted = list(NODES)
    if value("task") == "task2":
        wanted.append(("amr_perception", "lane_occupancy"))
    if debug:
        wanted.append(("amr_perception", "obstacle_detection"))  # corridor markers for RViz
    return [Node(package=package, executable=name, name=name, output="screen",
                 parameters=[*map(str, files), settings | ({"publish_tf": True} if package == "amr_localization" else {})])
            for package, name in wanted]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", choices=["task1", "task2"]),
        DeclareLaunchArgument("control", default_value="speed_loop", choices=["speed_loop", "hybrid"]),
        DeclareLaunchArgument("robot_config", description="Robot parameter files, separated by commas"),
        DeclareLaunchArgument("speed", default_value="", description="Replaces the task speed in m/s"),
        DeclareLaunchArgument("distance", default_value="", description="Stop after this many metres (short tests)"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("debug", default_value="false", choices=["true", "false"],
                              description="Publish the camera overlay and LiDAR markers"),
        OpaqueFunction(function=nodes),
    ])
