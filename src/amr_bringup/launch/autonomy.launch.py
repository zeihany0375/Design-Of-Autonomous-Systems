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


LIMITS = {"max_acceleration", "max_braking", "max_turn_rate", "max_wheel_speed", "max_lateral_acceleration",
          "actuation_delay", "max_speed_lead", "lag_time", "top_speed_share"}
TUNABLE = {"speed_loop": LIMITS | {"base_lookahead", "lookahead_time", "max_lookahead"},
           "hybrid": LIMITS | {"allowed_e_y", "allowed_e_psi_deg", "allowed_turn_rate"}}
LANE_CHANGE = {"change_length", "trigger_clearance", "target_clear_distance"}  # tunable in Task 2


def split_tune(task, tune):
    """The lane change settings go to the planner, everything else to the controller."""
    items = [item for item in tune.replace(" ", "").split(",") if item]
    planner = {k: float(v) for k, _, v in (item.partition("=") for item in items) if task == "task2" and k in LANE_CHANGE}
    return planner, ",".join(item for item in items if item.partition("=")[0] not in planner)


def controller_settings(control, tune, full_power):
    """"a=1,b=2" as parameters. A wrong name is an error, because ROS would silently ignore it."""
    settings = {"max_speed_lead": 100.} if full_power else {}
    for item in filter(None, tune.replace(" ", "").split(",")):
        name, _, number = item.partition("=")
        if name not in TUNABLE[control]:
            raise ValueError(f"tune: {name} is not a setting of {control}. Use: {', '.join(sorted(TUNABLE[control]))}")
        settings[name] = float(number)
    return settings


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
    lane_change, tune = split_tune(value("task"), value("tune"))
    extra = {"amr_planning": lane_change, "amr_localization": {"publish_tf": True},
             "amr_control": controller_settings(value("control"), tune, value("full_power") == "true")}
    return [Node(package=package, executable=name, name=name, output="screen",
                 parameters=[*map(str, files), settings | extra.get(package, {})])
            for package, name in wanted]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", choices=["task1", "task2"]),
        DeclareLaunchArgument("control", default_value="speed_loop", choices=["speed_loop", "hybrid"]),
        DeclareLaunchArgument("robot_config", description="Robot parameter files, separated by commas"),
        DeclareLaunchArgument("speed", default_value="", description="Replaces the task speed in m/s"),
        DeclareLaunchArgument("distance", default_value="", description="Stop after this many metres (short tests)"),
        DeclareLaunchArgument("tune", default_value="",
                              description="Controller settings for this run, such as base_lookahead=0.2,lookahead_time=0.1"),
        DeclareLaunchArgument("full_power", default_value="false", choices=["true", "false"],
                              description="Do not keep any motor power back for steering"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("debug", default_value="false", choices=["true", "false"],
                              description="Publish the camera overlay and LiDAR markers"),
        OpaqueFunction(function=nodes),
    ])
