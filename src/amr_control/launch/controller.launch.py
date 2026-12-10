"""Start the WP04 path_tracking_controller with its 3 YAML files (robot_params, lqr_gains, controller).

Usage:  ros2 launch amr_control controller.launch.py task:=2 use_sim_time:=false
Arguments: task (1 | 2), use_sim_time, config_dir (folder with the YAML files),
           encoder_wheel_radius [m] (-1 = controller.yaml), auto_run (true | false | '' = controller.yaml).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = str(Path(get_package_share_directory("amr_control")) / "config")
    args = [
        DeclareLaunchArgument("task", default_value="1", description="Course task: 1 or 2."),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use the Gazebo clock."),
        DeclareLaunchArgument("config_dir", default_value=config, description="Folder with the 3 YAML files."),
        DeclareLaunchArgument("encoder_wheel_radius", default_value="-1.0", description="Override [m]; -1 = YAML."),
        DeclareLaunchArgument("auto_run", default_value="", description="true: start without /task/state."),
    ]
    controller = Node(
        package="amr_control",
        executable="path_tracking_controller",
        name="path_tracking_controller",
        output="screen",
        parameters=[{
            "config_dir": LaunchConfiguration("config_dir"),
            "task": ParameterValue(LaunchConfiguration("task"), value_type=int),
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            "encoder_wheel_radius": ParameterValue(LaunchConfiguration("encoder_wheel_radius"), value_type=float),
            "auto_run": ParameterValue(LaunchConfiguration("auto_run"), value_type=str),
        }],
    )
    return LaunchDescription(args + [controller])
