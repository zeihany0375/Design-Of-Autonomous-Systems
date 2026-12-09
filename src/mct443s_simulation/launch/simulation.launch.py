"""Start Gazebo, spawn the car, and optionally visualize it in RViz."""

from os import getpid
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def robot_nodes(context, description_share):
    world = LaunchConfiguration("world").perform(context)
    # Both 10 m tracks are centered at the world origin.
    spawn_x, spawn_y, spawn_z = {
        "task1": ("-5", "0", "0.03"),
        "task2": ("-5", "-0.20", "0.07"),
    }.get(world, ("0", "0", "0.03"))
    config_paths = {
        name: str(Path(LaunchConfiguration(name).perform(context)).expanduser().resolve())
        for name in ("camera_config", "lidar_config", "imu_config")
    }
    robot = xacro.process_file(
        str(description_share / "urdf" / "simulation.urdf.xacro"),
        mappings=config_paths,
    ).toxml()
    spawn_car = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", world,
            "-string", robot,
            "-name", "auto_car",
            "-x", spawn_x, "-y", spawn_y, "-z", spawn_z, "-Y", "0",
        ],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": ParameterValue(robot, value_type=str),
            "use_sim_time": True,
            "publish_frequency": 50.0,
        }],
        output="screen",
    )
    sensor_measurements = Node(
        package="mct443s_simulation",
        executable="sensor_measurements",
        parameters=[{"lidar_config": config_paths["lidar_config"], "use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("bridge")),
        output="screen",
    )
    return [spawn_car, robot_state_publisher, sensor_measurements]


def generate_launch_description():
    package_share = Path(get_package_share_directory("mct443s_simulation"))
    description_share = Path(get_package_share_directory("mct443s_description"))
    partition = LaunchConfiguration("gz_partition")
    world = LaunchConfiguration("world")
    default_world_file = PathJoinSubstitution([str(package_share / "worlds"), [world, ".sdf"]])
    world_file = LaunchConfiguration("world_file")

    gazebo_server = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", world_file],
        name="gazebo_server",
        output="screen",
        on_exit=Shutdown(),
    )
    gazebo_gui = ExecuteProcess(
        cmd=["gz", "sim", "-g"],
        name="gazebo_gui",
        condition=UnlessCondition(LaunchConfiguration("headless")),
        output="screen",
        on_exit=Shutdown(),
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": str(package_share / "config" / "bridge.yaml")}],
        condition=IfCondition(LaunchConfiguration("bridge")),
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(package_share / "config" / "simulation.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "world", default_value="empty", choices=["empty", "task1", "task2"],
            description="Gazebo world to load.",
        ),
        DeclareLaunchArgument(
            "world_file", default_value=default_world_file,
            description="Optional SDF override for the selected world.",
        ),
        DeclareLaunchArgument(
            "camera_config", default_value=str(description_share / "config" / "camera.yaml"),
            description="YAML file containing the simulated camera settings.",
        ),
        DeclareLaunchArgument(
            "lidar_config", default_value=str(description_share / "config" / "lidar.yaml"),
            description="YAML file containing the simulated LD06 settings.",
        ),
        DeclareLaunchArgument(
            "imu_config", default_value=str(description_share / "config" / "imu.yaml"),
            description="YAML file containing the simulated BMI160 settings.",
        ),
        DeclareLaunchArgument(
            "headless", default_value="false", choices=["true", "false"],
            description="Start Gazebo without its graphical window.",
        ),
        DeclareLaunchArgument(
            "bridge", default_value="true", choices=["true", "false"],
            description="Start the Gazebo to ROS 2 topic bridge.",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="false", choices=["true", "false"],
            description="Open RViz with the robot model display.",
        ),
        DeclareLaunchArgument(
            "gz_partition",
            default_value=EnvironmentVariable(
                "GZ_PARTITION", default_value=f"mct443s_simulation_{getpid()}"
            ),
            description="Gazebo Transport partition shared by this launch's processes.",
        ),
        SetEnvironmentVariable("GZ_PARTITION", partition),
        LogInfo(msg=["Gazebo Transport partition: ", partition]),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(description_share.parent), prepend=True),
        gazebo_server,
        gazebo_gui,
        OpaqueFunction(function=robot_nodes, args=[description_share]),
        bridge,
        rviz,
    ])
