"""Start Gazebo, spawn the car, and optionally visualize it in RViz."""

import json
import math
from dataclasses import asdict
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

from mct443s_simulation.noise_config import load_profile, parse_seed


def robot_nodes(context, description_share, package_share):
    world = LaunchConfiguration("world").perform(context)
    # Both 10 m tracks are centered at the world origin.
    spawn_x, spawn_y, spawn_z = {
        "task1": ("-5", "0", "0.03"),
        "task2": ("-5", "-0.20", "0.07"),
    }.get(world, ("0", "0", "0.03"))
    spawn_y = str(float(spawn_y) + float(LaunchConfiguration("start_offset").perform(context)))
    spawn_yaw = str(math.radians(float(LaunchConfiguration("start_heading").perform(context))))
    config_paths = {
        name: str(Path(LaunchConfiguration(name).perform(context)).expanduser().resolve())
        for name in ("camera_config", "lidar_config", "imu_config")
    }
    compliance = float(LaunchConfiguration("slip_compliance").perform(context))
    if not math.isfinite(compliance) or compliance <= 0:
        raise ValueError("slip_compliance must be finite and positive")
    disturbed = LaunchConfiguration("condition").perform(context) == "disturbed"
    robot = xacro.process_file(
        str(description_share / "urdf" / "simulation.urdf.xacro"),
        mappings=dict(config_paths, low_traction=str(disturbed).lower(), slip_compliance=str(compliance),
                      motion_only=LaunchConfiguration("motion_only").perform(context)),
    ).toxml()
    overrides = LaunchConfiguration("sensor_noise_overrides").perform(context)
    noise = load_profile(
        package_share / "config" / "sensor_noise.yaml",
        LaunchConfiguration("sensor_noise_profile").perform(context),
        Path(overrides).expanduser().resolve() if overrides else None,
    )
    seed = parse_seed(LaunchConfiguration("sensor_noise_seed").perform(context))
    noise_parameters = {
        "sensor_noise": ParameterValue(json.dumps(asdict(noise)), value_type=str),
        "sensor_noise_seed": ParameterValue(str(seed), value_type=str),
        "use_sim_time": True,
    }
    spawn_car = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", world,
            "-string", robot,
            "-name", "auto_car",
            "-x", spawn_x, "-y", spawn_y, "-z", spawn_z, "-Y", spawn_yaw,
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
        parameters=[noise_parameters, {"lidar_config": config_paths["lidar_config"]}],
        condition=IfCondition(LaunchConfiguration("bridge")),
        output="screen",
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": str(package_share / "config" / "bridge.yaml")}],
        remappings=noise.bridge_remappings(),
        condition=IfCondition(LaunchConfiguration("bridge")),
        output="screen",
    )
    nodes = [spawn_car, robot_state_publisher, bridge, sensor_measurements]
    if noise.camera.active:
        nodes.append(Node(
            package="mct443s_simulation",
            executable="camera_measurements",
            parameters=[noise_parameters],
            condition=IfCondition(LaunchConfiguration("bridge")),
            output="screen",
        ))
    return nodes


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
        DeclareLaunchArgument("start_offset", default_value="0.0",
                              description="Metres to the left of the lane centre at the start."),
        DeclareLaunchArgument("start_heading", default_value="0.0",
                              description="Degrees turned to the left at the start."),
        DeclareLaunchArgument("motion_only", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("condition", default_value="reference", choices=["reference", "disturbed"]),
        DeclareLaunchArgument("slip_compliance", default_value="2.0",
                              description="Dimensionless wheel slip compliance in disturbed mode only."),
        DeclareLaunchArgument(
            "sensor_noise_profile", default_value="baseline", choices=["baseline", "nominal", "stress"],
            description="Simulation measurement noise profile.",
        ),
        DeclareLaunchArgument(
            "sensor_noise_seed", default_value="443",
            description="Nonnegative integer seed for simulated sensor noise.",
        ),
        DeclareLaunchArgument(
            "sensor_noise_overrides", default_value="",
            description="Optional YAML file with partial overrides for the sensor noise profile.",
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
        OpaqueFunction(function=robot_nodes, args=[description_share, package_share]),
        rviz,
    ])
