"""Gazebo run of one course task with controller C1 (SIMULATION ONLY helpers are labelled).

Usage:  ros2 launch amr_control sim_task.launch.py task:=2 cam_delay:=0.05 headless:=true record:=true

Starts: Gazebo Harmonic with the team world (mct443s_simulation/worlds/task<N>.sdf), the team robot
wrapped by sim/urdf/amr_gz.urdf.xacro (adds ground truth), the team bridge + WP04 bridge, the team
sensor_measurements node (/imu/data, /scan), and the WP04 nodes:
  motor_emulator (sim only)     voltage -> motor dynamics -> /cmd_vel
  fake_lane_sensor (sim only)   /lane/pose from ground truth, delayed (lane_source:=fake)
  task2_ref_stub (test stub)    path segments + RUN; Task 2 lane changes from /scan
  path_tracking_controller      the controller itself (controller.launch.py)
Arguments: task (1|2), cam_delay [s], lane_source (fake | wp01: WP01 publishes /lane/pose),
           headless, record (ros2 bag to bag_dir), bag_dir, encoder_wheel_radius [m].
"""

from os import getpid
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SPAWN = {"1": ("-5", "0", "0.03"), "2": ("-5", "-0.20", "0.07")}  # team launch spawn poses (start line)


def task_nodes(context):
    task = LaunchConfiguration("task").perform(context)
    own = Path(get_package_share_directory("amr_control"))
    sim = Path(get_package_share_directory("mct443s_simulation"))
    description = Path(get_package_share_directory("mct443s_description"))
    robot = xacro.process_file(str(own / "sim" / "urdf" / "amr_gz.urdf.xacro")).toxml()
    x, y, z = SPAWN[task]
    use_sim_time = {"use_sim_time": True}
    gazebo = ExecuteProcess(cmd=["gz", "sim", "-s", "-r", str(sim / "worlds" / f"task{task}.sdf")],
                            output="screen", on_exit=Shutdown())
    gui = ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen",
                         condition=UnlessCondition(LaunchConfiguration("headless")))
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", f"task{task}", "-string", robot, "-name", "auto_car",
                            "-x", x, "-y", y, "-z", z, "-Y", "0"])
    state_publisher = Node(package="robot_state_publisher", executable="robot_state_publisher",
                           parameters=[{"robot_description": ParameterValue(robot, value_type=str), **use_sim_time}])
    bridges = [Node(package="ros_gz_bridge", executable="parameter_bridge", name=name, output="screen",
                    parameters=[{"config_file": str(file)}])
               for name, file in (("team_bridge", sim / "config" / "bridge.yaml"),
                                  ("wp04_bridge", own / "sim" / "bridge.yaml"))]
    # prefix python3: on a Windows checkout (core.autocrlf) the team script's shebang ends in \r.
    sensors = Node(package="mct443s_simulation", executable="sensor_measurements", output="screen", prefix="python3",
                   parameters=[{"lidar_config": str(description / "config" / "lidar.yaml"), **use_sim_time}])
    emulator = Node(package="amr_control", executable="motor_emulator", output="screen", parameters=[use_sim_time])
    lane = Node(package="amr_control", executable="fake_lane_sensor", output="screen",
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration("lane_source"), "' == 'fake'"])),
                parameters=[{"task": int(task),
                             "cam_delay": ParameterValue(LaunchConfiguration("cam_delay"), value_type=float),
                             **use_sim_time}])
    stub = Node(package="amr_control", executable="task2_ref_stub", output="screen",
                parameters=[{"task": int(task), **use_sim_time}])
    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(own / "launch" / "controller.launch.py")),
        launch_arguments={"task": task, "use_sim_time": "true",
                          "encoder_wheel_radius": LaunchConfiguration("encoder_wheel_radius")}.items())
    record = ExecuteProcess(
        cmd=["ros2", "bag", "record", "--use-sim-time", "-o", LaunchConfiguration("bag_dir"), "/control/debug", "/control/diagnostics",
             "/motor/cmd_voltage", "/motor/cmd_duty", "/sim/ground_truth", "/sim/motor_currents", "/lane/pose",
             "/planning/path_segments", "/task/state", "/joint_states", "/imu/data"],
        output="screen", condition=IfCondition(LaunchConfiguration("record")))
    return [gazebo, gui, spawn, state_publisher, *bridges, sensors, emulator, lane, stub, controller, record]


def generate_launch_description():
    description = Path(get_package_share_directory("mct443s_description"))
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="1", choices=["1", "2"], description="Course task."),
        DeclareLaunchArgument("cam_delay", default_value="0.05", description="Fake camera delay [s]."),
        DeclareLaunchArgument("lane_source", default_value="fake", choices=["fake", "wp01"],
                              description="fake: WP04 fake_lane_sensor; wp01: WP01 detector publishes /lane/pose."),
        DeclareLaunchArgument("headless", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("record", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("bag_dir", default_value="wp04_run", description="ros2 bag output folder."),
        DeclareLaunchArgument("encoder_wheel_radius", default_value="0.034",
                              description="Encoder radius [m]; the team Gazebo DiffDrive uses 0.034 m."),
        SetEnvironmentVariable("GZ_PARTITION", f"wp04_{getpid()}"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(description.parent), prepend=True),
        OpaqueFunction(function=task_nodes),
    ])
