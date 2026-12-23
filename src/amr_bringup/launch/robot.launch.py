"""Start the real robot: camera, LiDAR, ESP32 and the autonomy nodes.

  ros2 launch amr_bringup robot.launch.py task:=task1
  ros2 launch amr_bringup robot.launch.py task:=task1 speed:=0.15 distance:=0.6   # short first test
  ros2 launch amr_bringup robot.launch.py task:=task2 control:=hybrid
  ros2 service call /start std_srvs/srv/Trigger      # after 2 s standing still

Every run is recorded in ~/.ros/mct443s/drives (about 15 MB per minute, no pictures). record:=false turns it off.
Before the first drive, use `ros2 run amr_hardware check_wheels` with the wheels off the ground.
"""

from datetime import datetime
import fcntl
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from amr_bringup.robot_parameters import parameters
from amr_hardware.calibration import load_info
from amr_hardware.geometry import FRAMES, default_file, load_geometry, sensor_pose, transform_arguments

BRINGUP = Path(get_package_share_directory("amr_bringup"))
HARDWARE = Path(get_package_share_directory("amr_hardware"))
RECORDED = ["/track_state", "/task_state", "/path_reference", "/lane_info", "/lane_occupancy", "/odom", "/imu/data",
            "/joint_states", "/cmd_vel", "/wheel_command", "/motor_voltage", "/scan", "/diagnostics", "/rosout", "/tf", "/tf_static"]


def only_one(name="~/.ros/mct443s/launch.lock"):
    """Two launches would share the camera and the ESP32, and disturb a drive. Linux frees the lock when this one ends."""
    path = Path(name).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    lock = path.open("w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        lock.close()
        raise RuntimeError("THE ROBOT IS ALREADY RUNNING in another window. Press Ctrl+C there, then launch again.") from None
    return lock


def include(path, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def recorder(task):
    folder = Path("~/.ros/mct443s/drives").expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    return ExecuteProcess(cmd=["ros2", "bag", "record", "-o", str(folder/f"{datetime.now():%Y%m%d_%H%M%S}_{task}"),
                               "--topics", *RECORDED], output="log")


def robot(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    context.extend_globals({"robot_lock": only_one()})  # keeps the lock for as long as the launch runs
    # These checks stop the launch before any node starts if something is not measured.
    geometry = load_geometry(value("geometry"), drive=True)
    calibration = Path(value("calibration")).expanduser()
    if not calibration.is_file():
        raise FileNotFoundError(f"Camera calibration not found: {calibration}. Run calibrate_vision first.")
    camera = HARDWARE/"config/camera.yaml"
    size = yaml.safe_load(camera.read_text())["vision_camera"]["ros__parameters"]
    load_info(calibration, (size["width"], size["height"]))

    generated = Path(tempfile.mkdtemp(prefix="amr-"))/"dimensions.yaml"
    generated.write_text(yaml.safe_dump(parameters(geometry)))
    files = [HARDWARE/"config/lane_detection.yaml", BRINGUP/"config/robot/robot.yaml", generated]
    return ([recorder(value("task"))] if value("record") == "true" else [])+[
        include(HARDWARE/"launch/lidar_bench.launch.py", geometry=value("geometry")),
        include(HARDWARE/"launch/imu_bench.launch.py", geometry=value("geometry")),
        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_mount",
             arguments=transform_arguments(sensor_pose(geometry, "camera"), FRAMES["camera"])),
        Node(package="amr_hardware", executable="vision_camera", output="screen",
             parameters=[str(camera), {"calibration_file": str(calibration)}],
             on_exit=Shutdown(reason="Camera exited")),
        include(BRINGUP/"launch/autonomy.launch.py", task=value("task"), control=value("control"),
                speed=value("speed"), distance=value("distance"), tune=value("tune"),
                full_power=value("full_power"), debug=value("debug"), robot_config=",".join(map(str, files))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", choices=["task1", "task2"]),
        DeclareLaunchArgument("control", default_value="speed_loop", choices=["speed_loop", "hybrid"]),
        DeclareLaunchArgument("speed", default_value=""),
        DeclareLaunchArgument("distance", default_value="", description="Stop after this many metres (short tests)"),
        DeclareLaunchArgument("tune", default_value="", description="Controller settings, such as lookahead_time=0.1"),
        DeclareLaunchArgument("full_power", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("debug", default_value="false"),
        DeclareLaunchArgument("record", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("geometry", default_value=str(default_file())),
        DeclareLaunchArgument("calibration", default_value="~/.ros/mct443s/imx219.yaml"),
        OpaqueFunction(function=robot),
    ])
