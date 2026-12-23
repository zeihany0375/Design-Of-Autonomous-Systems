#!/usr/bin/env python3
"""Drive a course in Gazebo with the same autonomy nodes as the real robot."""

import argparse
from math import isfinite
import os
from pathlib import Path
import shutil
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from xml.etree import ElementTree

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from amr_msgs.msg import TaskState
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger
import yaml

from mct443s_simulation.noise_config import load_profile, parse_seed


COURSES = ("task1", "task2")


# Grey gaps between floor tiles. One ran along the lane, 0.11 m right of its centre, on the lab floor.
# The tile size is an estimate.
TILE, GAP, GAP_FROM_LANE = 0.60, 0.004, -0.11


class RosParameterDumper(yaml.SafeDumper):
    """Preserve strings such as 'inf' in ROS parameter files."""


RosParameterDumper.add_representer(
    str, lambda dumper, value: dumper.represent_scalar("tag:yaml.org,2002:str", value, style='"')
)


def tile_gaps(course):
    """Thin grey lines on the 12 x 3 m floor, below the tape. They have no collision shape."""
    lane_y, floor_z = {"task1": (0., 0.), "task2": (-0.20, 0.04)}[course]
    model = ElementTree.Element("model", name="floor_tile_gaps")
    ElementTree.SubElement(model, "static").text = "true"
    link = ElementTree.SubElement(model, "link", name="gaps")
    along = [lane_y + GAP_FROM_LANE + TILE * k for k in range(-2, 3)]
    across = [TILE * k for k in range(-9, 10)]
    lines = [(0., y, 12., GAP) for y in along] + [(x, 0., GAP, 3.) for x in across]
    for number, (x, y, length, width) in enumerate(lines):
        visual = ElementTree.SubElement(link, "visual", name=f"gap_{number}")
        ElementTree.SubElement(visual, "pose").text = f"{x:.4f} {y:.4f} {floor_z + 0.00005} 0 0 0"
        box = ElementTree.SubElement(ElementTree.SubElement(visual, "geometry"), "box")
        ElementTree.SubElement(box, "size").text = f"{length} {width} 0.0001"
        material = ElementTree.SubElement(visual, "material")
        for kind in ("ambient", "diffuse"):
            ElementTree.SubElement(material, kind).text = "0.45 0.45 0.45 1"
        ElementTree.SubElement(material, "specular").text = "0 0 0 1"
    return model


class CourseLaunch(Node):
    def __init__(self, workspace, course):
        super().__init__("simulation_course_startup")
        self.workspace = workspace
        self.course = course
        self.children = {}
        self.clock = 0.0
        self.clock_rolled_back = False
        self.with_tools = False
        self.task = None
        self.sensor_samples = set()
        self.continuity_lost = False
        self.estimator_ready = False
        self.estimator_status = "No diagnostics received."
        self.description = Path(get_package_share_directory("mct443s_description"))
        self.simulation = Path(get_package_share_directory("mct443s_simulation"))
        self.partition = f"mct443s_course_{os.getpid()}"
        self.environment = dict(os.environ, GZ_PARTITION=self.partition)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", lambda _: self.sensor_samples.add("imu"), qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states",
                                 lambda _: self.sensor_samples.add("joint_states"), qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics,
                                 qos_profile_sensor_data)
        self.create_subscription(TaskState, "/task_state", self.on_task, 10)

    def on_clock(self, message):
        now = message.clock.sec + message.clock.nanosec * 1e-9
        if now < self.clock:
            self.clock_rolled_back = True
        self.clock = now

    def on_task(self, message):
        self.task = message

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name == "state_estimation":
                values = {entry.key: entry.value for entry in status.values}
                if status.message == "INVALID" and int(values.get("discontinuities", "0")) > 0:
                    self.continuity_lost = True
                self.estimator_ready = status.message == "VALID" and values.get("full_pose_valid") == "true"
                self.estimator_status = f"{status.message} {values.get('reason', '')}".strip()
                return

    def start(self, name, *command, environment=None):
        child = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True,
                                 env=self.environment if environment is None else environment)
        self.children[name] = child
        return child

    def wait_for(self, ready, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check_children()
            if ready():
                return
            rclpy.spin_once(self, timeout_sec=0.10)
        raise RuntimeError(f"{message} {self.estimator_status}")

    def check_children(self):
        if self.clock_rolled_back:
            raise RuntimeError("Gazebo time reset during a course. Start a new course to restore sensors.")
        if self.continuity_lost:
            raise RuntimeError("The wheel and gyro estimate was interrupted. Restart the full course in a fresh session. "
                               "Close optional viewers if the host is overloaded.")
        for name, child in self.children.items():
            if name in ("RViz", "RQT"):
                continue
            if child.poll() is not None:
                raise RuntimeError(f"{name} exited with code {child.returncode}.")

    def validate_graph(self):
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.10)
        for topic in ("/clock", "/odom", "/cmd_vel"):
            if self.get_publishers_info_by_topic(topic):
                raise RuntimeError(f"{topic} is already in use. Stop the existing course or use another ROS domain.")

    def autonomy_ready(self):
        return all(
            any(endpoint.node_name == name
                for endpoint in self.get_subscriptions_info_by_topic(topic))
            for topic, name in (
                ("/camera/image_raw", "lane_detection"),
                *([("/scan", "lane_occupancy")] if self.course == "task2" else []),
                ("/imu/data", "state_estimation"),
                ("/joint_states", "state_estimation"),
            )
        )

    def robot_config(self, args):
        settings = yaml.safe_load((self.simulation / "config/gazebo_robot.yaml").read_text())
        self.settings = settings
        self.noise = load_profile(self.simulation / "config/sensor_noise.yaml",
                                  args.sensor_noise_profile, args.sensor_noise_overrides or None)
        parse_seed(args.sensor_noise_seed)
        estimator = settings["/**/state_estimation"]["ros__parameters"]
        estimator["ticks"] = self.noise.encoder.counts_per_revolution
        coefficient = getattr(args, "motion_noise_per_m", None)
        if coefficient is not None:
            if not isfinite(coefficient) or coefficient < 0:
                raise ValueError("Motion noise coefficient must be finite and nonnegative.")
            estimator["motion_noise_per_m"] = coefficient
        temporary_config = self.workspace / "robot.yaml"
        temporary_config.write_text(yaml.dump(settings, Dumper=RosParameterDumper, sort_keys=False))
        return temporary_config

    def add_camera_delay(self, args):
        layer = yaml.safe_load(Path(args.sensor_noise_overrides).read_text()) if args.sensor_noise_overrides else {}
        layer.setdefault("camera", {})["delivery_delay_s"] = args.camera_delay
        path = self.workspace / "noise_overrides.yaml"
        path.write_text(yaml.safe_dump(layer))
        return str(path)

    def world_file(self, scene_broadcaster):
        source = self.simulation / "worlds" / f"{self.course}.sdf"
        shift = getattr(self, "obstacle_shift", None)
        tiles = getattr(self, "tiles", False)
        if scene_broadcaster is None and not self.with_tools and not shift and not tiles:
            return source
        world = ElementTree.parse(source)
        broadcaster = world.find("./world/plugin[@filename='gz-sim-scene-broadcaster-system']")
        if broadcaster is None:
            raise RuntimeError(f"{source.name} does not declare the SceneBroadcaster plugin.")
        if scene_broadcaster is not None:
            broadcaster.set("filename", str(scene_broadcaster))
        if self.with_tools:
            # Give rendering and DDS extra wall time without changing dt or sensor rates.
            world.find("./world/physics/real_time_factor").text = "0.35"
        if shift:
            boxes = [model for model in world.findall("./world/model") if "obstacle" in model.get("name")]
            if len(boxes) != len(shift):
                raise ValueError(f"{source.name} has {len(boxes)} obstacles, but {len(shift)} shifts were given.")
            for model, distance in zip(boxes, shift):
                pose = model.find("pose").text.split()
                model.find("pose").text = " ".join([str(float(pose[0]) + distance), *pose[1:]])
        if tiles:
            world.find("./world").append(tile_gaps(self.course))
        temporary_world = self.workspace / source.name
        world.write(temporary_world, encoding="utf-8", xml_declaration=True)
        return temporary_world

    def start_viewer(self):
        environment = self.environment.copy()
        resources = filter(None, (str(self.description.parent), environment.get("GZ_SIM_RESOURCE_PATH")))
        environment["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(resources)
        if Path("/mnt/wslg").is_dir():
            environment.setdefault("QT_QPA_PLATFORM", "xcb")
            if "GALLIUM_DRIVER" not in environment and Path("/dev/dxg").exists() and shutil.which("glxinfo"):
                probe = subprocess.run(["glxinfo", "-B"], env=dict(environment, GALLIUM_DRIVER="d3d12"),
                                       capture_output=True, text=True, timeout=8)
                if probe.returncode == 0 and "Accelerated: yes" in probe.stdout and "D3D12 (" in probe.stdout:
                    environment["GALLIUM_DRIVER"] = "d3d12"
        self.start("Gazebo window", "gz", "sim", "-g", environment=environment)

    def start_tools(self):
        # Both are observation-only. Closing either leaves the controller running.
        env = dict(self.environment, QT_QPA_PLATFORM="xcb", LP_NUM_THREADS="2")
        self.start("RViz", "rviz2", "-d", str(self.simulation / "config/course.rviz"),
                   "--ros-args", "-p", "use_sim_time:=true", environment=env)
        self.start("RQT", "ros2", "run", "rqt_graph", "rqt_graph", environment=env)
        print("Optional RViz and RQT started. Refresh RQT after the controller joins.", flush=True)

    def bringup(self, args):
        self.validate_graph()
        get_package_share_directory("amr_bringup")  # fails early if the workspace is not built
        self.with_tools = getattr(args, "with_tools", False)
        if getattr(args, "camera_delay", 0.):
            args.sensor_noise_overrides = self.add_camera_delay(args)
        config = self.robot_config(args)
        self.tiles = getattr(args, "tiles", False)
        self.obstacle_shift = getattr(args, "obstacle_shift", None)
        world_file = self.world_file(args.scene_broadcaster)
        if args.scene_broadcaster is not None:
            print(f"Gazebo scene plugin override: {args.scene_broadcaster}", flush=True)
        camera = self.description / "config/camera_mono.yaml"

        self.start("autonomy", "ros2", "launch", "amr_bringup", "autonomy.launch.py",
                   f"task:={self.course}", f"control:={getattr(args, 'control', 'speed_loop')}",
                   f"robot_config:={config}", "use_sim_time:=true",
                   f"debug:={str(self.with_tools).lower()}",
                   *([f"speed:={float(args.speed)}"] if getattr(args, "speed", None) else []))
        self.wait_for(self.autonomy_ready, 25, "The autonomy nodes did not appear.")
        if self.with_tools:
            self.start_tools()
        self.start("Gazebo server", "ros2", "launch", "mct443s_simulation", "simulation.launch.py",
                   f"world:={self.course}", f"world_file:={world_file}", f"camera_config:={camera}",
                   "headless:=true", f"sensor_noise_profile:={args.sensor_noise_profile}",
                   f"sensor_noise_seed:={args.sensor_noise_seed}",
                   f"motion_only:={str(getattr(args, 'motion_only', False)).lower()}",
                   f"start_offset:={getattr(args, 'start_offset', 0.)}",
                   f"start_heading:={getattr(args, 'start_heading', 0.)}",
                   f"condition:={args.condition}", f"slip_compliance:={args.slip_compliance}",
                   *([f"sensor_noise_overrides:={args.sensor_noise_overrides}"]
                     if args.sensor_noise_overrides else []))
        self.wait_for(lambda: self.clock >= 0.5, 50, "Gazebo simulation time did not start.")
        if not args.headless:
            self.start_viewer()
        print(f"Gazebo Transport partition is {self.partition}. Calibrating the estimator.", flush=True)

    def calibrate(self):
        self.wait_for(lambda: len(self.sensor_samples) == 2 and self.estimator_ready, 50,
                      "The estimator did not reach a valid pose.")

    def run(self, args):
        self.bringup(args)
        self.calibrate()
        self.drive_course(args)

    def press_start(self):
        """Ask the task manager to start, and repeat until it has a valid position."""
        client = self.create_client(Trigger, "/start")
        answer = [None]
        deadline = self.clock + 15.0

        def started():
            if self.clock > deadline:
                raise RuntimeError(f"The task manager refused to start: {answer[0]}")
            if not client.service_is_ready():
                return False
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
            if not future.done():
                return False
            answer[0] = future.result().message
            return future.result().success or answer[0] == "already started"

        self.wait_for(started, 120, "The task manager did not start.")
        self.started_at = self.clock

    def drive_course(self, args):
        self.press_start()
        while self.task is None or self.task.state != TaskState.FINISHED:
            self.check_children()
            if self.clock - self.started_at > args.time_limit:
                state = self.task.reason if self.task else "no task state"
                raise RuntimeError(f"Not finished after {args.time_limit:.0f} s. {state}")
            rclpy.spin_once(self, timeout_sec=0.10)
        self.finished_at = self.clock
        print(f"{self.course} finished in {self.finished_at - self.started_at:.1f} s of simulation time after "
              f"{self.task.distance_m:.2f} m, with {self.task.lane_changes} lane changes.", flush=True)
        if args.exit_on_finish:
            return
        print("Press Ctrl+C to shut down.", flush=True)
        while self.children["Gazebo server"].poll() is None:
            viewer = self.children.get("Gazebo window")
            if viewer is not None and viewer.poll() is not None:
                return
            time.sleep(0.2)

    def close(self):
        for child in reversed(self.children.values()):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    pass
            # Each child was started in an isolated session. A ROS launch
            # leader can exit while its Gazebo server still holds that group.
            try:
                os.killpg(child.pid, signal.SIGTERM)
            except ProcessLookupError:
                continue
            deadline = time.monotonic() + 2.
            while time.monotonic() < deadline:
                child.poll()
                try:
                    os.killpg(child.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(.05)
            else:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            child.wait(timeout=5)
        self.destroy_node()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("course", choices=COURSES)
    parser.add_argument("--control", choices=("speed_loop", "hybrid"), default="speed_loop",
                        help="speed_loop is pure pursuit. hybrid is LQR with motor voltage feedforward.")
    parser.add_argument("--obstacle-shift", type=float, nargs=2, metavar=("FIRST", "SECOND"),
                        help="Move the two Task 2 boxes along the track by these distances in metres.")
    parser.add_argument("--tiles", action="store_true", help="Add grey gaps between floor tiles.")
    parser.add_argument("--start-offset", type=float, default=0., help="Start this far left of the lane centre, in metres.")
    parser.add_argument("--start-heading", type=float, default=0., help="Start turned left by this many degrees.")
    parser.add_argument("--camera-delay", type=float, default=0., help="Deliver pictures this late, in seconds.")
    parser.add_argument("--time-limit", type=float, default=150.0, help="Simulated seconds before giving up.")
    parser.add_argument("--condition", choices=("reference", "disturbed"), default="reference")
    parser.add_argument("--slip-compliance", type=float, default=2.0)
    parser.add_argument("--exit-on-finish", action="store_true")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--with-tools", action="store_true",
                         help="Open RViz and RQT before calibration and cap real-time factor at 0.35.")
    display.add_argument("--headless", action="store_true", help="Run without opening a Gazebo window.")
    parser.add_argument("--motion-noise-per-m", type=float,
                        help="Override the simulation motion variance coefficient k in metres.")
    parser.add_argument("--speed", type=float, help="Replaces the task speed in m/s.")
    parser.add_argument("--sensor-noise-profile", choices=("baseline", "nominal", "stress"),
                        default="baseline", help="Simulation measurement noise profile.")
    parser.add_argument("--sensor-noise-seed", default="443", help="Nonnegative integer noise seed.")
    parser.add_argument("--sensor-noise-overrides", type=Path, help="YAML file with sensor noise overrides.")
    parser.add_argument(
        "--scene-broadcaster", type=Path, default=os.getenv("MCT443S_SCENE_BROADCASTER"),
        help="Path to a compatible scene plugin. Defaults to MCT443S_SCENE_BROADCASTER.",
    )
    args = parser.parse_args(argv)
    args.sensor_noise_overrides = (
        str(args.sensor_noise_overrides.expanduser().resolve()) if args.sensor_noise_overrides else ""
    )
    if args.speed is not None and not 0.05 <= args.speed <= 1.5:
        parser.error("Speed must be 0.05 to 1.5 m/s.")
    if not (abs(args.start_offset) <= 0.10 and abs(args.start_heading) <= 15.):
        parser.error("Start at most 0.10 m and 15 degrees away from the lane centre.")
    if not 0. <= args.camera_delay <= 1.:
        parser.error("Camera delay must be 0 to 1 s.")
    if args.obstacle_shift and args.course != "task2":
        parser.error("Only Task 2 has obstacles.")
    if args.scene_broadcaster is not None:
        args.scene_broadcaster = args.scene_broadcaster.expanduser().resolve()
        if not args.scene_broadcaster.is_file():
            parser.error(f"SceneBroadcaster plugin does not exist at {args.scene_broadcaster}.")
    return args


def interrupt(*_):
    raise KeyboardInterrupt


def main():
    args = parse_args()
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        with TemporaryDirectory(prefix="mct443s-course-") as workspace:
            runtime = CourseLaunch(Path(workspace), args.course)
            try:
                runtime.run(args)
            finally:
                runtime.close()
    except KeyboardInterrupt:
        return 0
    except (ValueError, RuntimeError, PackageNotFoundError, OSError, subprocess.SubprocessError) as error:
        print(f"Course launch failed. {error}", flush=True)
        return 1
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
