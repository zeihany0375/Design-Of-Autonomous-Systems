#!/usr/bin/env python3
"""Start a live Gazebo course with the reviewed navigation and test controller."""

import argparse
import os
from pathlib import Path
import shutil
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from xml.etree import ElementTree

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
import yaml


COURSE_SPEEDS = {"task1": 0.18, "task2": 0.22}


class RosParameterDumper(yaml.SafeDumper):
    """Preserve strings such as 'inf' in ROS parameter files."""


RosParameterDumper.add_representer(
    str, lambda dumper, value: dumper.represent_scalar("tag:yaml.org,2002:str", value, style='"')
)


class CourseLaunch(Node):
    def __init__(self, workspace, course):
        super().__init__("simulation_course_startup")
        self.workspace = workspace
        self.course = course
        self.children = {}
        self.clock = 0.0
        self.sensor_samples = set()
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
        self.create_subscription(DiagnosticArray, "/perception/diagnostics", self.on_diagnostics,
                                 qos_profile_sensor_data)

    def on_clock(self, message):
        self.clock = message.clock.sec + message.clock.nanosec * 1e-9

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name == "B4 state estimation":
                values = {entry.key: entry.value for entry in status.values}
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
        for name, child in self.children.items():
            if child.poll() is not None:
                raise RuntimeError(f"{name} exited with code {child.returncode}.")

    def validate_graph(self):
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.10)
        for topic in ("/clock", "/odom", "/cmd_vel"):
            if self.get_publishers_info_by_topic(topic):
                raise RuntimeError(f"{topic} is already in use. Stop the existing course or use another ROS domain.")

    def perception_subscribers_present(self):
        return all(
            any(endpoint.node_namespace == "/perception" and endpoint.node_name == name
                for endpoint in self.get_subscriptions_info_by_topic(topic))
            for topic, name in (
                ("/camera/image_raw", "lane_detection"),
                ("/scan", "obstacle_detection"),
                ("/imu/data", "state_estimation"),
                ("/joint_states", "state_estimation"),
            )
        )

    def perception_config(self):
        profile = self.simulation / "config/gazebo_perception.yaml"
        if self.course == "task2":
            return profile
        settings = yaml.safe_load(profile.read_text())
        settings["/**/lane_detection"]["ros__parameters"]["threshold"] = 65
        temporary_config = self.workspace / "perception.yaml"
        temporary_config.write_text(yaml.dump(settings, Dumper=RosParameterDumper, sort_keys=False))
        return temporary_config

    def world_file(self, scene_broadcaster):
        source = self.simulation / "worlds" / f"{self.course}.sdf"
        if scene_broadcaster is None:
            return source
        world = ElementTree.parse(source)
        broadcaster = world.find("./world/plugin[@filename='gz-sim-scene-broadcaster-system']")
        if broadcaster is None:
            raise RuntimeError(f"{source.name} does not declare the SceneBroadcaster plugin.")
        broadcaster.set("filename", str(scene_broadcaster))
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

    def run(self, args):
        self.validate_graph()
        navigation = Path(get_package_share_directory("mct443s_navigation"))
        if not (navigation / "launch/perception_estimation.launch.py").is_file():
            raise RuntimeError("Build the reviewed perception package from the handover workspace.")
        config = self.perception_config()
        world_file = self.world_file(args.scene_broadcaster)
        if args.scene_broadcaster is not None:
            print(f"Gazebo scene plugin override: {args.scene_broadcaster}", flush=True)
        camera = self.description / "config/camera_mono.yaml"

        self.start("perception", "ros2", "launch", "mct443s_navigation", "perception_estimation.launch.py",
                   f"config_file:={config}", "base_frame:=base_footprint", "odom_topic:=/odom",
                   "publish_odom_tf:=true", "lane_info_topic:=/perception/dev/lane_info",
                   "obstacle_info_topic:=/perception/dev/obstacle_info")
        self.wait_for(self.perception_subscribers_present, 25, "Perception sensor subscribers did not appear.")
        self.start("Gazebo server", "ros2", "launch", "mct443s_simulation", "simulation.launch.py",
                   f"world:={self.course}", f"world_file:={world_file}", f"camera_config:={camera}",
                   "headless:=true", f"sensor_noise_profile:={args.sensor_noise_profile}",
                   f"sensor_noise_seed:={args.sensor_noise_seed}",
                   f"sensor_noise_overrides:={args.sensor_noise_overrides}")
        self.wait_for(lambda: self.clock >= 0.5, 50, "Gazebo simulation time did not start.")
        if not args.headless:
            self.start_viewer()
        print(f"Gazebo Transport partition is {self.partition}. Calibrating the estimator.", flush=True)
        self.wait_for(lambda: len(self.sensor_samples) == 2 and self.estimator_ready, 50,
                      "The estimator did not reach a valid pose.")

        command = ["ros2", "run", "mct443s_simulation", f"{self.course}_lane_test.py", "--speed", str(args.speed)]
        if self.course == "task1":
            command.extend(("--distance", "10.0"))
        controller = self.start("controller", *command)
        while controller.poll() is None:
            self.check_children()
            time.sleep(0.15)
        if controller.returncode:
            raise RuntimeError(f"Controller exited with code {controller.returncode}.")
        print(f"{self.course} controller finished. Press Ctrl+C to shut down.", flush=True)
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
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=5)
        self.destroy_node()


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("course", choices=COURSE_SPEEDS)
    parser.add_argument("--headless", action="store_true", help="Run without opening a Gazebo window.")
    parser.add_argument("--speed", type=float, help="Forward speed in m/s.")
    parser.add_argument("--sensor-noise-profile", choices=("baseline", "nominal", "stress"),
                        default="baseline", help="Simulation measurement noise profile.")
    parser.add_argument("--sensor-noise-seed", default="443", help="Nonnegative integer noise seed.")
    parser.add_argument("--sensor-noise-overrides", type=Path, help="YAML file with sensor noise overrides.")
    parser.add_argument(
        "--scene-broadcaster", type=Path, default=os.getenv("MCT443S_SCENE_BROADCASTER"),
        help="Path to a compatible scene plugin. Defaults to MCT443S_SCENE_BROADCASTER.",
    )
    args = parser.parse_args()
    args.sensor_noise_overrides = (
        str(args.sensor_noise_overrides.expanduser().resolve()) if args.sensor_noise_overrides else ""
    )
    if args.speed is None:
        args.speed = COURSE_SPEEDS[args.course]
    if args.course == "task1" and not 0.03 <= args.speed <= 0.35:
        parser.error("Task 1 speed must be 0.03?0.35 m/s.")
    if args.course == "task2" and not 0.10 <= args.speed <= 0.30:
        parser.error("Task 2 speed must be 0.10?0.30 m/s.")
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
    except (RuntimeError, PackageNotFoundError, OSError, subprocess.SubprocessError) as error:
        print(f"Course launch failed. {error}", flush=True)
        return 1
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
