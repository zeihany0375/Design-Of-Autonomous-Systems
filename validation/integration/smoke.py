"""Exercise installed integration launch with standalone B5-R1 input workers."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from check_inputs import NS, publisher_id, stamp_ns

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "b5_refinement" / "runtime_stability"))
from timing import Anchor
from worker import ClockFeed, Replay
from workload_runner import ALL, ENDPOINTS

NAMESPACE = "b6p_smoke"
BASE = "b5_demo/base_link"
ODOM = "b6p_smoke/odom"
INPUTS = {topic: "/b6p_external/" + topic for _, names in ENDPOINTS.values() for topic in names}
OUTPUTS = {
    "lane": ("/b6p_smoke/dev/lane_json", String),
    "obstacle": ("/b6p_smoke/dev/obstacle_json", String),
    "odom": ("/b6p_smoke/state/local", Odometry),
    "diagnostics": ("/b6p_smoke/state/health", DiagnosticArray),
    "overlay": ("/b6p_smoke/inspection/lanes", None),
    "markers": ("/b6p_smoke/inspection/obstacles", MarkerArray),
}
NODES = ("lane_detection", "obstacle_detection", "state_estimation")
ARGUMENTS = ("image_topic", "camera_info_topic", "scan_topic", "imu_topic", "joint_topic")
TOPICS = ("camera/image_raw", "camera/camera_info", "scan", "imu/data", "joint_states")


def fixture(role, start, epoch, seconds):
    """Start a sensor or clock source in its own process, outside the launch."""
    import cv2
    cv2.setNumThreads(1)
    remaps = [("/b5_demo/" + topic, dest) for topic, dest in (INPUTS | {"clock": "/clock"}).items()]
    args = ["--ros-args"]
    for source, dest in remaps:
        args += ["-r", f"{source}:={dest}"]
    if role != "clock":
        args += ["-p", "use_sim_time:=true"]
    rclpy.init(args=args)
    opt = SimpleNamespace(role="feed_optical" if role == "optical" else "feed_motion",
                          streams=tuple(kind for kind in ALL if (kind in ("camera", "scan")) == (role == "optical")),
                          scenario="S01", length=seconds, seed=443, mode="sim", payload=False,
                          mono=start, ros=epoch, scheduler="bounded", reset="none", static_owner=role == "optical")
    node = ClockFeed(opt) if role == "clock" else Replay(opt)
    try:
        while rclpy.ok() and time.monotonic_ns() < start + int((seconds + 1.)*NS):
            rclpy.spin_once(node, timeout_sec=.03)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class Observer(Node):
    def __init__(self):
        from sensor_msgs.msg import Image
        super().__init__("b6p_smoke_observer")
        self.counts = Counter()
        self.valid = Counter()
        self.odom = set()
        self.tf = set()
        self.static = set()
        self.authority = set()
        for key, (topic, kind) in OUTPUTS.items():
            self.create_subscription(kind or Image, topic, self.observe_result(key),
                                     qos_profile_sensor_data if key == "overlay" else 5)
        self.create_subscription(TFMessage, "/tf", self.observe_tf, 30)
        self.create_subscription(TFMessage, "/tf_static", self.observe_static,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def observe_result(self, key):
        def observe(msg):
            self.counts[key] += 1
            if key == "lane":
                self.valid[key] += bool(json.loads(msg.data)["valid"])
            elif key == "obstacle":
                result = json.loads(msg.data)
                self.valid[key] += result["corridor_state"] == 2 and result["distance_valid"]
            elif key == "diagnostics":
                self.valid[key] += any({entry.key: entry.value for entry in status.values}.get("status") == '"VALID"'
                                       for status in msg.status)
            elif key == "odom" and (msg.header.frame_id, msg.child_frame_id) == (ODOM, BASE):
                self.odom.add(stamp_ns(msg.header.stamp))
        return observe

    def observe_tf(self, msg, info):
        for transform in msg.transforms:
            if (transform.header.frame_id, transform.child_frame_id) == (ODOM, BASE):
                self.tf.add(stamp_ns(transform.header.stamp))
                gid = publisher_id(info)
                if gid:
                    self.authority.add(gid)

    def observe_static(self, msg):
        self.static.update((transform.header.frame_id, transform.child_frame_id) for transform in msg.transforms)

    def graph_report(self):
        owners = {"/" + NAMESPACE + "/" + name for name in NODES}
        graph = {ns.rstrip("/") + "/" + name for name, ns in self.get_node_names_and_namespaces()}
        consumers = {topic: {end.node_namespace.rstrip("/") + "/" + end.node_name
                            for end in self.get_subscriptions_info_by_topic(topic)}
                     for topic in INPUTS.values()}
        expected = ("lane_detection", "lane_detection", "obstacle_detection", "state_estimation", "state_estimation")
        all_subscriptions = {name: self.get_subscriber_names_and_types_by_node(name, "/" + NAMESPACE) for name in NODES}
        allowed = set(INPUTS.values()) | {"/clock", "/tf", "/tf_static", "/parameter_events"}
        input_isolation = all(topic in allowed for subscriptions in all_subscriptions.values()
                              for topic, _ in subscriptions)
        standard_outputs = {entry[0] for entry in self.get_topic_names_and_types()
                            if self.count_publishers(entry[0])}
        return dict(nodes=owners <= graph, remapped_inputs=all(
                    f"/{NAMESPACE}/{name}" in consumers[INPUTS[topic]] for name, topic in zip(expected, TOPICS)),
                    ground_truth_isolated=input_isolation,
                    old_outputs_absent=not standard_outputs.intersection({
                        "/b2_dev/lane_info", "/b3_dev/obstacle_info", "/b3_dev/debug_markers", "/odom"}),
                    dynamic_tf_publishers=[end.node_namespace.rstrip("/") + "/" + end.node_name
                                           for end in self.get_publishers_info_by_topic("/tf")],
                    static_tf_publishers=[end.node_namespace.rstrip("/") + "/" + end.node_name
                                          for end in self.get_publishers_info_by_topic("/tf_static")])


def launch_command(enabled):
    cmd = ["ros2", "launch", "mct443s_navigation", "perception_estimation.launch.py", f"namespace:={NAMESPACE}",
           f"base_frame:={BASE}", f"odom_frame:={ODOM}", f"use_sim_time:={str(enabled).lower()}",
           f"publish_odom_tf:={str(enabled).lower()}", f"publish_debug:={str(enabled).lower()}",
           f"publish_development:={str(enabled).lower()}",
           "lane_info_topic:=dev/lane_json", "obstacle_info_topic:=dev/obstacle_json",
           "odom_topic:=state/local", "diagnostics_topic:=state/health",
           "lane_debug_topic:=inspection/lanes", "obstacle_debug_topic:=inspection/obstacles"]
    return cmd + [f"{arg}:={INPUTS[topic]}" for arg, topic in zip(ARGUMENTS, TOPICS)]


def start(log, command):
    with log.open("w") as stream:
        return subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)


def shutdown(processes):
    for process in processes:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
    grace = time.monotonic()+7.
    while time.monotonic()<grace and any(process.poll() is None for process in processes):
        time.sleep(.04)
    forced = False
    for process in processes:
        # Also catch a child left behind by a launch process that exited early.
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            continue
        forced = True
    deadline = time.monotonic()+1.
    while time.monotonic()<deadline and any(process.poll() is None for process in processes):
        time.sleep(.04)
    return {"forced": forced, "exit_codes": [process.poll() for process in processes]}


def inspect_parameters(node, enabled, seconds):
    expected = {
        "lane_detection": {"use_sim_time": enabled, "threshold": 100, "lookahead_m": 1.1,
                           "publish_development_geometry": enabled},
        "obstacle_detection": {"use_sim_time": enabled, "no_return": "unknown", "horizon": 4.,
                               "publish_development": enabled},
        "state_estimation": {"use_sim_time": enabled, "method": "M2", "calibration_s": 2.,
                             "ticks": 0, "publish_tf": enabled},
    }
    if enabled:
        expected["obstacle_detection"]["include_timing"] = True
    clients = {name: AsyncParameterClient(node, "/" + NAMESPACE + "/" + name) for name in expected}
    future = {}
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        for name, client in clients.items():
            if name not in future and client.services_are_ready():
                future[name] = client.get_parameters(list(expected[name]))
        if len(future) == len(clients) and all(call.done() for call in future.values()):
            break
        rclpy.spin_once(node, timeout_sec=.05)
    return {name: call.result() is not None and all(
            getattr(value, {bool: "bool_value", int: "integer_value", float: "double_value", str: "string_value"}[
                type(wanted)]) == wanted
            for value, wanted in zip(call.result().values, expected[name].values(), strict=True))
            for name, call in future.items() if call.done()}


def run(out):
    from ament_index_python.packages import get_package_share_directory
    rclpy.init(args=[])
    observer = Observer()
    processes = []
    result = {}
    try:
        anchor = Anchor.sample()
        begin, epoch = anchor.monotonic+5*NS, anchor.source+5*NS
        share = Path(get_package_share_directory("mct443s_navigation"))
        config = out/"smoke_params.yaml"
        config.write_text((share/"config/perception_estimation.yaml").read_text().replace(
                          "include_timing: false", "include_timing: true"))
        processes.append(start(out/"launch.log", launch_command(True)+[f"config_file:={config}"]))
        for role in ("clock", "motion", "optical"):
            processes.append(start(out/(role+".log"), [sys.executable, str(__file__), "--fixture", role,
                                                       str(begin), str(epoch), "11"]))
        result["parameters_sim"] = inspect_parameters(observer, True, 4.)
        checker = None
        connected = None
        end = begin+13*NS
        while time.monotonic_ns() < end and processes[0].poll() is None:
            rclpy.spin_once(observer, timeout_sec=.05)
            if connected is None and time.monotonic_ns() > begin+8*NS:
                connected = observer.graph_report()
            if checker is None and time.monotonic_ns() > begin+NS:
                command = [sys.executable, str(HERE/"check_inputs.py"), "--base-frame", BASE, "--seconds", "5",
                           "--optical-frame", "b5_demo/camera_optical", "--scan-frame", "b5_demo/lidar",
                           "--imu-frame", "b5_demo/imu"]
                for arg, topic in zip(ARGUMENTS, TOPICS):
                    command += ["--"+arg.replace("_","-"), INPUTS[topic]]
                checker = start(out/"inputs.log", command)
                processes.append(checker)
        result.update(connected or observer.graph_report())
        result["outputs"] = dict(observer.counts)
        result["validated_outputs"] = dict(observer.valid)
        result["odom_tf_pairs"] = len(observer.odom & observer.tf)
        result["dynamic_observed_gids"] = len(observer.authority)
        result["sensor_tf"] = sorted(observer.static)
        result["checker_exit"] = checker.poll() if checker else None
        if checker and checker.poll() is not None:
            try:
                report = json.loads((out/"inputs.log").read_text())
            except json.JSONDecodeError:
                report = {}
            result["input_checks"] = {name: item["status"] for name, item in report.items()}
    finally:
        result["simulation_shutdown"] = shutdown(processes)
        observer.destroy_node()
        rclpy.try_shutdown()

    rclpy.init(args=[])
    node = Node("b6p_wall_probe")
    processes = []
    try:
        processes.append(start(out/"wall_launch.log", launch_command(False)))
        result["parameters_wall"] = inspect_parameters(node, False, 5.)
        result["disabled_publications"] = all(node.count_publishers(path) == 0 for path in
                                              ["/tf", *(OUTPUTS[key][0] for key in
                                              ("lane", "obstacle", "overlay", "markers"))])
    finally:
        result["wall_shutdown"] = shutdown(processes)
        node.destroy_node()
        rclpy.try_shutdown()

    result["pass"] = all((
        all(result[key] for key in ("nodes", "remapped_inputs", "ground_truth_isolated", "old_outputs_absent",
                                    "disabled_publications", "odom_tf_pairs")),
        all(result[key] == dict.fromkeys(NODES, True) for key in ("parameters_sim", "parameters_wall")),
        all(result["outputs"].get(key, 0)>0 for key in OUTPUTS),
        all(result["validated_outputs"].get(key, 0)>0 for key in ("lane", "obstacle", "diagnostics")),
        result["dynamic_tf_publishers"] == [f"/{NAMESPACE}/state_estimation"],
        len(result["static_tf_publishers"]) == 1 and len(result["sensor_tf"]) == 3,
        result["dynamic_observed_gids"] <= 1,
        result["checker_exit"] in (0, 2) and result.get("input_checks") and all(
            status == "PASS" or (name == "tf_authorities" and status == "BLOCKED")
            for name, status in result["input_checks"].items()),
        all(not result[key]["forced"] and all(code in (0, 2, 130) for code in result[key]["exit_codes"])
            for key in ("simulation_shutdown", "wall_shutdown")),
    ))
    (out/"summary.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))
    return 0 if result["pass"] else 1


def main():
    if len(sys.argv)>1 and sys.argv[1] == "--fixture":
        role, start_ns, epoch, seconds = sys.argv[2:]
        fixture(role, int(start_ns), int(epoch), float(seconds))
        return 0
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    return run(args.output)


if __name__ == "__main__":
    raise SystemExit(main())
