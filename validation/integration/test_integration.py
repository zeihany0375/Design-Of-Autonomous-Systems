"""Focused offline checks for the installed B6-P contract and passive observations."""
from dataclasses import asdict
import json
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
import yaml

from check_inputs import (Stream, authority_report, camera_pairs, inspect_message, json_values,
                          summarize_stream)
from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.kinematics import Geometry
from mct443s_navigation.core.lane import LaneConfig
from mct443s_navigation.core.obstacle import Config


ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT/"src/mct443s_navigation"
JOINTS = ("Left_Wheel_Joint", "Right_Wheel_Joint")
IMAGE_TYPE = "sensor_msgs/msg/Image"


def test_yaml_matches_reviewed_source_and_manifest():
    config = yaml.safe_load((PACKAGE/"config/perception_estimation.yaml").read_text())
    manifest = json.loads((ROOT/"validation/b5/config/hardware_and_baseline.json").read_text())["reviewed"]
    lane, scan, state = [config["/**/"+name]["ros__parameters"]
                         for name in ("lane_detection", "obstacle_detection", "state_estimation")]
    for node, baseline, defaults in ((lane, "b2", LaneConfig()), (scan, "b3", Config()),
                                     (state, "b4", Settings()), (state, "wheel_geometry", Geometry())):
        assert {key: node[key] for key in asdict(defaults)} == asdict(defaults) == manifest[baseline]
    assert lane["max_age_s"] == manifest["camera_stale_s"]
    assert state["alignment_wait_s"] == manifest["estimator_time_s"]["alignment"]
    assert state["wheel_stale_s"] == manifest["estimator_time_s"]["encoder_freshness"]
    assert state["imu_stale_s"] == manifest["estimator_time_s"]["imu_freshness"]
    assert not state["enable_history_queries"]


def test_installed_launch_defaults_and_assets():
    share = Path(get_package_share_directory("mct443s_navigation"))
    for name in ("config/perception_estimation.yaml", "launch/perception_estimation.launch.py",
                 "rviz/base.rviz", "rviz/odom.rviz"):
        assert (share/name).read_bytes() == (PACKAGE/name).read_bytes()
    description = PythonLaunchDescriptionSource(str(share/"launch/perception_estimation.launch.py"))
    context = LaunchContext()
    entities = description.get_launch_description(context).entities
    defaults = {entity.name: perform_substitutions(context, entity.default_value)
                for entity in entities if isinstance(entity, DeclareLaunchArgument)}
    assert (defaults["namespace"], defaults["use_sim_time"], defaults["publish_odom_tf"]) == (
            "perception", "true", "false")
    assert defaults["lane_info_topic"].startswith("dev/")
    assert defaults["obstacle_info_topic"].startswith("dev/")
    assert defaults["config_file"] == str(share/"config/perception_estimation.yaml")
    assert len([entity for entity in entities if isinstance(entity, Node)]) == 3


def test_missing_wrong_type_and_clock_domain_findings():
    stream = Stream()
    assert summarize_stream(stream, "/image", IMAGE_TYPE, qos_profile_sensor_data, [])["status"] == "BLOCKED"
    endpoint = SimpleNamespace(node_namespace="/", node_name="source", topic_type="std_msgs/msg/String",
                               qos_profile=QoSProfile(depth=1))
    assert summarize_stream(stream, "/image", IMAGE_TYPE, qos_profile_sensor_data, [endpoint])["status"] == "FAIL"
    endpoint.topic_type = IMAGE_TYPE
    stream.samples.extend([(1_000_000_000, 0., 8_000_000_000, "cam", [2, 2]),
                           (1_030_000_000, .03, 8_030_000_000, "cam", [2, 2])])
    assert summarize_stream(stream, "/image", IMAGE_TYPE, qos_profile_sensor_data, [endpoint])["status"] == "FAIL"


def test_incompatible_qos_detected():
    offer = SimpleNamespace(node_namespace="/", node_name="camera", topic_type=IMAGE_TYPE,
                            qos_profile=QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                                   durability=DurabilityPolicy.VOLATILE))
    requested = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    assert summarize_stream(Stream(), "/image", IMAGE_TYPE, requested, [offer])["status"] == "FAIL"


def test_camera_pairing_excludes_window_edges_and_checks_frame_and_size():
    def seq(*values):
        return [(stamp, 0, 0, frame, size) for stamp, frame, size in values]
    image = seq((1,"cam",[2,2]), (2,"cam",[2,2]), (3,"cam",[2,2]), (4,"cam",[2,2]), (5,"cam",[2,2]))
    info = seq((2,"cam",[2,2]), (4,"different",[2,2]), (6,"cam",[2,2]))
    assert camera_pairs(image, info) == {"exact_matches": 2, "mismatched_metadata": 1, "interior_unmatched": 1}


def test_image_camera_info_and_wheel_payload():
    image = Image(width=2, height=1, encoding="bgr8", step=6, data=[0]*6)
    image.header.frame_id = "optical"
    assert not inspect_message("image", image, JOINTS, "optical")[1]
    assert inspect_message("image", image, JOINTS, "wrong")[1]
    info = CameraInfo(width=2, height=1)
    info.header.frame_id = "optical"
    assert inspect_message("camera_info", info, JOINTS, "optical")[1]
    joints = JointState(name=[JOINTS[0], JOINTS[0]], position=[0., 0.])
    assert inspect_message("joint", joints, JOINTS, "")[1]
    joints.name = list(JOINTS)
    assert not inspect_message("joint", joints, JOINTS, "")[1]


def test_scan_encodings_and_imu_unavailable_orientation():
    scan = LaserScan(angle_min=.1, angle_max=-.1, angle_increment=-.1,
                     range_min=.02, range_max=12., scan_time=.1, time_increment=.01,
                     ranges=[float("inf"), float("nan"), 0.])
    scan.header.frame_id = "lidar"
    _, issues, counts = inspect_message("scan", scan, JOINTS, "lidar")
    assert not issues
    assert counts == {"+inf": 1, "-inf": 0, "nan": 1, "finite_outside_range": 1}
    imu = Imu()
    imu.header.frame_id = "imu"
    imu.orientation_covariance[0] = -1.
    data, issues, _ = inspect_message("imu", imu, JOINTS, "imu")
    assert not issues and not data["orientation_available"]
    assert json_values({"angle": float("nan")}) == {"angle": "nan"}


def test_authority_check_is_observational():
    assert authority_report({}, {"base_link"})["status"] == "BLOCKED"
    sources = {"base_link": {("odom", "a", "/tf")}}
    assert authority_report(sources, {"base_link"})["status"] == "PASS"
    sources["base_link"].add(("odom", "b", "/tf"))
    assert authority_report(sources, {"base_link"})["duplicates"] == ["base_link"]
