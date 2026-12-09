"""Launch the reviewed perception and estimation nodes for external sensor inputs."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


PACKAGE = "mct443s_navigation"
OBSTACLE_JSON = "/b3_dev/obstacle_info"
OBSTACLE_MARKERS = "/b3_dev/debug_markers"
ARGUMENTS = {
    "namespace": ("perception", "Namespace for nodes and relative output topics"),
    "use_sim_time": ("true", "Use the external /clock. Set explicitly false for wall-time inputs"),
    "config_file": (PathJoinSubstitution([FindPackageShare(PACKAGE), "config", "perception_estimation.yaml"]),
                    "ROS parameter file"),
    "image_topic": ("/camera/image_raw", "Camera image input"),
    "camera_info_topic": ("/camera/camera_info", "Camera calibration input"),
    "scan_topic": ("/scan", "LiDAR scan input"),
    "imu_topic": ("/imu/data", "IMU input"),
    "joint_topic": ("/joint_states", "Wheel joint feedback input"),
    "base_frame": ("base_link", "Body frame and target of sensor transforms"),
    "odom_frame": ("odom", "Parent frame of estimated odometry"),
    "publish_odom_tf": ("false", "Enable only when M2 owns the odom-to-base transform"),
    "publish_development": ("true", "Enable lane and obstacle development JSON"),
    "publish_debug": ("false", "Enable lane overlay and obstacle marker publications"),
    "lane_info_topic": ("dev/lane_info", "Development lane JSON destination"),
    "obstacle_info_topic": ("dev/obstacle_info", "Development obstacle JSON destination"),
    "lane_debug_topic": ("debug/lane", "Lane overlay destination"),
    "obstacle_debug_topic": ("debug/obstacles", "Obstacle MarkerArray destination"),
    "odom_topic": ("odom", "Estimated Odometry destination"),
    "diagnostics_topic": ("diagnostics", "Estimator diagnostics destination"),
}


def generate_launch_description():
    args = {name: LaunchConfiguration(name) for name in ARGUMENTS}
    declarations = [DeclareLaunchArgument(name, default_value=default, description=description)
                    for name, (default, description) in ARGUMENTS.items()]

    def value(name, value_type=str):
        return ParameterValue(args[name], value_type=value_type)

    common = {"use_sim_time": value("use_sim_time", bool), "base_frame": value("base_frame")}
    debug = value("publish_debug", bool)
    development = value("publish_development", bool)

    def node(executable, parameters, remappings=()):
        return Node(package=PACKAGE, executable=executable, name=executable, namespace=args["namespace"],
                    parameters=[args["config_file"], common | parameters],
                    remappings=list(remappings), output="screen")

    return LaunchDescription([*declarations,
        node("lane_detection", {"image_topic": value("image_topic"), "info_topic": value("camera_info_topic"),
                               "publish_debug": debug, "publish_development_geometry": development,
                               "debug_topic": value("lane_debug_topic")},
             [("/b2_dev/lane_info", args["lane_info_topic"])]),
        node("obstacle_detection", {"scan_topic": value("scan_topic"), "publish_debug": debug,
                                   "publish_development": development,
                                   "development_topic": OBSTACLE_JSON, "debug_topic": OBSTACLE_MARKERS},
             [(OBSTACLE_JSON, args["obstacle_info_topic"]), (OBSTACLE_MARKERS, args["obstacle_debug_topic"])]),
        node("state_estimation", {"imu_topic": value("imu_topic"), "joint_topic": value("joint_topic"),
                                 "production": True, "odom_frame": value("odom_frame"),
                                 "imu_target_frame": value("base_frame"), "odom_topic": value("odom_topic"),
                                 "diagnostics_topic": value("diagnostics_topic"),
                                 "publish_tf": value("publish_odom_tf", bool)}),
    ])
