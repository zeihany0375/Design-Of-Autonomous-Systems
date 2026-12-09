# Simulation interface preparation

The standalone profile accepts external inputs. For the combined checkout and its Gazebo-specific profile, see the [live course guide](live-gazebo-courses.md). The setup and results below record the original standalone delivery.

Repository `zeihany0375/Design-Of-Autonomous-Systems`, branch `feature/perception-estimation`. The reviewed starting baseline is B5-R1 commit `809c93e17be7a6bda00cd187521858d39b1c1e9a`. The installed launch starts B2 lane detection, B3 obstacle detection and the B4 M2 estimator. Supply sensor data, sensor TF and the clock from an external source. Actual Gazebo integration awaits the [Member A interface agreement](SIMULATION_INTERFACE_AGREEMENT.md).

## Build and environment

Use ROS 2 Jazzy with `colcon`, the dependencies in [package.xml](../src/mct443s_navigation/package.xml), and Cyclone DDS for the independent same-host check. The development checker and smoke also use Jazzy's `rosgraph_msgs` and `tf2_msgs`, and the smoke uses the existing B5 fixture dependencies. RViz is optional.

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
b6p="$(mktemp -d /tmp/mct443s-b6p.XXXXXX)"
export ROS_LOG_DIR="$b6p/ros-logs"
colcon --log-base "$b6p/log" build --base-paths src/mct443s_navigation \
  --build-base "$b6p/build" --install-base "$b6p/install" \
  --packages-select mct443s_navigation
source "$b6p/install/local_setup.bash"
ros2 launch mct443s_navigation perception_estimation.launch.py --show-args
```

For an isolated same-host trial, set the environment below in the launch and sensor shells. Agree on the integration domain, discovery and network separately. Keep one external source for `/clock` and run all participating nodes with consistent `use_sim_time`. Use real-time deadlines only on a host with qualified clock progression. The B5-R1 localhost profile worked in short tests, while 60 s clock qualification failed on the WSL host. [B5-R1 runtime supplement](../validation/b5_refinement/runtime_stability/HANDOVER.md)

```bash
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1
```

## Expected inputs

The topic defaults are proposals. The sensor subscribers use best-effort, volatile, keep-last depth 5. Output from the bridge should offer compatible QoS.

| Input | Default topic and type | Required convention |
| --- | --- | --- |
| Camera | `/camera/image_raw`, `sensor_msgs/msg/Image` | Acquisition timestamp, optical frame and `mono8`, `bgr8` or `rgb8` encoding. |
| CameraInfo | `/camera/camera_info`, `sensor_msgs/msg/CameraInfo` | Same acquisition stamp, dimensions and optical frame as the image, with calibrated K and compatible distortion data. |
| LiDAR | `/scan`, `sensor_msgs/msg/LaserScan` | First-ray stamp, sensor frame, ordered angular and range metadata and reported scan timing. Confirm no-return policy with the producer. |
| Encoders | `/joint_states`, `sensor_msgs/msg/JointState` | Named positions in radians. Reviewed names `Left_Wheel_Joint` and `Right_Wheel_Joint`; forward signs −1 and +1. |
| IMU | `/imu/data`, `sensor_msgs/msg/Imu` | Timestamped rad/s and m/s² with valid covariance and sensor frame. Raw unavailable orientation uses covariance element 0 = −1. |
| Simulation clock | `/clock`, `rosgraph_msgs/msg/Clock` | One advancing clock. All source stamps use its epoch. |

The launch's `base_frame` sets all three body/target frame parameters, including B4's IMU transform target. B2 uses the image and CameraInfo optical header frame, B3 uses the scan header frame, and B4 uses the IMU header frame. Set those labels and publish the corresponding source-time TF upstream. The checker accepts expected labels through `--optical-frame`, `--scan-frame`, and `--imu-frame`. The three adapters share the body convention +x forward, +y left, +z up.

Run the passive checker while the external publishers and required TF are active:

```bash
timeout -s INT -k 3s 20s /usr/bin/python3 -B validation/integration/check_inputs.py --seconds 5
```

It reports the available streams individually in JSON. Exit codes are 0 for PASS, 1 for FAIL, and 2 when available evidence is BLOCKED. A missing stream or missing clock yields a bounded result. Sampled TF authority detection depends on publisher identity availability. Confirm intermediate and dynamic TF owners separately. Observed infinity or NaN counts describe message encoding. Establish what no-return means with Member A before changing the reviewed UNKNOWN policy.

## Standalone launch

```bash
ros2 launch mct443s_navigation perception_estimation.launch.py
```

The installed default configuration is `share/mct443s_navigation/config/perception_estimation.yaml` under the package prefix. Its [source YAML](../src/mct443s_navigation/config/perception_estimation.yaml) uses node-specific wildcard namespace rules and holds the reviewed algorithm and freshness values. Use `config_file:=/absolute/path/custom.yaml` for an approved parameter file based on those rules. Set topics, frames, clock mode and publication switches through launch arguments. The B4 adapter's `production` parameter is enabled internally so it accepts the selected odometry/base frames. Numerical settings, history limits and validity rules remain the reviewed M2 settings.

Example using proposed robot-specific topics and a separate estimate:

```bash
ros2 launch mct443s_navigation perception_estimation.launch.py \
  namespace:=robot/perception image_topic:=/robot/front/image_raw \
  camera_info_topic:=/robot/front/camera_info scan_topic:=/robot/scan \
  imu_topic:=/robot/imu/data joint_topic:=/robot/joint_states \
  base_frame:=robot/base_link odom_frame:=robot/estimated_odom \
  lane_info_topic:=dev/lane_json obstacle_info_topic:=dev/obstacle_json

timeout -s INT -k 3s 20s /usr/bin/python3 -B validation/integration/check_inputs.py \
  --image-topic /robot/front/image_raw --camera-info-topic /robot/front/camera_info \
  --scan-topic /robot/scan --imu-topic /robot/imu/data --joint-topic /robot/joint_states \
  --base-frame robot/base_link --seconds 5
```

Absolute names retain their root. Relative output names resolve within the launch namespace. For an explicitly wall-time graph, use `use_sim_time:=false` and run the checker with `--wall-time`. Match the source stamps to that clock.

## Outputs and TF ownership

| Default topic | Type | Interpretation |
| --- | --- | --- |
| `/perception/dev/lane_info` | `std_msgs/msg/String` | Development JSON with source stamp, base frame, validity, lookahead, candidates and reason. Invalid or stale observations yield no usable lane geometry. |
| `/perception/dev/obstacle_info` | `std_msgs/msg/String` | Development JSON with confirmed and instantaneous corridor states, coverage, clearance validity and confirmed/uncertain distance. UNKNOWN remains distinct from CLEAR. |
| `/perception/odom` | `nav_msgs/msg/Odometry` | Wheel-state stamp, pose in odometry frame and twist in base frame. Use diagnostics for fused validity and expiry. |
| `/perception/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | M2 calibration, input availability, pose/twist validity and history health. |
| `/perception/debug/lane` | `sensor_msgs/msg/Image` | B2 overlay with source stamp. |
| `/perception/debug/obstacles` | `visualization_msgs/msg/MarkerArray` | B3 footprint, corridor and measured evidence. |

`publish_development:=false` disables both JSON publishers. Keep JSON destinations development-only pending shared typed interface approval. `publish_debug:=true` enables both visualization publishers. Odometry, diagnostic and debug destinations have separate launch arguments. No path publisher or evaluation source is part of this launch.

The default `publish_odom_tf:=false` leaves dynamic TF ownership open. When B4 is the agreed owner, set `publish_odom_tf:=true` and disable any Gazebo differential-drive or bridge publication of that same dynamic edge. If Gazebo owns the edge, keep B4 TF off and use a distinct odometry topic for comparison. Member A provides robot-state publication and the sensor TF. Ground-truth pose and any reference path belong on separate evaluation interfaces.

## Visualization, startup and fault recovery

Use `publish_debug:=true` when starting the perception view. Start the installed robot-relative RViz view with the actual body frame. Use the odometry-relative view when its dynamic TF has an agreed, active owner. Select wall time explicitly for RViz in a wall-time graph.

```bash
b6p_share="$(ros2 pkg prefix --share mct443s_navigation)"
rviz2 -d "$b6p_share/rviz/base.rviz" --ros-args -p use_sim_time:=true
# Alternative once odometry TF is available
rviz2 -d "$b6p_share/rviz/odom.rviz" --ros-args -p use_sim_time:=true
```

The base view shows the raw scan, lane overlay and obstacle markers. The odometry view also exposes estimated pose. Enable its optional path displays only when a suitable path publisher or independent evaluation source exists. Update RViz topics and fixed frame in the display settings if the launch uses custom names.

Start a healthy clock and TF tree, then keep the vehicle stationary with fresh wheel and IMU data for the two-second M2 calibration. Inspect diagnostics for VALID before downstream use. For discontinuous world resets, quiesce feeds, clear old-epoch queues, establish the new clock, restore sensor TF, and use the estimator reset service or coordinate a graph restart. Resume with stationary data. A long encoder gap can require reset because motion during the gap is unavailable.

```bash
timeout -s INT -k 3s 10s ros2 service call /perception/state_estimation/reset std_srvs/srv/Trigger '{}'
```

If results are absent, run the checker and compare discovered types and offered QoS. For lane rejections, check exact image/CameraInfo stamps and source-time optical TF. For UNKNOWN scan results, inspect coverage before assuming free space. For missing pose, inspect calibration and stale or missing encoder/IMU diagnostics. For viewer failure, check the fixed frame and the selected TF owner before retrying.

## External-input smoke and acceptance

Run from the repository root with the installed package sourced. Reserve the isolated domain for the smoke run.

```bash
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$PWD/validation/b3_refinement/deskew"
timeout -s INT -k 8s 72s /usr/bin/python3 -B validation/integration/smoke.py "$b6p/smoke"
```

The smoke starts the installed launch, separate B5-R1 pacing, clock and replay processes, and a passive checker. It checks actual remappings, output stamps, diagnostic calibration, sole dynamic TF ownership, and the explicit wall-time and publication-disabled profile. The test describes synthetic input compatibility. Live Gazebo, cross-host DDS, physical calibration and sustained runtime qualification remain open. The approved historical failures remain in the [B5 acceptance matrix](../validation/b5/ACCEPTANCE.md).

The isolated Jazzy build and all 187 offline tests passed. The smoke observed 331 lane results, 111 obstacle results, 548 odometry outputs with matching TF stamps, and 314 diagnostics. The passive checker matched 150 camera pairs and verified the five sensor streams, clock and source-time sensor TF. Its per-edge publisher identity check was BLOCKED on the available middleware. The smoke separately discovered one dynamic TF publisher, M2, and one external static TF publisher. Both launch modes shut down within the grace period. An absent-input check returned BLOCKED as expected. [Smoke summary](../validation/integration/results/smoke.json) · [Input compatibility](../validation/integration/results/input_compatibility.json) · [Absent-input check](../validation/integration/results/inputs_absent.json)

The camera inventory records the official Raspberry Pi Camera Module V2, Sony IMX219, 8 MP and 62.2° nominal horizontal FOV. The physical mode remains provisional at 640 × 480 and 30 FPS. The reviewed synthetic configuration remains at 60° with its existing calibration and URDF-derived extrinsics. Obtain actual camera calibration and mounting measurements, mode-dependent FOV, and driver timing. Verify LD06 semantics, BMI160 behavior and effective wheel geometry using the [characterization checklist](../validation/b5/HANDOVER.md).
