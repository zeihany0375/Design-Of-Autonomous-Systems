# Simulation integration — Member A handover

This handover records the original perception delivery and pinned checkout. For the combined workspace and live courses, use the [Gazebo course guide](live-gazebo-courses.md).

## 1. Handover summary

Member B provides camera lane detection (B2), LiDAR obstacle detection (B3), and M2 encoder–IMU state estimation (B4) under one standalone ROS 2 launch. The delivery includes the central parameter YAML, a passive input compatibility checker, two RViz views, and an external-input smoke test. Independent development and synthetic integration preparation are complete. Integration with Member A's Gazebo world and bridge awaits interface review.

The package is in `zeihany0375/Design-Of-Autonomous-Systems`, branch `feature/perception-estimation`. The reviewed implementation is commit `653afcd56160c73a37d0685c803d7ba2e9dfe065`.

## 2. System architecture

```mermaid
flowchart LR
    subgraph A["Member A · simulation and bridge"]
        G["Gazebo robot, world and sensors"] --> BR["ROS–Gazebo bridges"]
        G --> TR["Independent simulation truth"]
        R["Robot state publisher"] --> TF["Robot and sensor TF"]
        BR --> C["One shared /clock"]
    end
    subgraph B["Member B · standalone ROS 2 launch"]
        L["B2 lane detection"] --> LO["Lane geometry"]
        O["B3 obstacle detection"] --> OO["Obstacle state and clearance"]
        M["B4 M2 state estimation"] --> MO["Estimated odometry and diagnostics"]
    end
    BR -->|"Image and CameraInfo"| L
    BR -->|"LaserScan"| O
    BR -->|"JointState and Imu"| M
    C --> L
    C --> O
    C --> M
    C --> R
    TF --> L
    TF --> O
    TF --> M
    LO --> PC["Planning and control after interface agreement"]
    OO --> PC
    MO --> PC
    TR --> E["Evaluation only"]
    MO --> E
```

Member A supplies the external graph on the left. The standalone launch starts the three nodes on the right. The roles of estimated odometry and TF are agreed jointly before connecting consumers.

## 3. Quick start

From any parent directory, create a separate checkout for the reviewed package. Keep Member A's simulation checkout and launch choices separate.

```bash
git clone --branch feature/perception-estimation --single-branch \
  https://github.com/zeihany0375/Design-Of-Autonomous-Systems.git member-a-perception
cd member-a-perception
git switch --detach 653afcd56160c73a37d0685c803d7ba2e9dfe065

source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR="$PWD/log/member-a/ros"
colcon --log-base log/member-a build --base-paths src/mct443s_navigation \
  --build-base build/member-a --install-base install/member-a \
  --packages-select mct443s_navigation
source install/member-a/local_setup.bash
```

For an isolated same-host check, use these settings in the bridge and navigation terminals. In each new navigation terminal, source Jazzy and the installation above from the checkout root. Start Member A's Gazebo and bridge with their own launch command, then run the checker while the inputs are active.

```bash
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1

timeout -s INT -k 3s 20s /usr/bin/python3 -B validation/integration/check_inputs.py --seconds 5
ros2 launch mct443s_navigation perception_estimation.launch.py
```

The checker returns **0 PASS**, **1 FAIL**, or **2 BLOCKED** and reports each input separately. Resolve any relevant FAIL or BLOCKED result. Keep the robot stationary while M2 calibrates and inspect the outputs in another terminal with the same environment.

```bash
timeout 5s ros2 topic echo --once /perception/dev/lane_info
timeout 5s ros2 topic echo --once /perception/dev/obstacle_info
timeout 5s ros2 topic echo --once /perception/odom
timeout 5s ros2 topic echo --once /perception/diagnostics
```

Press **Ctrl+C** in the launch terminal to stop all three nodes. For the debug overlays and markers, start the launch with `publish_debug:=true`, then open one of the [RViz views](#12-visualization).

## 4. Software environment

- Use **ROS 2 Jazzy** on Linux with `colcon` and the `ros2 launch` CLI. Use **Gazebo Harmonic** and `ros_gz` for the Jazzy simulation pairing. The actual Gazebo world and bridge configuration require Member A's review. [Gazebo and ROS compatibility](https://gazebosim.org/docs/harmonic/ros_installation/)
- The package needs `rclpy`, `launch`, `launch_ros`, `message_filters`, `tf2_ros`, `cv_bridge`, ROS message and service packages, NumPy, and OpenCV. The checker uses the Jazzy `rosgraph_msgs` and `tf2_msgs` bindings. RViz2 and its default displays are optional. [Package dependency manifest](../src/mct443s_navigation/package.xml)
- Cyclone DDS, domain **91**, and `LOCALHOST` discovery were verified in short same-host tests. Use `LOCALHOST` only when **all** participating ROS processes run on the same host. For a distributed setup, agree on a shared domain, middleware, and a discovery configuration that reaches all participants. Qualify that setup separately.

## 5. Simulation inputs

These are proposed default mappings. **Sensor QoS** in the table means the nodes request best effort, volatile, keep-last depth 5. Frequencies are nominal simulation targets.

| Input | Default topic / message | Nominal rate | Required frame | Units and timestamp | QoS and requirements |
| --- | --- | --- | --- | --- | --- |
| Camera | `/camera/image_raw` · `sensor_msgs/msg/Image` | 30 Hz | Camera optical | Pixels, acquisition stamp | Sensor QoS. `mono8`, `bgr8`, or `rgb8`. |
| Camera calibration | `/camera/camera_info` · `sensor_msgs/msg/CameraInfo` | 30 Hz | Same optical frame | K in pixels, exact image stamp | Sensor QoS. Match image dimensions, supply valid intrinsics and supported distortion data. |
| LiDAR | `/scan` · `sensor_msgs/msg/LaserScan` | 10 Hz | LiDAR sensor | m, rad, s. Stamp the first ray. | Sensor QoS. Supply consistent angle order and limits, range limits, `scan_time` and `time_increment`. Agree on no-return semantics. |
| Encoders | `/joint_states` · `sensor_msgs/msg/JointState` | 50 Hz | Body frame by convention, wheels selected by joint name | rad, optional rad/s, acquisition stamp | Sensor QoS. Both driven joints must have finite positions in the same message. |
| IMU | `/imu/data` · `sensor_msgs/msg/Imu` | 100 Hz | IMU sensor | rad/s, m/s², acquisition stamp | Sensor QoS. Provide angular velocity, acceleration and covariance. For unavailable orientation, set `orientation_covariance[0] = -1`. |
| Simulation clock | `/clock` · `rosgraph_msgs/msg/Clock` | Simulator-defined | — | ROS simulation time in s and ns | The Jazzy time source requests best effort, volatile, keep-last 1. Use one clock publisher and one shared epoch. |
| Dynamic TF | `/tf` · `tf2_msgs/msg/TFMessage` | As moving transforms update | Parent and child TF frame IDs | Translation in m, quaternion, source stamp | Standard reliable, volatile TF. Provide joint motion and the agreed odom-to-base edge. |
| Static TF | `/tf_static` · `tf2_msgs/msg/TFMessage` | On startup and after coordinated restoration as needed | Parent and child TF frame IDs | Translation in m, quaternion, static across acquisition times | Standard reliable, transient-local TF so late subscribers get the transforms. |

Use identical image and CameraInfo timestamps, including nanoseconds. All sources must use the same advancing clock. B2, B3 and M2 look up the transform from the optical, LiDAR, or IMU header frame into the configured base frame **at the corresponding acquisition stamp**. A transform visible only at the latest time may fail that lookup. The optional checker arguments `--optical-frame`, `--scan-frame`, and `--imu-frame` enforce expected labels.

## 6. Sensor and robot configuration

| Item | Reviewed or provisional value | Provenance and verification |
| --- | --- | --- |
| Synthetic camera | 640 × 480 at 30 Hz, horizontal FOV 60°, `fx = fy = 554.2563 px`, principal point `(319.5, 239.5) px`, zero distortion | Reviewed synthetic calibration. Supply CameraInfo that matches the actual simulated image. |
| Physical camera | Official Raspberry Pi Camera Module V2, Sony IMX219, 8 MP, nominal horizontal FOV 62.2°. Provisional processing 640 × 480 at 30 FPS | Hardware selection and manufacturer optics. Calibrate effective FOV, intrinsics, distortion, focus, and acquisition timing for the physical capture mode. [Manufacturer specifications](https://www.raspberrypi.com/documentation/accessories/camera.html#hardware-specifications) |
| Camera mount and axes | Base translation `(0.10125, 0, 0.044742) m`, downward pitch 0.32412 rad, optical axes right/down/forward | Translation and pitch are URDF-derived. Verify the optical transform and installed mount. |
| LiDAR | 450 rays at 10 Hz, 0.8° spacing, first ray −π, range 0.02–12 m. Base translation `(0.07822, 0, 0.1003) m` | LD06 synthetic assumptions and URDF-derived mount. Verify simulator coverage, ordering, timing and no-return behavior. |
| IMU | 100 Hz, base translation `(−0.00057449, 0.00023966, 0.07543) m` | BMI160 synthetic rate and URDF-derived mount. Confirm axes, covariance, bias and gravity convention. |
| Wheels | `Left_Wheel_Joint` and `Right_Wheel_Joint`. Forward signs −1 and +1. Radius 0.034 m each, separation 0.1885 m, base origin 0.057226 m forward of the axle | Reviewed URDF/mesh geometry and wheel conventions. Verify direction, effective geometry and wrapping in the simulator. |
| Footprint and corridor | Body x −0.12 to +0.15 m, y ±0.115 m. Corridor extends 4 m beyond the front with a 0.04 m margin per side | Reviewed provisional dimensions. Verify footprint against the selected robot description. |
| Lane and floor | 0.40 m between tape centerlines, tape width 0.019 m, synthetic floor z = −0.0155 m in base coordinates | Reviewed fixture assumptions. Confirm course geometry. B2 uses threshold 100, lookahead 1.10 m, and morphology disabled. |

## 7. Topic mapping and launch configuration

The default command is `ros2 launch mct443s_navigation perception_estimation.launch.py`. For differently named simulation topics or frames, override the launch arguments. This is an example mapping to adapt to Member A's bridge.

```bash
timeout -s INT -k 3s 20s /usr/bin/python3 -B validation/integration/check_inputs.py \
  --image-topic /robot/front/image_raw --camera-info-topic /robot/front/camera_info \
  --scan-topic /robot/scan --joint-topic /robot/joint_states --imu-topic /robot/imu/data \
  --base-frame robot/base_link --seconds 5

ros2 launch mct443s_navigation perception_estimation.launch.py \
  namespace:=robot/perception image_topic:=/robot/front/image_raw \
  camera_info_topic:=/robot/front/camera_info scan_topic:=/robot/scan \
  joint_topic:=/robot/joint_states imu_topic:=/robot/imu/data \
  base_frame:=robot/base_link odom_frame:=robot/estimated_odom \
  lane_info_topic:=dev/lane_json obstacle_info_topic:=dev/obstacle_json
```

- `namespace` scopes node names and relative output topics. Absolute topic arguments keep their root. `base_frame` sets the body frame and sensor TF target. `odom_frame` sets the odometry parent. Sensor frame labels come from the input headers and upstream TF.
- The installed YAML is at `share/mct443s_navigation/config/perception_estimation.yaml` under the package prefix. Use `config_file:=/absolute/path/custom.yaml` with the [reviewed YAML](../src/mct443s_navigation/config/perception_estimation.yaml) as the template for agreed overrides. Keep the namespace-matching parameter blocks. Run `ros2 launch mct443s_navigation perception_estimation.launch.py --show-args` to inspect all options.
- `use_sim_time:=true` is the default. Set `use_sim_time:=false` explicitly for wall-time sources and use the checker with `--wall-time`. `publish_development:=false` disables lane and obstacle JSON. `publish_debug:=true` enables their debug displays. Set `publish_odom_tf:=true` only after the dynamic TF agreement.
- `lane_info_topic`, `obstacle_info_topic`, `odom_topic`, `diagnostics_topic`, `lane_debug_topic`, and `obstacle_debug_topic` change the corresponding output destinations.

## 8. TF ownership and coordinates

```mermaid
flowchart TD
    O["odom"] -->|"Dynamic · M2 or agreed simulator owner"| B["base_link"]
    B -->|"Member A"| CM["Camera mount link"]
    CM --> CO["Camera optical frame"]
    B -->|"Member A"| L["LiDAR frame"]
    B -->|"Member A"| I["IMU frame"]
    B -->|"Member A · joint transforms"| W["Left and right wheel frames"]
```

The body axes are **x forward, y left, z up**, and positive yaw is counterclockwise about +z. Optical axes are **x right, y down, z forward**. Use the negotiated frame IDs throughout the bridge and graph.

Member A owns the robot geometry and robot-state and sensor transforms. Estimated TF is disabled by default to leave ownership open and avoid duplicating a Gazebo or bridge transform. Use **one authority** for the shared odom-to-base edge. If Gazebo owns it, leave M2 TF disabled and compare M2's separate odometry topic. Keep Gazebo truth on an independent evaluation topic and out of the estimator and estimated TF chain.

## 9. Package outputs

Rates are nominal upper limits for available inputs. Geometry, odometry, and diagnostics offer reliable, volatile, keep-last depth 5. The lane debug image offers best effort, volatile, keep-last 1, and obstacle markers offer reliable, volatile, keep-last 1.

| Default topic / type | Main fields and units | Frame and stamp | Rate and validity |
| --- | --- | --- | --- |
| `/perception/dev/lane_info` · `std_msgs/msg/String` | JSON `valid`, `reason`, `lookahead_m`, `lanes`. Per lane, `left_y_m`, `right_y_m`, `center_y_m`, `heading_error_rad`, and observed-boundary flags. | Base frame, image acquisition stamp | Up to 30 Hz. Invalid means no usable candidates. |
| `/perception/dev/obstacle_info` · `std_msgs/msg/String` | JSON `corridor_state`, `instantaneous_state`, `reason`, `coverage`, `unknown_gap_rad`, `distance_valid`, `uncertain_clearance_valid`, `nearest_clearance_m` and `nearest_uncertain_clearance_m`. | Base frame, first-ray scan stamp | Up to 10 Hz. Interpret states and the two distance-validity flags separately. |
| `/perception/odom` · `nav_msgs/msg/Odometry` | Pose in m and quaternion, twist in m/s and rad/s, pose and twist covariance. | Pose in odom, twist in base child, wheel-derived state stamp | Up to 50 Hz. Check diagnostics for freshness and fused validity, including wheel-only fallback. |
| `/perception/diagnostics` · `diagnostic_msgs/msg/DiagnosticArray` | `status`, `reason`, pose and velocity validity, encoder/IMU ages in s, `bias_valid`, bias in rad/s, and history fields. Values are JSON scalars within diagnostic key/value strings. | Heartbeat stamped on the selected ROS clock | Nominal 20 Hz plus status changes. Distinguish INITIALIZING, VALID, DEGRADED, and INVALID. |
| `/perception/debug/lane` · `sensor_msgs/msg/Image` | BGR8 camera overlay with detected lane evidence. | Optical frame and image stamp | Up to 30 Hz with debug enabled. Read lane validity from geometry output. |
| `/perception/debug/obstacles` · `visualization_msgs/msg/MarkerArray` | Footprint, corridor, returns and measured evidence. Geometry in m. | Base frame and scan stamp | Up to 10 Hz with debug enabled. Read state and validity from obstacle output. |

Positive lane center is to the **left** at the configured lookahead. Positive lane heading points counterclockwise from body +x. The detector may return multiple candidates. Lane selection belongs to planning. Lane and obstacle JSON are development interfaces. Shared typed production interfaces still require agreement.

B3 state values are **UNKNOWN = 0**, **CLEAR = 1**, and **BLOCKED = 2**. UNKNOWN indicates insufficient evidence for clearance and callers must preserve that distinction. Confirmed clearance measures forward distance from the footprint front to the nearest supported in-corridor hit. Check `distance_valid`. The uncertain clearance and `uncertain_clearance_valid` flag describe separate, unconfirmed evidence. Unavailable distances are JSON `null`. State incorporates temporal confirmation.

Lane and scan stale limits are **0.25 s** and **0.30 s**. Their watchdogs may publish invalid lane data or UNKNOWN under the previous source stamp. M2 uses **100 ms encoder** and **50 ms IMU** freshness limits. IMU loss can cause degraded wheel-only estimation. Lost encoder continuity can withhold fresh full odometry. Consumers must use timestamps and diagnostics to expire cached data.

## 10. Initial integration procedure

1. Start Member A's Gazebo world and ROS bridges. Confirm one advancing `/clock` and a consistent simulation epoch.
2. Inspect the five sensor streams and their types, rates and headers. Verify source-time TF from each required sensor frame to base.
3. Run the checker, resolve the reported mismatches, and rerun it on the actual mappings.
4. Launch perception and estimation. Keep the robot stationary for two seconds with fresh wheel and IMU data. Confirm calibration and VALID diagnostics, then observe lane, obstacle and odometry outputs.
5. Command a short straight motion manually. Check joint signs, forward estimate and timestamps. Command a turn and check positive yaw against the simulation.
6. Observe lane geometry with a lateral offset and heading change. Bring a simulated obstacle into the corridor and observe state, clearance and validity.
7. Compare estimated odometry against independent simulation truth with aligned timestamps and agreed frame origins. Enable RViz if needed. Manual control is sufficient for these checks.

## 11. Initial acceptance checklist

- [ ] All five streams have the expected message types and compatible QoS. Images and CameraInfo pair exactly.
- [ ] Sensor frame IDs match the expected contract and source-time TF resolves. The graph has one authoritative simulation clock.
- [ ] Forward motion gives decreasing left and increasing right wheel angles under the reviewed signs.
- [ ] Lane and obstacle outputs arrive. Geometry signs, candidate validity and obstacle state/clearance match controlled observations.
- [ ] Stationary calibration completes, diagnostics report VALID, and estimated odometry has the agreed frames and source stamps.
- [ ] One owner publishes the shared odometry TF edge, and the operational graph consumes no ground-truth topics.
- [ ] Controlled sensor interruptions produce stale or degraded/invalid behavior as appropriate. A coordinated shutdown completes.

This checklist verifies initial communication and behavior. Sustained rate, latency, numerical accuracy, and integrated system acceptance require separate trials.

## 12. Visualization

Start the package with `publish_debug:=true`. Choose either preset from a sourced terminal.

```bash
nav_share="$(ros2 pkg prefix --share mct443s_navigation)"
rviz2 -d "$nav_share/rviz/base.rviz" --ros-args -p use_sim_time:=true
# Alternative after establishing the dynamic odom-to-base transform
rviz2 -d "$nav_share/rviz/odom.rviz" --ros-args -p use_sim_time:=true -r /odom:=/perception/odom
```

The base preset shows the camera overlay, raw scan, footprint, corridor and markers in the robot frame. The odometry preset shows estimated pose and requires valid dynamic TF. Its configured pose topic is `/odom`, so the command remaps it to the launch default `/perception/odom`. It offers optional estimated and reference path displays for independently supplied paths. If topics, frames or the clock mode change, update the display configuration accordingly.

## 13. Troubleshooting

| Symptom | Likely cause | Verification | Recommended action |
| --- | --- | --- | --- |
| No sensor messages or DDS failures | Bridge or discovery settings, wrong topic, or incompatible QoS | Compare environments and run `ros2 topic info -v /scan` plus the checker | Align domain, transport and topic/type settings. For distributed nodes, use compatible discovery and verify network traffic. |
| Images arrive, lane invalid | Exact CameraInfo mismatch or stale/future stamps | Check pairing and observed ages in the checker, inspect JSON `reason` | Publish matching calibration with each image and align the clocks. |
| Missing optical transform or wrong projection | Missing source-time TF, wrong optical axes, intrinsics, FOV, or mount | Check image frame and `image_tf`, compare projected floor and tape in the overlay | Publish the optical transform and matching calibration. Verify the mount, ground plane and crop. |
| LiDAR always UNKNOWN or rejects scans | Sparse coverage, unverified no-return encoding, malformed scan metadata, or missing TF | Inspect `reason`, coverage, limits, signed angle increment, timing, and `scan_tf` | Correct the bridge metadata or TF. Confirm the meaning of no-return values with the simulator. |
| Wheel motion signs are reversed | Joint name or axis convention differs from the reviewed model | Compare both named joint positions during forward motion | Match the names and approved wheel signs to the actual robot configuration. |
| M2 stays INITIALIZING | Vehicle moved during calibration, or wheel/IMU data or TF is unavailable | Inspect `bias_valid`, encoder/IMU availability and `imu_tf` | Restore fresh data and the transform, then hold stationary for two seconds. |
| M2 is DEGRADED or INVALID, or odometry stops | Gyro fallback, stale wheel data or lost encoder continuity | Read diagnostics `status`, `reason`, availability and ages | Restore inputs. Follow coordinated reset and stationary calibration when continuity is lost. |
| Duplicate TF or RViz fixed-frame error | Competing TF publishers or missing dynamic edge | Inspect `ros2 topic info -v /tf` and RViz's frame status | Keep one agreed TF authority. Use the base view while odometry TF is unavailable. |
| Clock frozen or source stamps stale | Paused Gazebo, conflicting clock, mismatched time mode or excessive delay | Compare `/clock` and source progression, inspect the checker ages | Restore one advancing clock and consistent time settings. Correct bridge timing or host delays while retaining freshness limits. |
| World reset leaves outputs invalid | Old-epoch traffic, cleared TF buffer, or lost continuity | Inspect clock epoch, input ages, TF and diagnostic reason | Follow the reset sequence below and verify fresh outputs after restart. |

## 14. Startup and reset

Begin with fresh wheel and IMU data, an advancing clock, and valid sensor TF. Hold the robot stationary for the two-second gyro calibration. During a discontinuous world reset, stop motion and pause sensor delivery, clear queued old-epoch data, establish the new clock, and republish the required static TF. Reset M2 through its existing service or restart the standalone nodes as agreed. Resume fresh data with stationary calibration and confirm valid outputs before reconnecting consumers. Pose continuity lost during an encoder gap requires a reset or coordinated restart. The missing displacement is unobservable from subsequent wheel measurements.

For the default namespace:

```bash
timeout -s INT -k 3s 10s ros2 service call /perception/state_estimation/reset std_srvs/srv/Trigger '{}'
```

For a custom namespace, use its `state_estimation/reset` service path. This service resets the estimator's local origin and initialization, while the simulator and bridges handle their own reset.

## 15. Verified results and limitations

The isolated Jazzy build and **187 offline tests passed**. The external-input smoke verified the standalone launch, remapping, all five sensor streams, debug and diagnostic topics, **548 matched odometry and TF stamps**, and bounded clean shutdown. The reviewed B2, B3, and M2 algorithms and thresholds are preserved.

Member A's Gazebo graph, physical calibration, shared production messages, sustained WSL runtime, and full-system autonomous navigation remain unverified or pending. The passive checker could confirm source-time TF but per-edge publisher identity was unavailable in the smoke. The smoke verified a single dynamic TF publisher separately. Prior lane, obstacle and estimation numerical acceptance failures remain open. Operational LiDAR processing remains single-pose with deskew disabled. [Smoke evidence](../validation/integration/results/smoke.json) · [Numerical acceptance matrix](../validation/b5/ACCEPTANCE.md)

## 16. Responsibilities and interface agreement

| Owner | Deliverable or agreement |
| --- | --- |
| Member A | Share the simulation branch and commit, robot description, bridge launch/mapping, actual sensor frames and rates, offered QoS, joint names and signs, and the clock and reset behavior. Identify the independent ground-truth topic and any Gazebo odometry or TF publisher. |
| Member B | Supply the installed launch, parameter YAML, reviewed node outputs, passive checker, smoke test and RViz presets. |
| Joint | Record actual topics, frames, rates, QoS, wheel conventions, one clock source, odometry and TF ownership, ground-truth isolation, reset sequence, and acceptance results. Agree with planning and control on message contracts and stale/unknown handling. |

Member A's actual configuration remains pending. Record it in the [interface agreement checklist](SIMULATION_INTERFACE_AGREEMENT.md).

## 17. Supporting references

- [Detailed simulation integration guide](SIMULATION_INTEGRATION.md) · [Interface agreement](SIMULATION_INTERFACE_AGREEMENT.md) · [Project simulation plan](simulation-plan.md)
- [Standalone launch](../src/mct443s_navigation/launch/perception_estimation.launch.py) · [Parameter YAML](../src/mct443s_navigation/config/perception_estimation.yaml) · [Passive checker](../validation/integration/check_inputs.py)
- [Integration smoke test](../validation/integration/smoke.py) · [Smoke results](../validation/integration/results/smoke.json) · [Input checks](../validation/integration/results/input_compatibility.json)
- [Lane detection](lane-detection.md) · [Obstacle detection](obstacle-detection.md) · [State estimation](state-estimation.md) · [Interface proposal](perception-interfaces.md)
- [Runtime handover](../validation/b5_refinement/runtime_stability/HANDOVER.md) · [Physical sensor characterization](../validation/b5/HANDOVER.md)
