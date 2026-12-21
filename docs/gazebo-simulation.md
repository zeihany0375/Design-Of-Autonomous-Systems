# Gazebo simulation integration

The Gazebo Harmonic simulation for ROS 2 Jazzy lives in `mct443s_description` and `mct443s_simulation`. The description uses the chassis and drive-wheel meshes from the repository's CAD export. The simulation package contains both task worlds, the Gazebo launch, and ROS bridge settings.

See [Run the live Gazebo courses](live-gazebo-courses.md) for the integrated workspace and autonomous runs.

## Standalone simulator

From this checkout's root, build the two simulation packages.

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base log/simulation build \
  --base-paths src/mct443s_description src/mct443s_simulation \
  --build-base build/simulation --install-base install/simulation \
  --packages-select mct443s_description mct443s_simulation
source install/simulation/local_setup.bash

ros2 launch mct443s_simulation simulation.launch.py world:=task2
```

The launch accepts `world:=empty`, `world:=task1` and `world:=task2`. Use `headless:=true` for CI or command-line tests and `rviz:=true` for the robot and sensor displays. Task 2 starts in the right lane. The 10 m track runs from Gazebo x = -5 m to x = +5 m. Each lane is 0.40 m wide. The shared centerline and outer boundaries use provisional 19 mm tape. The 20 cm boxes are centered at 4 m in the right lane and 8 m in the left lane.

The baseline launch supplies clean measurements. The `nominal` and `stress` profiles add configurable simulation-only noise. [Sensor noise guide](sensor-noise.md)

## Same-host perception check

Build the three packages using the [combined workspace instructions](../README.md#build-the-workspace).

For the WSL environment used here, put these settings in both terminals before launching any nodes. Use `LOCALHOST` for processes on the same host.

```bash
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_BUILTIN_TRANSPORTS='LARGE_DATA?max_msg_size=1MB&sockets_size=4MB&non_blocking=false'
export OPENBLAS_NUM_THREADS=1
```

From the sourced simulation checkout, use the monochrome profile for the Fast DDS check. The standard launch defaults to RGB. The monochrome profile keeps the 640 × 480 resolution, 30 Hz simulation target and camera intrinsics.

```bash
description_share="$(ros2 pkg prefix --share mct443s_description)"
ros2 launch mct443s_simulation simulation.launch.py world:=task2 \
  camera_config:="$description_share/config/camera_mono.yaml"
```

In the navigation terminal, source Jazzy and `install/setup.bash` from the combined checkout. Run the handover checker from that checkout while the simulation is running.

```bash
timeout -s INT -k 3s 20s /usr/bin/python3 -B validation/integration/check_inputs.py \
  --base-frame base_footprint --optical-frame camera_optical_frame \
  --scan-frame LiDAR_Link --imu-frame IMU_Link --seconds 5

sim_share="$(ros2 pkg prefix --share mct443s_simulation)"
ros2 launch mct443s_navigation perception_estimation.launch.py \
  config_file:="$sim_share/config/gazebo_perception.yaml" base_frame:=base_footprint \
  odom_topic:=/odom publish_odom_tf:=true \
  lane_info_topic:=/perception/dev/lane_info \
  obstacle_info_topic:=/perception/dev/obstacle_info
```

Keep the robot stationary until `/perception/diagnostics` reports `VALID`. A world restart resets the simulation epoch. Restart the navigation nodes for a new run and repeat the stationary calibration. If M2 reports loss of local pose continuity with the robot stationary and streams settled, use the [handover reset procedure](MEMBER_A_HANDOVER.md#14-startup-and-reset).

## Simulator interfaces

Rates are based on simulation timestamps. Wall-clock delivery depends on the host's real-time factor. Camera, LiDAR and IMU publishers offer best-effort, volatile QoS. The joint state publisher offers reliable, volatile QoS and accepts best-effort subscribers. `/clock` uses clock QoS. `/tf` and `/tf_static` use the standard TF QoS profiles.

| ROS topic | Message | Frame | Nominal simulation rate |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `camera_optical_frame` | 30 Hz |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `camera_optical_frame` | 30 Hz |
| `/scan` | `sensor_msgs/msg/LaserScan` | `LiDAR_Link` | 10 Hz |
| `/imu/data` | `sensor_msgs/msg/Imu` | `IMU_Link` | 100 Hz |
| `/joint_states` | `sensor_msgs/msg/JointState` | Empty header frame; wheel names identify the joints | 50 Hz |
| `/clock` | `rosgraph_msgs/msg/Clock` | — | Gazebo clock |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Body velocity | Controller-defined |

- The camera publishes matching image and calibration stamps at acquisition. At 640 × 480, the simulated focal lengths are 554.26 px and the principal point is (320, 240) px. The optical transform follows right, down, forward.
- The scan has 450 rays spaced 0.8° apart, starts at −π, and covers 0.02–12 m. Gazebo uses positive infinity for rays without a return. A scan is a single snapshot with zero time increment and a 0.10 s nominal scan period at the default update rate.
- The IMU publishes m/s² and rad/s in `IMU_Link`. The resting Z acceleration is about 9.8 m/s². The orientation-unavailable flag is `orientation_covariance[0] = -1`.
- Both `Left_Wheel_Joint` and `Right_Wheel_Joint` increase during simulated forward motion. Wheel radius is 0.034 m and separation is 0.1885 m.
- The [8.15.0 plugin](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/joint_state_publisher/JointStatePublisher.cc#L98-L109) reads the 50 Hz target. A second check in the sensor adapter discards duplicate and excess acquisitions before quantization. The physics step stays at 1 ms.

## TF and odometry ownership

The simulator's `robot_state_publisher` publishes the transform tree rooted at `base_footprint`. Its fixed edges include `base_footprint → base_link`, `base_link → Camera_Link → camera_optical_frame`, `base_link → LiDAR_Link` and `base_link → IMU_Link`. The wheel transforms are published on `/tf`.

The integration launch command assigns `/odom` and `odom → base_footprint` to M2. The configuration puts the estimator origin at the axle, uses positive forward signs for both encoders, and expresses the lane projection floor and obstacle footprint in `base_footprint`. Gazebo's pose stream `/world/task2/pose/info` is available on Gazebo Transport for independent validation. The ROS bridge routes the command velocity, clock and sensor streams. It has no odometry or ground-truth bridge.

## Final validation

See the [acceptance report](../FINAL_REPORT.md) for full baseline and nominal courses, measured rates, viewer checks and physical disturbance comparisons. Use the [run guide](../run_simulation.txt) for the final workspace.

## Earlier same-host validation

A short Task 2 run on ROS 2 Jazzy and Gazebo Harmonic used Fast DDS on domain 91 with the monochrome camera profile. The input checker passed all five streams, exact timestamp pairing, one advancing clock, and source-time sensor TF. The checker returned 2 because it could not attribute TF edges to publishers. Separate graph inspection showed only `robot_state_publisher` on `/tf_static` and the expected two publishers on `/tf` with distinct child frames.

M2 calibrated and reported `VALID`. Lane detection reported both right-lane boundaries. The obstacle detector reported the first box as blocked at 3.69 m of clearance from the front of its footprint. Both forward encoder deltas were +7.94 rad. Estimated forward displacement was 0.270 m versus 0.271 m from the Gazebo pose stream, and estimated positive yaw was 0.554 rad versus 0.553 rad from Gazebo. Loss of the simulated IMU stream produced the expected `DEGRADED` wheel fallback.

The RGB profile retained matching camera stamps at the Gazebo source, while the Fast DDS checker observed missing image deliveries. Two startup trials did not reach the integration readiness criteria. One recorded lost M2 pose continuity before the successful run. These short checks qualify the described same-host configuration. These sensor checks preceded the autonomous runs described in the [live course guide](live-gazebo-courses.md).
