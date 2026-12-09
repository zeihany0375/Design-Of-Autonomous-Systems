# Member B development

| Stage | Scope | Progress |
| --- | --- | --- |
| B0 | Read-only baseline audit | Approved |
| B1 | Foundation, synthetic sensors, ROS communication | Complete. Cross-process smoke test passed on the project host with Cyclone DDS. |
| B2 | Lane detection | Independently implemented and validated. Final system acceptance pending integration. [Final report and handover](lane-detection-handover.md). |
| B2-R1 | Lookahead and camera visibility | Experiments complete. Nominal 1.55 m candidate awaits calibration and team review. Full transition coverage remains open. |
| B2-R2 | Lighting robustness | Synthetic comparison complete. Fixed 40 meets the synthetic gates and awaits physical review. Production remains fixed 100. |
| B2-R3 | ROS 2 latency and throughput | Bench investigation complete. Sustained throughput passed. Physical timing and controller deadline remain open. |
| B3 | Obstacle detection | Independently implemented and experimentally investigated. Physical deployment acceptance remains open. [Final B3 report and handover](obstacle-detection.md). |
| B3-R1 | Static observability and uncertainty | Evaluated. Existing classification retained. Added separate unconfirmed distance to development output. |
| B4 | State estimation | Implemented and evaluated independently. Provisional M2 selected. Nominal accuracy and physical/system acceptance remain open. [State estimation handover](state-estimation.md). |
| B4-R1 | Gyroscope integration and nominal accuracy | Archived failures reproduced and traced primarily to gyro sampling of abrupt rate transitions. M2 bench defaults retained. [Refinement evidence](../validation/b4_refinement/nominal_accuracy/README.md). |
| B4-R2 | Sensor reliability, bias and covariance | Offline comparison complete. M2 retained and diagnostic-only evidence proposed for review. Bias-step coverage and physical readiness remain open. [Reliability evidence](../validation/b4_refinement/reliability/README.md). |
| B4-R3 | Exact-time motion history and relative uncertainty | Offline evaluation complete. Conditional synthetic readiness only. Original accuracy gates and physical timing/uncertainty remain open. [History evidence](../validation/b4_refinement/motion_history/README.md). |
| B3-R2 | Synthetic LiDAR deskewing | Offline investigation complete. Archived motion-induced misses recovered. Zero false CLEAR, relative uncertainty and physical readiness remain open. [Deskew evidence](../validation/b3_refinement/deskew/README.md). |
| B5 | Visualization and validation | Concurrent synthetic demonstration and recovery audit. See the [B5 report](../validation/b5/README.md) and [integration handover](../validation/b5/HANDOVER.md). |
| B5-R1 | Clock synchronization and concurrent runtime stability | Short system-time concurrency improved with separate camera observation. Recurrent host clock divergence blocks sustained qualification. Guarded stationary clock jumps recovered. See the [runtime study](../validation/b5_refinement/runtime_stability/README.md) and [B6 runtime supplement](../validation/b5_refinement/runtime_stability/HANDOVER.md). |
| B6-P | Standalone simulation integration preparation | Installed launch, reviewed YAML, input checker and external-input smoke. See the [simulation integration guide](SIMULATION_INTEGRATION.md). |
| B6 | Member A integration | Pending |
| B7 | Final validation and handover | Pending |

## Fixture design

The navigation package now declares the mock's runtime and test dependencies and registers the independent `b1_sensor_mock`. The `core` namespace contains the ROS-independent lane detector. Fixture settings are immutable Python `Rig` defaults. Use `dataclasses.replace(Rig(), ...)` to vary settings in offline calls. Matplotlib is used only for the optional figure export.

| Sensor | How the fixture works | Provenance and limits |
| --- | --- | --- |
| Camera | Projects dark tape polygons on a flat floor through a pinhole camera. The optical axes are right, down and forward. Physical lane offsets, yaw, intrinsics and extrinsics are stored separately from the images. | URDF camera translation and pitch. Provisional 640×480, 30 Hz, 60° horizontal FOV, square pixels, zero distortion, 15.5 mm base origin height derived from nominal wheel contact, and 19 mm tape. The 0.40 m course width defaults to tape center spacing. Select `inner_edges` if measured between the inside tape edges. Confirm actual floor height, camera and measurement convention. |
| LD06 | Casts a ray for each angle and chooses the nearest visible circle intersection. Continuous clearance is computed from circle and corridor geometry and can differ slightly from a sampled hit. | URDF mount. Nominal B1 specification of 0.02–12 m, 360°, 4500 measurements/s and 10 Hz yields 450 rays and 0.8° spacing with no duplicated endpoint. Synthetic +Inf means no hit up to max range. NaN and finite out-of-range measurements are deliberately malformed samples. Footprint, margin and horizon are provisional and configurable. Circles model a single horizontal scan slice. |
| Wheels | Samples signed joint positions for stationary, straight, spin and circular trajectories. The same path has different axle and base coordinates during rotation. | URDF geometry and mesh radius 0.034 m, track 0.18850 m, base 0.057226 m forward of axle, left sign −1 and right +1. Provisional 50 Hz. Disable quantization with zero ticks per turn or set a resolution and optional wrapping. No slip is modeled. |
| BMI160 | Samples yaw rate, specific force, and optional seeded Gaussian noise and bias. In the level, aligned IMU frame the stationary reading is +9.80665 m/s² on z. The fixture adds lateral acceleration at the axle and centripetal acceleration due to the IMU's 3D mounting lever arm under constant yaw rate. | URDF IMU mount. Provisional 100 Hz. The BMI160 has an accelerometer and gyro, and raw orientation is unavailable. Analytic orientation is evaluation truth. Motion is level and piecewise constant for each scenario. Startup acceleration, roll and pitch are outside this fixture. |

References include the [supplied LD06 datasheet](https://www.debix.io/Uploads/Temp/file/20220921/LDrobot_LD06_Datasheet.pdf) (unavailable during this audit, so the fixture uses the supplied B1 nominal values), the [Bosch BMI160 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi160-ds000.pdf) and the [exported URDF](../URDF_Files_Autonomous/urdf/URDF_Files_Autonomous.urdf).

Lab 1 motivates the separate publishers, typed ROS messages and installed console script. Lab 3 motivates the intrinsics, extrinsics and calibrated image pair. Localization Lab 1 motivates reproducible noise models and separate prediction/measurement data for later fusion. Localization Lab 2 motivates using a static TF chain and explicit axle/base transforms. Jazzy supports these tests directly. The implementation environment lacked `rosdep`. The mocks replace the Harmonic bridge in this test path, so bridge behavior is an integration check.

## Run from the repository root

```bash
# Offline, with NumPy, OpenCV and pytest available
PYTHONPATH=src/mct443s_navigation python3 -m pytest -q src/mct443s_navigation/test

# Representative figures and geometry, with Matplotlib available
PYTHONPATH=src/mct443s_navigation python3 -m mct443s_navigation.fixtures.render_report validation/b1

# Install the Jazzy Cyclone DDS middleware if it is absent
sudo apt install ros-jazzy-rmw-cyclonedds-cpp

# Build and source the workspace
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mct443s_navigation
source install/local_setup.bash
# Use the project host's verified configuration for independent tests
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 pkg executables mct443s_navigation
python3 src/mct443s_navigation/test/ros_smoke.py

# Interactive bench publisher, after the smoke test exits
ros2 run mct443s_navigation b1_sensor_mock --ros-args \
  -p camera_scene:=two_lanes -p lidar_scene:=multiple -p motion_scene:=rotation
```

Use domain 91 for this independent test and confirm it is free on the subnet. Apply the same settings to both processes. Coordinate middleware, discovery settings and the domain ID before integrating with simulation or hardware. The mock publishes only under `/b1_mock/` plus `/tf_static` with prefixed frames. It is absent from production bringup. Camera and scan repeat static scenes. Wheel and IMU streams share an epoch and emit one two-second trajectory, then stop so freshness handling can be tested. Start subscribers first. Restart the mock to repeat the motion. The mock uses the local ROS clock by default and does not publish `/clock` or estimated/ground-truth odometry.

See the [interface proposal](perception-interfaces.md) and [validation evidence](../validation/b1/README.md).

See the [B2 lane detector](lane-detection.md) for design, parameters and validation.
The [B2-R1 experiment](../validation/b2_refinement/lookahead/README.md) records the nominal lookahead sweep, calibration perturbations, and hypothetical camera comparisons.
The [B2-R2 experiment](../validation/b2_refinement/lighting/README.md) records the lighting method comparison and decisions D15–D19.
The [B2-R3 investigation](../validation/b2_refinement/performance/README.md) records ROS 2 timing, frame retention, clock behavior and decisions D20–D24.

## Coordination before integration

The selected physical camera is the official Raspberry Pi Camera Module V2 with the Sony IMX219. Its nominal manufacturer horizontal FOV is 62.2°. Physical capture provisionally targets 640 × 480 at 30 FPS. The reviewed synthetic configuration uses the existing 640 × 480 camera matrix and 60° horizontal FOV. Measure effective FOV after selecting the driver mode, crop and scaling. The [B5 camera checklist](../validation/b5/HANDOVER.md#physical-camera-calibration-checklist) records the remaining measurements.

Member A should confirm calibration, optical and LiDAR mounts, ground plane, scan timing and no-return behavior, ROS bridge QoS and clock, wheel signs in forward motion, and separate truth/odometry roles. Confirm encoder resolution and wrapping, effective wheel radius, footprint, and IMU rate, noise and bias with modeling or hardware. Planning and control should approve the lane measurement convention, sign and lane ordering, distance reference, forward corridor, update deadlines, and handling of unknown or stale data before custom interfaces are implemented.
