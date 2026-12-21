# MCT443s | Explaining the live robot

Start the course using [run_simulation.txt](../run_simulation.txt). The [acceptance report](../FINAL_REPORT.md) links each measurement to the saved data. The normal demo uses Gazebo physics and the live ROS graph throughout.

## What runs where

| Publisher or process | Interface | Purpose |
|---|---|---|
| Gazebo Harmonic | Gazebo Transport | Integrates a 1 ms physics step, wheel contacts, DiffDrive and synthetic sensor observations |
| ros_gz_bridge | /clock · rosgraph_msgs/Clock | Single simulation time source. Converts raw IMU, scan, joint and image messages and relays commands to Gazebo |
| sensor_measurements | /joint_states · sensor_msgs/JointState | Reliable, volatile, 50 Hz. Samples /sim/joint_states/raw before optional encoder quantization |
| sensor_measurements | /imu/data · sensor_msgs/Imu and /scan · sensor_msgs/LaserScan | IMU_Link at 100 Hz and LiDAR_Link at 10 Hz from /sim/imu/raw and /sim/scan |
| Bridge or camera_measurements | /camera/image_raw · sensor_msgs/Image | Direct bridge when clean. With active camera effects, the bridge sends /sim/camera/image_raw to a separate measurement process |
| Bridge | /camera/camera_info · sensor_msgs/CameraInfo | 640 × 480, optical frame, 60° horizontal field of view. fx = fy = 554.256 px, cx = 320 and cy = 240 |
| robot_state_publisher | /tf and /tf_static · tf2_msgs/TFMessage | Wheel frames from joint angles and fixed transforms from the expanded URDF |
| /perception/lane_detection | /perception/dev/lane_info · std_msgs/String | Timestamped JSON with supported lanes, projected center, heading and validity in base_footprint |
| /perception/obstacle_detection | /perception/dev/obstacle_info · std_msgs/String | Timestamped JSON with observed corridor state, nearest front clearance and confidence checks |
| /perception/state_estimation | /odom · nav_msgs/Odometry, /tf and /perception/diagnostics · diagnostic_msgs/DiagnosticArray | M2 alone publishes the odom → base_footprint edge, estimated pose, twist, covariance and validity |
| task1_lane_test or task2_lane_test | /cmd_vel · geometry_msgs/Twist | One feedback controller sends forward speed and yaw rate through the ROS-to-Gazebo bridge |

ROS interfaces use the package/msg/type naming convention. Camera, calibration, IMU and scan use best-effort volatile sensor QoS. The clock uses clock QoS. Static transforms use transient-local durability. The graph has two legitimate dynamic TF writers with disjoint children. The recorder reads the auto_car model from Gazebo's dynamic_pose/info channel. No validation pose enters perception, M2 or steering.

[Task 1 RQT](../evidence/task1-rqt.svg) · [Task 2 RQT](../evidence/task2-rqt.svg) · [TF](../evidence/task2-tf.svg) · [Camera and scan](../evidence/sensors.png)

## Differential drive, inputs and outputs

Both simulated wheel axes point along +Y. Forward motion increases both continuous joint angles. The [simulation settings](../src/mct443s_simulation/config/gazebo_perception.yaml) set both signs to +1. Wheel radius r = 0.034 m and track b = 0.1885 m. The axle is base_footprint. The fixed base_link is 0.057226 m forward and 0.0155 m up. M2 uses zero output offset at the axle, so the transform applies the offset once.

For measured angle changes over Δt, dᵢ = r Δφᵢ, Δs = (dᵣ + dₗ)/2 and wheel yaw Δθw = (dᵣ − dₗ)/b. The inverse command is ωᵣ,ₗ = (v ± bω/2)/r. Encoder distance assumes rolling contact. Slip, effective radius and track errors can all break that assumption.

M2 integrates bias-corrected body gyro rate over the same wheel interval by trapezoidal quadrature. With a calibrated, bracketed gyro, Δθ = ∫(ωz − bias)dt. Otherwise the available wheel estimate carries initialization or degraded status. The controller requires VALID and full_pose_valid. The IMU axes are aligned here. The estimator still looks up the mounting rotation and rotates measurements and covariance.

The [arc update](../src/mct443s_navigation/mct443s_navigation/core/kinematics.py) uses h = Δθ/2 and a = Δs sin(h)/h with limit Δs at zero. The outputs are x′ = x + a cos(θ+h), y′ = y + a sin(θ+h), θ′ = θ + Δθ, v = Δs/Δt and ω = Δθ/Δt. There is no absolute correction of x or y.

## Probability and error sources

The [profiles](../src/mct443s_simulation/config/sensor_noise.yaml) use independent seeded random streams. Seed 443 is the default. Identical ordered inputs and settings reproduce the random sequence. Live scheduling can change which inputs arrive.

| Quantity | Baseline | Nominal | Stress |
|---|---:|---:|---:|
| Encoder counts per turn and M2 ticks | 0 | 600 | 600 |
| Gyro white σ per axis (rad/s) | 0 | 0.01 | 0.012 |
| Initial yaw bias (rad/s) | 0 | 0.018 | 0.022 |
| Gyro bias walk intensity (rad²/s³) | 0 | 1e−6 | 1.5e−6 |
| Acceleration σ (m/s²) | 0 | 0.025 | 0.035 |
| LiDAR σ (m) and dropout | 0, 0 | 0.01, 0 | 0.012, 0.2% |
| Image σ (8-bit levels) | 0 | 3 | 4 |

The [sensor models](../src/mct443s_simulation/mct443s_simulation/sensor_noise.py) add Gaussian white errors and a gyro bias increment with standard deviation √(q Δt). Encoder positions round to multiples of 2π/N, with no rounding at N = 0. IMU orientation covariance starts with −1 to indicate unavailable orientation. White variance augments gyro and acceleration covariance. LiDAR preserves positive infinity for no return. Corrupted invalid hits and dropouts use NaN. All scan rays share one snapshot.

Wheel variance is σᵢ² = (0.00015 m)² + (2πr/N)²/6 + k |dᵢ|. Omit the middle term for N = 0. The denominator 6 follows from differencing two independent uniform rounding errors. At N = 600 one count is 0.356 mm. The coefficient k has units of metres and is 0.004333312980244574 in the simulation settings. The value comes from nine matched reference/disturbed pairs with randomly distributed slip patches.

The wheel Jacobian has rows [½, ½] and [−1/b, 1/b]. It maps independent wheel variances into distance and yaw covariance. [M2](../src/mct443s_navigation/mct443s_navigation/core/estimation.py) uses the gyro yaw variance when fused, with gyro weight 1. The YAML alpha of 0.7 applies to other methods. The augmented state includes gyro bias. Covariance propagates as P′ = F P Fᵀ + G Q Gᵀ with bias process variance q_bias Δt, q_bias = 1e−6. The heading increment depends on bias through −Δt. More wheel uncertainty increases reported uncertainty. It cannot remove a systematic distance error.

[Alignment](../src/mct443s_navigation/mct443s_navigation/core/sensor_alignment.py) waits up to 20 ms for IMU alignment. The maximum IMU gap is 25 ms. Wheel and IMU freshness limits are 100 and 50 ms. A stale encoder stream invalidates pose. The 16-entry queue is bounded. [Calibration](../src/mct443s_navigation/mct443s_navigation/core/inertial.py) requires two continuous stationary seconds, wheel speeds ≤0.025 m/s, gyro residual ≤0.09 rad/s and gravity magnitude error ≤0.35 m/s², then checks sample spreads. Inspect bias_valid, gyro_weight, covariance_healthy, alignment_pending, rejected counts and discontinuities. A publishing odometry topic alone does not establish valid M2 fusion.

## How the robot decides

**Task 1.** The camera observes 19 mm tape on a 0.40 m lane. The detector projects image evidence using calibration and TF. The simulated threshold is 65 for Task 1 and 100 for Task 2. A fresh lane provides a target (x,y) at 1.1 m lookahead. [Steering](../src/mct443s_simulation/scripts/task1_lane_test.py) uses ω = clip(2vy/(x²+y²), ±0.5 rad/s). Nominal forward speed is 0.18 m/s. M2 progress projected onto the start heading sets slowdown and finish. Within the last 1.35 m, loss of the tape pair can use the last camera line transformed through the current pose. Stale data cannot authorize this fallback.

**Task 2.** The [switch controller](../src/mct443s_simulation/scripts/task2_lane_test.py) starts on the right at 0.22 m/s. LiDAR uses a front extent of 0.207226 m and half-width 0.115 m plus 0.04 m margin on each side. A blocked corridor at ≤1.00 m triggers a switch, with a too-close hold below 0.85 m when eligible. The robot must clear the corridor before another switch. Boxes are centered at 4 and 8 m. Their coordinates are absent from the controller.

At each update the controller transforms M2 pose into the camera-established lane frame, looks 0.36 m ahead, and uses u = clip((forward + 0.36)/0.95, 0, 1). The blend 3u² − 2u³ moves from the initial lateral coordinate to +0.40 or −0.40 m with zero endpoint slope. The target returns to robot coordinates for steering. Completion needs ≥0.95 m forward travel, lateral error <0.05 m, heading error <0.13 rad and fresh target-lane confirmation. The controller stops if confirmation is still absent after another 0.50 m. Both tasks stop at ≤8 mm estimated remaining progress. The 50 ms controller timer schedules feedback checks. Elapsed time never selects a lane or determines finish.

## Identification and limitations

[WheelSlip](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/wheel_slip/WheelSlip.cc#L287-L308) changes contact compliance in the [Xacro](../src/mct443s_description/urdf/simulation.urdf.xacro). Both directions use dimensionless compliance 2.0 in the severe experiment. The speed-dependent contact value is compliance × r|ωwheel|/4.6 N in m/(s·N). The nominal load approximates the static reaction per drive wheel. The reference omits this plugin.

For each truth arc, subtract measured wheel travel from Δs_truth ± b Δθ_truth/2. Sum signed residuals and absolute wheel exposure per trial. [B4](../validation/b4/motion_noise.py) subtracts reference residual variance from disturbed variance within matched groups. The nonnegative through-origin slope is max(0, ΣD Δvariance / ΣD²). Check mean error separately. Six matched straight pairs showed systematic losses of about 0.38, 0.68 and 1.19 m at wheel distances of 0.5, 1 and 2 m. The earlier [severe-slip pilot slope](../evidence/pilot/fit.json) is 3.33 × 10⁻⁶ m with a bootstrap interval including zero. Only two pairs per distance contribute. Changing k broadens covariance but cannot correct systematic slip. On held-out seed 901 M2 heading RMSE was 0.039° while position RMSE was 0.377 m. Camera steering can keep the car centered even as dead reckoning drifts. A follow-up study used random low-traction patches at 0.5 compliance, with three pairs per target distance. Its excess-variance fit has a bootstrap interval of 0.0000622 to 0.0047136 m and yielded the selected coefficient 0.0043333 m. Across three held-out trials, M2 kept identical pose estimates and improved terminal covariance consistency (mean NEES 463.75 to 6.73). Independent pose errors and correlations between wheel contacts still constrain the model. See [fit and residuals](../evidence/random-slip/fit.png).
