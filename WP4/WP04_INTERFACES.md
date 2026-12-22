# WP04 interfaces: topics, frames, timing and requests

This page defines everything the WP04 controller node `path_tracking_controller` exchanges with
the other work packages. It is for WP01 (perception and simulation), WP03 (planning and state
machine) and WP05 (hardware). Only standard ROS 2 messages are used. The last section lists what
WP04 needs from each work package, plus problems found in the team packages.

## Topics

| Topic | Type | Owner → user | Meaning and units |
|---|---|---|---|
| `/lane/pose` | geometry_msgs/PoseStamped | WP01 → WP04 | `header.stamp` = **image capture time**. `position.y` = lateral offset of the robot from the centre of the lane it sees [m, left +]. Orientation yaw = heading relative to the lane [rad]. `position.x` = look-ahead distance $L$ of the measurement [m]; 0 = at the axle, otherwise WP04 uses $y_{axle} = y - L \sin\psi$. Publish only valid measurements. |
| `/joint_states` | sensor_msgs/JointState | WP01 sim / WP05 → WP04 | wheel `velocity` [rad/s]. Joint names and signs are set in `controller.yaml`. $v = r_{enc}(\omega_R + \omega_L)/2$ |
| `/imu/data` | sensor_msgs/Imu | WP01 sim / WP05 → WP04 | `angular_velocity.z` = yaw rate $\Omega$ [rad/s] |
| `/battery/state` | sensor_msgs/BatteryState | WP05 → WP04 | `voltage` [V], used for duty = $V / V_{bat}$ |
| `/planning/path_segments` | std_msgs/Float64MultiArray | WP03 → WP04 | `[x0, y0, psi0, then rows of 4: type, length, p1, p2]` in the track frame (m, rad). Type 1 straight; 2 arc (p1 = curvature [1/m]); 3 clothoid (curvature p1 → p2); 4 quintic lane change (length along the road, p1 = lateral shift [m], left +). A new message replaces the path; the speed profile is replanned from the robot's position. |
| `/task/state` | std_msgs/String | WP03 → WP04 | `IDLE`, `RUN` or `STOP`. RUN starts tracking and sets x = 0 (start line). STOP sets both motors to 0 V at once (emergency stop). IDLE pauses tracking. |
| `/motor/cmd_voltage` | std_msgs/Float64MultiArray | WP04 → WP05 | `[V_R, V_L]` [V] after protection |
| `/motor/cmd_duty` | std_msgs/Float64MultiArray | WP04 → WP05 | `[d_R, d_L]` = $V/V_{bat}$, clipped to [−1, 1]. Apply directly as pulse-width modulation (PWM). |
| `/control/diagnostics` | diagnostic_msgs/DiagnosticArray | WP04 | readable key/values at 10 Hz: `ros2 topic echo /control/diagnostics` |
| `/control/debug` | std_msgs/Float64MultiArray | WP04 | 100 Hz numeric log, layout below |

Without a path from WP03, the node builds the straight start-lane path itself (`default_path: true`).

## /control/debug layout

| Index | Value | Unit |
|---|---|---|
| 0 | controller time $t$ | s |
| 1 | lateral error $e_y$ | m |
| 2 | heading error $e_\psi$ | rad |
| 3 | speed error $e_v$ | m/s |
| 4 | yaw-rate error $e_\Omega$ | rad/s |
| 5–9 | predicted pose and speeds $x, y, \psi, v, \Omega$ at $t + T_{act}$ | m, m, rad, m/s, rad/s |
| 10 | reference speed $v_{ref}$ | m/s |
| 11 | path curvature $\kappa$ | 1/m |
| 12, 13 | motor voltages $V_R$, $V_L$ | V |
| 14 | a protection limit was active (1) or not (0) | – |
| 15 | camera age (time since the last capture) | s |
| 16 | compute time of the step | s |

## Frames

- **Track frame.** x runs along the road from the start line, y is lateral (left +), $\psi$ is the
  heading. In Task 1, y = 0 is the lane centre. In Task 2, y = 0 is the road centre line, the right lane
  is at y = −0.2 m and the left lane at +0.2 m.
- **Pose estimate.** Encoder speed $v$ and IMU yaw rate $\Omega$ propagate the pose. Each camera
  measurement corrects y and $\psi$ at its own capture time. x comes from odometry only, because the
  camera cannot see it.
- **Lane identity.** The camera reports the offset to the lane it sees. WP04 adds that offset to the
  lane centre nearest its predicted y, so WP01 does not need to know which lane it is in.
- **Gazebo.** The team worlds put the start line at $x_{gz} = -5$ m, so $x_{track} = x_{gz} + 5$ m.

## Timing

| Item | Value | Set in |
|---|---|---|
| Controller period $T_s$ | 10 ms (100 Hz) | `robot_params.yaml sample_time` |
| Camera rate / assumed delay | 30 Hz / 50 ms (stamp corrects any delay) | measured by WP01 |
| Encoder and IMU rate | ≥ 100 Hz | WP05 |
| Actuation delay $T_{act}$ | 10 ms (to be measured) | `controller.yaml actuation_delay` |
| Camera older than 0.3 s | pose from encoders and IMU only | `cam_timeout_dr` |
| Camera older than 0.6 s | controlled stop at $a_{max}/2$ | `cam_timeout_stop` |
| Encoder or IMU older than 0.1 s | output 0 V at once | `sensor_timeout` |
| 5 steps in a row over 10 ms | controlled stop | `overrun_limit` |

## What WP04 needs from the other work packages

**WP01 (perception, simulation)**
1. `/lane/pose` exactly as in the table above, stamped with the image **capture** time. The current
   detector publishes JSON text on `/b2_dev/lane_info` instead. Until it changes, the Gazebo runs use
   WP04's `fake_lane_sensor` (launch argument `lane_source:=fake`).
2. The measured camera latency (capture to publish), using the LED test in
   [docs/hardware_kit.md](docs/hardware_kit.md).
3. Gazebo robot: the DiffDrive plugin uses wheel radius 0.034 m, but the CAD gives 0.0325 m. Please
   confirm which one is right. With 0.034 m the encoder speed still reads 0.6 % below the true speed
   (measured over 6 runs), and this caused most of the Task 2 lateral error in Gazebo.
4. The Python scripts in `mct443s_simulation/scripts` fail with exit code 127 on a Windows checkout
   (CRLF line ends break the shebang). A `.gitattributes` line `*.py text eol=lf` fixes this. WP04 works
   around it with `prefix="python3"` in its launch file.

**WP03 (planning, state machine)**
1. `/planning/path_segments` in the format above, and `/task/state`.
2. Lane changes triggered by WP03's own sensors. WP04's `task2_ref_stub` is only a test stub.

**WP05 (hardware)**
1. A motor driver that applies `/motor/cmd_duty` [−1..1] to each wheel as PWM, **with no extra speed
   loop**. The controller already closes all loops.
2. `/joint_states` with wheel velocities from the encoders, `/imu/data`, and `/battery/state`.
3. The motor identification and calibration data from [docs/hardware_kit.md](docs/hardware_kit.md).
