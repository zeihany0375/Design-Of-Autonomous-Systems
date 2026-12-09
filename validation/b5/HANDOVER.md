# B5 integration handover

## Configuration inventory and camera characterization

The [generated manifest](config/hardware_and_baseline.json) records reviewed defaults from the B2, B3 and B4 core dataclasses and adapter timing parameters. B1 fixture geometry and camera calibration are listed under synthetic settings. B5 adds seeded IMU noise, a 0.018 rad/s yaw bias and synthetic quantization of 600 ticks per turn. The experimental settings, integration agreements and physical measurements have separate entries.

| Configuration | Values and provenance |
| --- | --- |
| Confirmed robot camera | Official Raspberry Pi Camera Module V2, Sony IMX219 CMOS. Project hardware selection identifies the sensor variant. [Supplier listing](https://www.ram-e-shop.com/ar/shop/rpi-v2-camera-raspberry-pi-camera-module-v2-official-8-mp-hd-imx219-official-6887) |
| Manufacturer specifications | 8 MP, 3280 × 2464 px, 62.2° horizontal and 48.8° vertical nominal FOV, 3.04 mm focal length, F/2.0, 1.12 µm pixels, 3.68 × 2.76 mm image area, adjustable manual focus, CSI, approximately 25 × 24 × 9 mm. Raspberry Pi also documents an IMX355 variant, so record the sensor identifier when bringing up or replacing the selected module. [Raspberry Pi hardware specifications](https://www.raspberrypi.com/documentation/accessories/camera.html#hardware-specifications) |
| Reviewed B2 synthetic regression | 640 × 480 at nominal 30 Hz, 60° horizontal FOV, focal lengths 554.2563 px, principal point (319.5, 239.5) px and zero distortion. URDF-derived camera translation (0.10125, 0, 0.044742) m and downward pitch 0.32412 rad. Floor z = −0.0155 m in the base frame. Threshold 100, lookahead 1.10 m, opening and closing disabled, lane width 0.40 m tape center to center and tape width 0.019 m. |
| Provisional physical processing | 640 × 480 at 30 FPS. The effective FOV depends on the selected sensor mode, crop and scaling. Use measured intrinsics for that mode. Keep the archived synthetic matrix and 60° fixture FOV for regression. |
| LiDAR fixture and B3 | URDF-derived translation (0.07822, 0, 0.1003) m. 450 rays at 0.8° spacing, nominal 10 Hz, 0.02–12 m. Ray zero starts at −π. First-ray stamp and 0.1/450 s ray increment accompany rolling scans. B3 uses a single pose. Operational no-return policy is UNKNOWN. Footprint x −0.12 to 0.15 m, y ±0.115 m, side margins 0.04 m, horizon 4 m beyond the front. Weak confirmation 2 scans, clear release 3 scans, stale limit 0.30 s. |
| Motion fixture and B4 | Nominal wheel radii 0.034 m, track 0.1885 m, base 0.057226 m ahead of axle, forward signs left −1 and right +1. IMU translation (−0.00057449, 0.00023966, 0.07543) m. Wheels 50 Hz and IMU 100 Hz. M2, 2 s stationary gyro calibration, 20 ms wait, 25 ms gyro bracket, 100 ms wheel and 50 ms IMU freshness, 2 s history with 40 ms maximum interpolation gap. |

### Physical camera calibration checklist

- [x] Record the selected module and sensor identity and the nominal manufacturer specifications.
- [ ] Confirm the Raspberry Pi driver, sensor mode, crop, scaling, encoding and per-frame CameraInfo association at the provisional output resolution.
- [ ] Set and record focus at representative lane distances. Record exposure and gain behavior and settle times under lighting transitions.
- [ ] Measure focal lengths and principal point of the actual delivered image, distortion coefficients and effective horizontal and vertical FOV in the selected mode. Record repeatability and reprojection error with the calibration data.
- [ ] Measure optical center height, translation and pitch, yaw and roll in the assembled robot. Verify the optical-frame transform and ground-plane assumptions under representative loading.
- [ ] Measure actual acquisition frequency and jitter, source timestamp semantics, acquisition delay and delivery latency on the Raspberry Pi.
- [ ] Validate physical lighting robustness against dim, uneven, glare, shadow, blur and low-contrast lane imagery with threshold 100 and the reviewed geometry. Record lane availability, geometric error and deadline compliance.

The identity check is complete. Physical calibration and deployment acceptance require the measurements above. Also measure LD06 range limits, mount and no-return semantics, effective wheel radii and track, encoder resolution/wrap/signs, IMU alignment, noise and bias, and target CPU, memory, thermals and timing.

## Implemented development interfaces

Topic names below use the `/b5_demo/` prefix unless shown as absolute. Body axes are +x forward, +y left, +z up. Positive yaw is counterclockwise. Optical axes are right, down and forward. Streaming input QoS is volatile best effort, keep-last 5. R5 denotes reliable volatile keep-last 5. The monitor subscribes to every input and primary output. The publisher-to-consumer relationships below describe the independent bench graph.

| Topic | Message, source and consumers | Stamp, fields and validity |
| --- | --- | --- |
| `camera/image_raw`, `camera/camera_info` | `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo`. Optical replay → B2, 30 Hz each. | Same optical frame and acquisition stamp. bgr8 image, dimensions and pinhole K, D, R, P. B2 requires exact pairs and source-time TF. |
| `scan` | `sensor_msgs/msg/LaserScan`. Optical replay → B3 and RViz, 10 Hz. | LiDAR frame, first ray, angles in rad, range in m, scan timing in s. Insufficient verified coverage yields UNKNOWN. |
| `joint_states` | `sensor_msgs/msg/JointState`. Motion replay → B4, 50 Hz. | Base frame, acquisition stamp, named wheel joint positions in rad. Replay omits velocities. Position gaps may invalidate translation. |
| `imu/data` | `sensor_msgs/msg/Imu`. Motion replay → B4, 100 Hz. | IMU frame, acquisition stamp, rad/s and m/s². Orientation is unavailable, indicated by covariance element zero set to −1. |
| `lane_info` | `std_msgs/msg/String` with development JSON. B2 → monitor, up to 30 Hz, R5. | Image stamp and base frame. `valid`, `lookahead_m`, `lanes`, `reason`. Lane entries have left/right/center offsets in m, heading error in rad and boundary observation flags. Invalid uses an empty array. The freshness notification reuses the last stamp. |
| `obstacle_info` | `std_msgs/msg/String` with development JSON. B3 → monitor, up to 10 Hz, R5. | Scan stamp and base frame. Confirmed and instantaneous corridor state, reason, coverage and unknown angular gap, overlap, surface, confirmed/uncertain validity and clearances in m, scan timing and B5 timing fields. Unavailable distances are JSON null. The watchdog uses the previous source stamp and marks the result UNKNOWN. |
| `odom` | `nav_msgs/msg/Odometry`. B4 → monitor and RViz, up to 50 Hz, R5. | Wheel-derived state stamp, odom pose in m and quaternion, base-frame twist in m/s and rad/s, nominal pose and twist covariances. B4 publishes valid motion output and may publish degraded wheel-only output. Consume diagnostic validity and enforce freshness. |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray`. B4 → monitor, nominal 20 Hz plus status changes, R5. | Heartbeat time. Status, reason, pose/twist validity, sensor availability and ages, bias, history bounds, last valid pose and timing. Diagnostic values use JSON scalars. |
| `lane_debug/image` | `sensor_msgs/msg/Image`. B2 → monitor and RViz when debug enabled, best effort depth 1. | Source optical stamp and frame, bgr8 overlay of processed lane evidence. Inspect geometry validity separately when a frame is stale, rejected or missing. |
| `obstacle_debug` | `visualization_msgs/msg/MarkerArray`. B3 → monitor and RViz when debug enabled, reliable depth 1. | Scan stamp and base frame. Reviewed footprint, corridor and detected evidence. Inspect state and distance validity alongside marker evidence. |
| `clock` | `rosgraph_msgs/msg/Clock`. Motion replay → B5 processes in the opt-in clock-reset trial, reliable depth 10. | ROS clock time in s and ns. One publisher, paced independently of its own ROS clock. The primary replay uses system time. |
| `estimated_path`, `reference_path` | `nav_msgs/msg/Path`. Monitor → RViz when enabled, R5, approximately 10 Hz while odometry is available. | Odom-frame display coordinates. Estimated samples come from actual odometry. The reference uses the independent fixture evaluated at the corresponding time. Both paths stop updating when odometry stops. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage`. B4 owns dynamic `b5_demo/odom → b5_demo/base_link`. Optical replay owns sensor transforms. Standard TF QoS, including transient local for static transforms. | All child frames are prefixed. S06 supplies camera extrinsics dynamically to exercise an interruption. Ground truth publishes no TF. The display uses the footprint and three sensor frames. |

Exact-time history remains a B4 development callable, optionally available via the B4 query/result transports outside the B5 graph. The caller requests start/end source times in s and gets pose/relative motion, validity and reason in the documented local frame and units. Verify allowed wait, interpolation and covariance use before adoption. Shared custom lane, obstacle and motion interfaces are proposals. [B4 history evidence](../b4_refinement/motion_history/README.md) · [Shared interface proposal](../../docs/perception-interfaces.md)

## Member A checklist before B6

| Item | Status and verification needed |
| --- | --- |
| Geometry and TF | Verified independently with prefixed fixture frames and odom/TF pairs. Verify exported-frame compatibility and camera optical axes in Gazebo. Agree on robot state publisher, static sensor TF and sole odom-to-base TF authorities. |
| Camera and ground plane | Verify bridge image/CameraInfo stamps, dimensions, resolution and optical frame in simulation. Confirm ground height, tape-width convention and mount. Physical camera characterization follows the checklist above. |
| LiDAR | Check range limits, angle sign, spacing, order, first-ray timestamp, per-ray timing and no-return encoding. Agree on UNKNOWN and stale behavior. Keep deskewing offline. |
| Encoders and IMU | Confirm wheel names, signs, positions, wrap and actual rates. Verify IMU axes, gravity and unavailable orientation. Agree on a stationary calibration period and startup/fallback behavior. |
| Clock, bridge and packages | Agree on domain, middleware, QoS, dependencies and bridge topic map. Verify a single simulation clock, common `use_sim_time`, paused clock behavior, reset recovery, and isolation from unrelated traffic. |
| Ground truth and acceptance | Agree on separate evaluation topics and on how to compare metrics against independent truth without any detector, estimator or TF depending on it. Rerun historical failure cases in integrated simulation, then on physical hardware as applicable. |

## Planning and control checklist

- Agree on lane ordering, body-frame signs, the 1.10 m lookahead, observed-boundary flags, ambiguity handling and the response to missing or stale lanes. Planning owns target-lane selection.
- Treat UNKNOWN separately from CLEAR. Agree on clearance measured from the footprint front, separate uncertain evidence, and state/clearance age. Budget nominal confirmation/release delays of one/two scan intervals in addition to acquisition and delivery.
- Agree on usable odometry and twist validity, degraded IMU behavior, lost-translation handling, restart policy and downstream response to stale pose or covariance. A recovered encoder stream alone does not restore lost displacement.
- Finalize message schemas, deadlines, fail-safe behavior and topic/TF ownership jointly before adopting shared interfaces.
