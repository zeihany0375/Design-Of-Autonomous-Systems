> Superseded on this branch. The JSON development topics were replaced by the messages in `src/amr_msgs`. See [architecture.md](architecture.md).

# ROS 2 perception interfaces — proposal pending planning and control approval

Frames use metres, radians, +x forward, +y left and +z up for the body, with positive yaw counterclockwise. Camera optical axes are right, down and forward. Use acquisition stamps and one ROS time base. Consume simulation time from `/clock` with `use_sim_time`. Clear state on backward time jumps. Match calibration and transforms to the acquisition time. Do not refresh stale source stamps.

| Production topic | Standard type | Publisher and interpretation |
| --- | --- | --- |
| /camera/image_raw | sensor_msgs/msg/Image | Camera bridge or driver. Optical frame, acquisition stamp, declared encoding. |
| /camera/camera_info | sensor_msgs/msg/CameraInfo | Camera bridge or driver. Same optical frame and resolution, matched stamp for per-frame calibration. |
| /scan | sensor_msgs/msg/LaserScan | LiDAR bridge or driver. Sensor frame, first-ray stamp, radian angles, metre ranges and second timing. Confirm physical no-return conventions. |
| /imu/data | sensor_msgs/msg/Imu | IMU bridge or driver. Sensor frame, rad/s, m/s², covariance and orientation availability. Raw BMI160 uses orientation_covariance[0] = -1. |
| /joint_states | sensor_msgs/msg/JointState | Joint feedback bridge or driver. Match by name, position in rad, velocity if available in rad/s. Forward left position decreases and forward right increases for the exported axes, pending sign confirmation. |
| /clock | rosgraph_msgs/msg/Clock | Simulator or clocked replay, one source per graph. |

Streaming inputs use volatile best-effort keep-last 5 as the bench default. Confirm offered QoS and clock policies at integration. If publishing calibration once, agree on reliable transient-local depth 1 on both ends.

| Output | Proposal and ownership |
| --- | --- |
| /lane_info | Member B lane node. `LaneInfo` holds `std_msgs/Header header`, `bool valid`, `float32 lookahead_m`, and `LaneEstimate[] lanes`. Each entry has `float32 left_y_m, right_y_m, center_y_m, heading_error_rad` and `bool left_observed, right_observed`. Entries are ordered left to right. Positive center offset is left and positive heading points counterclockwise from base +x. Use image stamp and base_link frame. Invalid means empty lane array. |
| /obstacle_info | Member B obstacle node. `ObstacleInfo` holds `std_msgs/Header header`, `uint8 corridor_state` (UNKNOWN=0, CLEAR=1, BLOCKED=2), `bool distance_valid`, `float32 nearest_clearance_m`. Clearance is forward distance from the front footprint edge to the nearest supported in-corridor hit. Use NaN if unavailable. Distance describes the current scan while state may be temporally confirmed. Use scan stamp and base_link frame. Invalid coverage or transforms imply UNKNOWN if blockage cannot be established. |
| /odom | Member B estimator and sole agreed odom → base_link TF source. `nav_msgs/msg/Odometry` carries state time, odom frame for position and quaternion, base_link child frame for m/s and rad/s twist, and covariances. Stop fresh outputs when wheel input expires. Report degraded IMU fallback and initialization through diagnostics. Simulator truth gets a separate evaluation-only topic. |
| /lane_debug/image | Member B lane node. `sensor_msgs/msg/Image`, bgr8, preserve camera optical frame and source stamp. |

Use reliable volatile keep-last 5 for lane, obstacle and odometry outputs and best-effort volatile depth 1 for debug images. Consumers expire observations using configured maximum ages based on confirmed sensor rates. Expired lane data are invalid, expired corridor data are unknown, and expired odometry is unavailable. B1 registers no custom messages and uses standard input messages for the mocks.

## B2 development transport

The shared production `/lane_info` contract remains a proposal. B2 exposes debug imagery on `/lane_debug/image` and an opt-in, temporary `std_msgs/msg/String` adapter on `/b2_dev/lane_info` for independent end-to-end verification. The JSON object has `header.stamp.sec`, `header.stamp.nanosec`, `header.frame_id`, `valid`, `lookahead_m`, `lanes` and a development-only `reason` string. The lane entries follow the table above. The adapter uses reliable volatile depth 5. On expiry it emits one invalid transition with the previous source header and an empty array. Geometry consumers should expire data even if they miss the transition. The adapter defaults to disabled. The B2 node does not advertise `/lane_info`.

## B3 development transport

The shared production `/obstacle_info` contract remains pending. The node uses an opt-in reliable volatile depth-five JSON adapter on `/b3_dev/obstacle_info`. It preserves the scan source stamp and reports geometry in configured `base_link`. JSON uses `null` when `distance_valid=false`. Optional observation and per-scan cluster diagnostics are development fields. Stale observations transition to UNKNOWN with the previous source stamp. Unknown no-return semantics disallow interpreting infinity as observed free space. See the [B3 handover](obstacle-detection.md).

B3-R1 adds development-only `uncertain_obstacle_present`, `uncertain_clearance_valid`, `nearest_uncertain_clearance_m`, `uncertain_surface` and `uncertain_evidence_source`. They describe the nearest unconfirmed measured corridor or footprint point from the current scan. The distance and surface are null when unavailable. Confirmed clearance retains its original semantics when a nearer uncertain point is also present.


## B4 implementation

`state_estimation` uses `/joint_states` and `/imu/data` with source-time IMU TF. The independent graph publishes `/b4_dev/odom` in prefixed frames and `/b4_dev/diagnostics`. Standard `Odometry` pose uses the parent frame and twist uses the body child frame. Positive lateral velocity is left, including the axle offset contribution during rotation. TF is opt-in. Production mode, TF ownership, timestamp deadlines and downstream responses remain integration decisions. Diagnostic validity takes precedence over cached pose or twist. Unavailable forward velocity requires an explicit unavailable state. See the [B4 handover](state-estimation.md).

## B3-R2 timing findings

The experimental Cartesian representation retains ray index, original measured range, corrected origin and corrected direction. It has no shared ROS topic or message. Any integration proposal must confirm the physical first-ray acquisition stamp, per-ray increment and ordering, no-return encoding, clock and mount. State source stamps and state publication availability are distinct requirements. [B3-R2 handover](../validation/b3_refinement/deskew/README.md).

## B5 development graph

The [B5 interface inventory](../validation/b5/HANDOVER.md#implemented-development-interfaces) records the actual development topics, payloads, QoS, timestamps and validity semantics under `/b5_demo/`. Shared production contracts remain open for coordination.
