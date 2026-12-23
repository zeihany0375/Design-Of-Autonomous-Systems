# Architecture

The same nodes run on the robot and in Gazebo. Only the sensor and motor side changes.

```text
camera ── lane_detection ──── /lane_info ─────────┐
                                                  ├─ track_localization ── /track_state ──┐
wheels, IMU ── state_estimation ── /odom ─────────┘                            │          │
                                                                               │          │
LiDAR ── lane_occupancy ◄──────────────────────────────────────────────────────┘          │
              └── /lane_occupancy ── task_manager ── /path_reference ── motion_controller ◄┘
                                          ▲                                    │
                                   /start, /stop                /wheel_command, /cmd_vel
```

| Package | Node | Job |
| --- | --- | --- |
| amr_perception | lane_detection | Finds the tape and reports lane centre and direction |
| amr_perception | lane_occupancy | Says for each lane if it is blocked, clear or not visible, and how far it is free |
| amr_perception | obstacle_detection | Corridor straight ahead. Only started with `debug:=true`, for RViz |
| amr_localization | state_estimation | Odometry from wheel encoders and gyro |
| amr_localization | track_localization | Corrects the odometry with the camera (EKF), and tracks which lane the robot is in |
| amr_planning | task_manager | Decides when to start, change lane, stop and finish |
| amr_control | motion_controller | Follows the path. Pure pursuit or LQR |
| amr_hardware | vision_camera, esp32_bridge | Robot drivers |

In every package `core/` holds the algorithm without ROS, and the file next to it is the ROS node.

## Frames

`map` is the track: x along the course from the start line, y to the left, y = 0 at the centre of the rightmost lane.
`track_localization` publishes `map → odom`, `state_estimation` publishes `odom → base_footprint`.
`base_footprint` is on the floor under the centre of the drive axle.

## Two control setups

| `control:=` | Pi | ESP32 |
| --- | --- | --- |
| `speed_loop` (default) | Pure pursuit sends wheel speeds | Wheel-speed loop |
| `hybrid` | LQR sends wheel speeds and the motor voltage the model expects | The same loop, starting from that voltage |

Both use the message `WheelCommand`, so the ESP32 does not need to know which one is active.

## Where settings live

| File | Content |
| --- | --- |
| `amr_hardware/config/robot_geometry.yaml` | Robot size and sensor positions. `null` means not measured, and stops the launch |
| `amr_bringup/config/tasks/task1.yaml`, `task2.yaml` | Course rules, speed and lane-change distances |
| `amr_bringup/config/control_*.yaml` | Controller tuning |
| `amr_bringup/config/localization.yaml` | How much to trust camera and odometry |
| `amr_bringup/config/motor_model.yaml` | Motor model for `hybrid` |
| `mct443s_simulation/config/gazebo_robot.yaml` | The robot model in Gazebo |

No file contains an obstacle position, a number of lane changes or their direction.

## Wheels

`motion_controller` sends `/wheel_command` in rad/s for the left and right wheel. `esp32_bridge` turns
it into encoder counts per second for motors M1 and M2, using `robot_geometry.yaml`. The ESP32 runs the
speed loops and sends the counts back, which the bridge publishes as `/joint_states`. See the
[firmware README](../hardware/esp32_firmware/README.md) for the serial lines and the safety stops.
