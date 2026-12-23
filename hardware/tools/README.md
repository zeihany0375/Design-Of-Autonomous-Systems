# Live bench viewers

Small test tools: run one on the Pi, open the page from a laptop on the same network.
They are not part of the robot software. Each stops by itself after 10 minutes (`calib_view.py`, `lane_view.py`: 20).

| Script | Port | Needs | Shows |
|---|---|---|---|
| `camera_view.py` | 8080 | the camera free (no `vision_camera` running) | MJPEG live view from `rpicam-vid`, newest frame only, so a slow link drops frames instead of lagging |
| `lidar_view.py` | 8081 | `lidar_bench.launch.py` running | `/scan` drawn in the robot frame (front up, left left) with the nearest point |
| `imu_view.py` | 8082 | `imu_bench.launch.py` running | Heading dial and yaw rate in the robot frame; keep the robot still for the first 3 s (gyro bias) |
| `calib_view.py <folder>` | 8083 | `vision_camera` running with `-p collect_calibration:=true` | Chessboard capture for `calibrate_vision fit`: live view with the detected board, outlines of saved poses, a Save button that stores the raw frame only when the full board is detected. Preview runs at ~5 Hz on purpose (the fanless Pi overheats at 30 Hz); saved frames are full quality |
| `lane_view.py <calibration.yaml> [--h m] [--tilt deg] [--yaw deg]` | 8084 | `vision_camera` running with the calibration | Live view with a projected floor grid (0.1 m steps) and the edges of a 0.40 m lane for the given camera height/tilt/yaw (changeable in the page). `/snapshot.png` gives the raw frame |
| `detect_view.py` | 8085 | `vision_bench.launch.py` running | What the robot's lane detection sees, with its result in numbers. Save the view from 3 or more robot positions to calculate the camera tilt, sideways lean, yaw and height for `robot_geometry.yaml` |
| `obstacle_check.py` | - | `robot.launch.py task:=task2` running, robot in the lane, motor battery off | One line with the state of each lane (FREE, BLOCKED, cannot see) and the distance to the box. Boxes must be taller than 15 cm, the LiDAR looks 13 cm above the floor |
| `turn_check.py` | - | `robot.launch.py` or `imu_bench.launch.py` running, motor battery off | Turn the robot 90 deg left by hand: the gyro and the wheels must both show about +90 deg |
| `tape_pose.py [--lane m]` | - | `lane_view.py` running, robot in a straight taped lane | Measures camera height, pitch, yaw and lateral offset from the two tape lines; writes `tape_fit.png` showing the pixels used |

```bash
source /opt/ros/jazzy/setup.bash && source ~/mct443s_ws/install/setup.bash && source ~/mct443s_ws/env.sh
python3 hardware/tools/imu_view.py     # then open http://<pi-address>:8082
```

The ROS-based viewers handle Ctrl-C through rclpy; if one keeps running, stop it with `kill <pid>`.
