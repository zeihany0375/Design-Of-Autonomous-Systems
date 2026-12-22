# Live bench viewers

Small test tools: run one on the Pi, open the page from a laptop on the same network.
They are not part of the robot software. Each stops by itself after 10 minutes (`calib_view.py`: 20).

| Script | Port | Needs | Shows |
|---|---|---|---|
| `camera_view.py` | 8080 | the camera free (no `vision_camera` running) | MJPEG live view from `rpicam-vid`, newest frame only, so a slow link drops frames instead of lagging |
| `lidar_view.py` | 8081 | `lidar_bench.launch.py` running | `/scan` drawn in the robot frame (front up, left left) with the nearest point |
| `imu_view.py` | 8082 | `imu_bench.launch.py` running | Heading dial and yaw rate in the robot frame; keep the robot still for the first 3 s (gyro bias) |
| `calib_view.py <folder>` | 8083 | `vision_camera` running with `-p collect_calibration:=true` | Chessboard capture for `calibrate_vision fit`: live view with the detected board, outlines of saved poses, a Save button that stores the raw frame only when the full board is detected. Preview runs at ~5 Hz on purpose (the fanless Pi overheats at 30 Hz); saved frames are full quality |

```bash
source /opt/ros/jazzy/setup.bash && source ~/mct443s_ws/install/setup.bash && source ~/mct443s_ws/env.sh
python3 hardware/tools/imu_view.py     # then open http://<pi-address>:8082
```

The ROS-based viewers handle Ctrl-C through rclpy; if one keeps running, stop it with `kill <pid>`.
