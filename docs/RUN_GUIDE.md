# MCT443s simulation and camera guide

Use Ubuntu 24.04 WSL2, ROS 2 Jazzy, Gazebo Harmonic and colcon. Run the following commands in Ubuntu Bash.

## 1. Build and source

On the existing computer:

```bash
cd ~/auto_ws/simulation
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to mct443s_simulation
source setup_integration.bash
ros2 pkg prefix mct443s_simulation
```

On a new computer, clone the final branch first.

```bash
git clone --branch hardware-architecture https://github.com/zeihany0375/Design-Of-Autonomous-Systems.git mct443s
cd mct443s
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to mct443s_simulation
source setup_integration.bash
```

The package prefix should point into your checkout's install directory. If the Gazebo window freezes on WSLg, the optional local display correction can be built with matching Gazebo Sim 8.15.0 development headers using `bash .task2_scene_clock/build.bash`. Source the setup script again.

## 2. Run the autonomous courses

Run one course at a time from the workspace root.

```bash
bash demo.bash task1
```

```bash
bash demo.bash task2
```

Allow the window to load and the gyro to calibrate. Task 1 follows the 10 m straight lane. Task 2 changes to the free lane whenever the LiDAR sees an obstacle in its own lane, and stops at the finish. Press Ctrl+C in the launch terminal to end the session.

The default noise profile is baseline. For noisy demonstrations:

```bash
bash demo.bash task2 --sensor-noise-profile nominal --sensor-noise-seed 443
bash demo.bash task2 --sensor-noise-profile stress --sensor-noise-seed 443
```

Other useful options:

```bash
bash demo.bash task2 --control hybrid              # LQR instead of pure pursuit
bash demo.bash task2 --obstacle-shift 0.8 -0.6     # move the two boxes along the track, in metres
ros2 run mct443s_simulation score_course.py task2  # headless run, scored with the true position
```

Choose one command per session.

## 3. Inspect the Gazebo camera

### Raw image inside Gazebo

1. Launch either course.
2. In the Gazebo window, open the plugin menu at the upper right.
3. Search for **Image Display** and add it.
4. Select `/mct443s/camera/image_raw` from the image topic dropdown.
5. Check the forward-facing camera image. The autonomous course camera is monochrome at 640 × 480 pixels. Lane tape and obstacles move as the car drives.

If the topic does not appear, look for the **Gazebo Transport partition** printed in the launch terminal. In a second terminal use the printed value instead of the example below.

```bash
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=mct443s_course_12345
gz topic -l | grep camera
gz topic -i -t /mct443s/camera/image_raw
```

Gazebo shows the raw simulated image. Sensor noise is injected after the bridge, so ROS may receive a different image during a noisy run.

### Image delivered to ROS 2

In another terminal:

```bash
cd ~/auto_ws/simulation
source setup_integration.bash
ros2 run rqt_image_view rqt_image_view
```

Choose `/camera/image_raw` in the topic dropdown. Use your cloned checkout's path if you are on a different computer. To check the camera calibration and topic delivery, run these commands in a sourced terminal:

```bash
ros2 topic info -v /camera/image_raw
ros2 topic echo /camera/camera_info --once
ros2 topic hz /camera/image_raw
```

Press Ctrl+C to stop the rate monitor. Acquisition is approximately 30 Hz in simulated time. Wall-clock delivery may be slower under WSL.

### Stationary camera inspection

Stop any running course, then start simulation without the autonomous controller:

```bash
source setup_integration.bash
ros2 launch mct443s_simulation simulation.launch.py world:=task1
```

Open Image Display in Gazebo or the ROS image viewer as above. The standalone launch defaults to RGB at 640 × 480. To inspect the same monochrome camera used during the courses, add the following argument:

```bash
ros2 launch mct443s_simulation simulation.launch.py world:=task1 camera_config:="$PWD/src/mct443s_description/config/camera_mono.yaml"
```

The raw Gazebo image topic, a ROS image publisher and the 640 × 480 standalone calibration were verified on this host.

## 4. Inspect RViz, RQT and estimated state

```bash
bash demo.bash task2 --with-tools
```

Gazebo shows the physical simulation. RViz shows the camera, LiDAR, TF, estimated odometry and robot model. RQT Graph shows node and topic communication. Refresh RQT when the controller starts. The extra viewers run with a reduced real-time factor.

In a second terminal, source the workspace and inspect:

```bash
ros2 topic list -t
ros2 topic echo /diagnostics --once
ros2 param get /state_estimation motion_noise_per_m
ros2 topic info -v /odom
ros2 topic hz /joint_states
```

M2 should report VALID after calibration. Expected simulation-time rates are wheel feedback and odometry 50 Hz, IMU 100 Hz, camera about 30 Hz and LiDAR 10 Hz.

## 5. Finish and restart

Press Ctrl+C in the launch terminal and wait for shutdown. Close optional viewers. Start the next course with a fresh command. Avoid a time-only Gazebo reset during driving.

## 6. Validation and reference material

- [All run commands](../run_simulation.txt)
- [Final acceptance report](../FINAL_REPORT.md)
- [TA technical notes](TA.md)
- [Teammate handover](HANDOVER.md)
- [Verified motion recordings](../evidence/recordings/MCT443s-motion.tar.gz)

From the sourced workspace root:

```bash
python3 -m pytest -q src/amr_*/test/test_*.py src/mct443s_simulation/test
```
