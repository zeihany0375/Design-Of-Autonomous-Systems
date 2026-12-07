# B1 fixture validation

| Check | Result |
| --- | --- |
| Jazzy colcon build, installed mock registration, Python imports | PASS |
| Offline pytest | PASS, 12 tests covering pinhole projection, visibility of all intended stripes, ray geometry and invalid ranges, axle/base trajectories, wheel signs, IMU specific force and seeded reproducibility |
| Regenerate visual artifacts | PASS, regenerated figures and JSON matched the checked-in artifacts byte for byte in this environment |
| In-process ROS smoke test | PASS, subscriber received five input topics plus static TF and checked message values, matching camera stamps, units, wheel timing and optical-axis rotation |
| Cross-process ROS smoke test | FAIL in this environment. The installed publisher stayed running, but no messages arrived before timeout, including with an explicit localhost DDS peer. The sandboxed attempt denied UDP socket creation. Cross-process discovery remains unverified on the project host. |
| rosdep | BLOCKED, command unavailable on PATH. No system packages installed. |

These tests verify the fixtures and ROS message adapters. Production algorithm accuracy is evaluated in later stages.

- [Camera contact sheet](camera_contact.jpg) and the individual `camera_*.png` frames
- [LiDAR top views](lidar.png) with footprint, corridor, circle outlines and sampled returns
- [Motion plots](motion.png) with axle/base paths, joint angles, gyro rate, heading and speed
- [Geometry and calibration](geometry.json) with configuration and analytic endpoints
- [Reproduction commands](../../docs/perception-estimation.md#run-from-the-repository-root)

For the in-process transport check, source the same Jazzy and workspace setup files, then run `ROS_AUTOMATIC_DISCOVERY_RANGE=OFF python3 src/mct443s_navigation/test/ros_smoke.py --in-process`.
