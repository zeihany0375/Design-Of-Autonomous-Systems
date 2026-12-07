# B1 fixture validation

## Implementation environment

| Check | Result |
| --- | --- |
| Jazzy colcon build, installed mock registration, Python imports | PASS |
| Offline pytest | PASS, 12 tests covering pinhole projection, visibility of all intended stripes, ray geometry and invalid ranges, axle/base trajectories, wheel signs, IMU specific force and seeded reproducibility |
| Regenerate visual artifacts | PASS, regenerated figures and JSON matched the checked-in artifacts byte for byte in this environment |
| In-process ROS smoke test | PASS, subscriber received five input topics plus static TF and checked message values, matching camera stamps, units, wheel timing and optical-axis rotation |
| Cross-process ROS smoke test | FAIL in this environment. The installed publisher stayed running, but no messages arrived before timeout, including with an explicit localhost DDS peer. The sandboxed attempt denied UDP socket creation. |
| rosdep | BLOCKED, command unavailable on PATH. No system packages installed. |

## Project host verification

The following checks were run manually on the project host after sourcing ROS 2 Jazzy and the workspace.

| Middleware | Discovery | Check | Result |
| --- | --- | --- | --- |
| Fast DDS | LOCALHOST | Cross-process communication | FAIL |
| Fast DDS | SUBNET | Cross-process communication | FAIL |
| Cyclone DDS | SUBNET | Standard ROS 2 talker/listener | PASS |
| Cyclone DDS | SUBNET | B1 cross-process smoke test | PASS |

The passing B1 run used `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=91` and `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

```text
PASS: all five sensor topics and prefixed static TF
```

Domain 91 is reserved here for independent testing. Coordinate middleware, discovery settings and the domain ID with the simulation and integration team. The hardware assumptions listed in the development roadmap remain provisional.

These tests verify the fixtures and ROS message adapters. Production algorithm accuracy is evaluated in later stages.

- [Camera contact sheet](camera_contact.jpg) and the individual `camera_*.png` frames
- [LiDAR top views](lidar.png) with footprint, corridor, circle outlines and sampled returns
- [Motion plots](motion.png) with axle/base paths, joint angles, gyro rate, heading and speed
- [Geometry and calibration](geometry.json) with configuration and analytic endpoints
- [Reproduction commands](../../docs/perception-estimation.md#run-from-the-repository-root)

For the in-process transport check, source the same Jazzy and workspace setup files, then run `ROS_AUTOMATIC_DISCOVERY_RANGE=OFF python3 src/mct443s_navigation/test/ros_smoke.py --in-process`.
