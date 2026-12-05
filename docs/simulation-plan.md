# Gazebo simulation integration plan

The proposed starting environment is Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic through `ros_gz`. Record the versions used once the team has tested them. Motivon's Gazebo launch is a reference for robot spawning and topic bridging. Use project-specific track geometry, robot dimensions, and sensors. [Motivon launch source](https://github.com/mariam-mhmaa/Motivon/blob/93e840c43cf4fa7e285beafa10ea563620c34391/Simulation/src/mobile_robot_sim/launch/robot_gazebo.launch.py) · [Gazebo compatibility guide](https://gazebosim.org/docs/harmonic/ros_installation/#summary-of-compatible-ros-and-gazebo-combinations)

## Startup sequence

1. `mct443s_bringup` selects Task 1 or Task 2 and passes the corresponding SDF world and spawn pose to `mct443s_simulation`.
2. The simulator launch starts Gazebo, publishes the robot model from `mct443s_description`, and spawns it once the world is ready.
3. `ros_gz_bridge` connects the simulation clock and sensor streams to ROS 2 and sends drive commands to the robot. Navigation nodes use simulation time for simulated runs.
4. Start by checking manual motion and sensor output in Task 1. Enable the shared navigation nodes after the drive and sensor interfaces are working.

## Proposed ROS topics

| Topic | Direction | Purpose |
| --- | --- | --- |
| `/clock` | Gazebo to ROS 2 | Common simulation time |
| `/cmd_vel` | ROS 2 to Gazebo | Drive command for a differential-drive prototype. Revisit this interface if the team chooses servo steering. |
| `/camera/image_raw`, `/camera/camera_info` | Gazebo to ROS 2 | Camera frames and calibration for black-tape lane detection |
| `/imu/data` | Gazebo to ROS 2 | Orientation and heading estimation |
| `/scan` or `/range` | Gazebo to ROS 2 | Obstacle observations, according to the chosen range sensor |
| `/joint_states` | Gazebo to ROS 2 | Timestamped wheel measurements for encoder-style odometry |
| `/odom` | Within ROS 2 | Wheel-derived odometry, with IMU fusion added if selected |

## Initial checks

- Task 1 starts on a 10 m by 40 cm course. Camera frames show both lane boundaries, wheel measurements agree with commanded motion, and IMU and obstacle measurements arrive with simulation timestamps.
- Task 2 uses the same robot and topic contract. The robot starts in the right lane, detects the obstacle at 4 m and moves left, then detects the obstacle at 8 m and moves right. Record each detection and lane-change event in the validation run log.
