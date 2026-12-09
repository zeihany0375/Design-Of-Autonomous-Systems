# ROS 2 architecture

The following interfaces are proposed. Choose message types, frame IDs, units, topic names, and update rates with the perception, control, and hardware owners before implementation.

| Component | Inputs | Outputs |
| --- | --- | --- |
| Lane detection | Camera images | Lane center or lateral error, heading error, detection validity |
| Obstacle detection | Ultrasonic range or LiDAR data | Obstacle range and whether the current path is blocked |
| State estimation | Wheel encoder measurements and IMU data | Odometry, heading estimate, measured speed |
| Task behavior | Obstacle detection and lane observations | Target lane and lane-change state |
| Motion controller | Lane observations, target lane, and estimated state | Linear and angular motion command or agreed drive command |
| Driver or simulator bridge | Agreed drive command and raw sensor readings | Drive actuation and ROS 2 sensor streams |

Simulation and hardware can provide the agreed sensor and command interfaces so both reuse the navigation package. The course runner in `mct443s_simulation` selects the Gazebo world and starts the navigation nodes with simulation parameters.

## Task 2 behavior

Start by following the right lane. A blocked-path detection in the current lane requests a lane change. Once the robot settles into the left lane, the next blocked-path detection requests a return to the right. The obstacle distances belong in the simulation world and evaluation setup. Log the detection and lane-change request so the team can demonstrate the decision during code review.

## Decisions to record

- Drive configuration, wheel geometry, and coordinate frames
- ROS 2 distribution, simulator, and physical computing platform
- Sensor models, mounting geometry, calibration, and topic contracts
- Steering, speed, and state-estimation methods
- Track measurement and scoring conventions confirmed by the course staff
