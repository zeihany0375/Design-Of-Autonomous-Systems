# MCT443s Autonomous Mobile Robot

Course project workspace for designing, simulating, and testing an autonomous ground vehicle.

- **Task 1** follows the center of a 10 m straight lane that is 40 cm wide.
- **Task 2** starts in the right lane of a 10 m two-lane course. The robot detects the right-lane obstacle at 4 m and moves left, then detects the left-lane obstacle at 8 m and returns right. Live sensor detections trigger the lane changes.

The workspace includes the robot description, both Gazebo worlds, sensor bridges, live course controllers, camera lane detection, LiDAR obstacle detection, and encoder–IMU state estimation.

## Repository layout

| Path | Purpose |
| --- | --- |
| [src/mct443s_description](src/mct443s_description/) | Robot geometry, wheel and sensor frames, and model assets |
| [src/mct443s_simulation](src/mct443s_simulation/) | Task worlds, sensor bridges, and the live course launcher |
| [src/mct443s_navigation](src/mct443s_navigation/) | Lane and obstacle detection, state estimation, task behavior, and control |
| [src/mct443s_hardware](src/mct443s_hardware/) | ROS 2 interface to sensors, encoders, and motor drivers |
| [hardware](hardware/) | Mechanical drawings, wiring, calibration, and any microcontroller firmware |
| [validation](validation/) | Test cases and experimental run records |
| [docs](docs/) | Architecture, report outline, team responsibilities, and submission checklist |
| [matlab](matlab/) | Optional MATLAB/Simulink bonus work |

## Build the workspace

Use ROS 2 Jazzy, Gazebo Harmonic, and colcon. From a single checkout of `main`, run these commands in Bash. Install the declared dependencies with rosdep if your ROS environment needs them.

```bash
git clone --branch main https://github.com/zeihany0375/Design-Of-Autonomous-Systems.git
cd Design-Of-Autonomous-Systems
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/mct443s_description src/mct443s_simulation src/mct443s_navigation --ignore-src --rosdistro jazzy -y
colcon list --base-paths src
colcon build --base-paths src --packages-up-to mct443s_simulation
source install/setup.bash
```

Follow the [Gazebo course guide](docs/live-gazebo-courses.md) for Task 1 and Task 2, the same-host DDS settings, and WSL observations. For perception with external inputs, see the [standalone launch guide](docs/SIMULATION_INTEGRATION.md). The [Member A handover](docs/MEMBER_A_HANDOVER.md) records the original perception delivery, and the [simulation integration plan](docs/simulation-plan.md) records the proposed Gazebo baseline and ROS topic directions.

## Submission

The course brief calls for a Week 15 submission. Keep the GitHub repository private until the submission deadline, then make it public at submission and include its URL in the report. Before publishing, replace the example maintainer addresses and agree on the package license. The [submission checklist](docs/submission-checklist.md) covers the remaining deliverables.
