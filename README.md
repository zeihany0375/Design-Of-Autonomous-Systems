# MCT443s Autonomous Mobile Robot

Course project workspace for designing, simulating, and testing an autonomous ground vehicle.

- **Task 1** follows the center of a 10 m straight lane that is 40 cm wide.
- **Task 2** starts in the right lane of a 10 m two-lane course. The robot detects the right-lane obstacle at 4 m and moves left, then detects the left-lane obstacle at 8 m and returns right. Live sensor detections trigger the lane changes.

This repository is a starter scaffold. The ROS 2 package metadata and layout are in place. The team will add the robot model, worlds, drivers, navigation nodes, and executable launch files.

## Repository layout

| Path | Purpose |
| --- | --- |
| [src/mct443s_description](src/mct443s_description/) | Robot geometry, wheel and sensor frames, and model assets |
| [src/mct443s_simulation](src/mct443s_simulation/) | Task worlds and simulator-specific sensor and bridge setup |
| [src/mct443s_navigation](src/mct443s_navigation/) | Lane and obstacle detection, state estimation, task behavior, and control |
| [src/mct443s_hardware](src/mct443s_hardware/) | ROS 2 interface to sensors, encoders, and motor drivers |
| [src/mct443s_bringup](src/mct443s_bringup/) | Top-level launch files and shared runtime configuration |
| [hardware](hardware/) | Mechanical drawings, wiring, calibration, and any microcontroller firmware |
| [validation](validation/) | Test cases and experimental run records |
| [docs](docs/) | Architecture, report outline, team responsibilities, and submission checklist |
| [matlab](matlab/) | Optional MATLAB/Simulink bonus work |

## Build the workspace

On a machine with ROS 2 and colcon installed, source the ROS 2 installation and run the following from the repository root. This uses a Bash shell on Linux.

```bash
colcon list --base-paths src
colcon build --base-paths src
source install/setup.bash
```

The package list should contain the five names in the table. Once the team adds runtime dependencies, record the tested ROS 2 and simulator versions here, then add their installation and launch commands. See the [bringup plan](src/mct443s_bringup/launch/README.md) for the intended simulation and hardware entry points.

The [simulation integration plan](docs/simulation-plan.md) records the proposed Gazebo baseline, ROS topic directions, and first integration checks.

## Submission

The course brief calls for a Week 15 submission. Keep the GitHub repository private until the submission deadline, then make it public at submission and include its URL in the report. Before publishing, replace the example maintainer addresses and agree on the package license. The [submission checklist](docs/submission-checklist.md) covers the remaining deliverables.
