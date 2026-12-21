# MCT443s Autonomous Mobile Robot

**Final WSL simulation** · [Step-by-step run and camera guide](docs/RUN_GUIDE.md) · [Run commands](run_simulation.txt) · [Acceptance results](FINAL_REPORT.md) · [TA notes](docs/TA.md) · [Motion data](docs/HANDOVER.md)

Course project workspace for designing, simulating, and testing an autonomous ground vehicle.

- **Task 1** follows the center of a 10 m straight lane that is 40 cm wide.
- **Task 2** starts in the right lane of a 10 m two-lane course. The robot detects the right-lane obstacle at 4 m and moves left, then detects the left-lane obstacle at 8 m and returns right. Live sensor detections trigger the lane changes.

The workspace includes the robot description, both Gazebo worlds, sensor bridges, live course controllers, camera lane detection, LiDAR obstacle detection, and encoder–IMU state estimation.

## Build the workspace

From this directory in Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic, choose one command. The first launch builds missing packages. Stop the session with Ctrl+C before starting the next task.

```bash
bash demo.bash task1
bash demo.bash task2
```

For an extracted archive, verify `sha256sum -c SHA256SUMS --quiet` before the first launch. See the [run guide](run_simulation.txt) for manual builds, the optional WSL viewer plugin, noise settings and experiments. For the live demonstration, use the default settings. The optional `--with-tools` flag starts RQT and RViz before calibration.

To rebuild after source edits in a fresh terminal, use

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select mct443s_description mct443s_navigation mct443s_simulation
source setup_integration.bash
```

## Simulation workspace

| Path | Purpose |
| --- | --- |
| [src/mct443s_description](src/mct443s_description/) | Robot geometry, wheel and sensor frames, and model assets |
| [src/mct443s_simulation](src/mct443s_simulation/) | Task worlds, sensor bridges, measurement models and live course launcher |
| [src/mct443s_navigation](src/mct443s_navigation/) | Lane and obstacle detection, state estimation, task behavior and control |
| [validation](validation/) | Experiment scripts, offline evaluation and tests |
| [evidence](evidence/) | Measured trajectories, ROS graphs, diagnostics and results |
| [docs](docs/) | TA notes, handover and historical project documentation |

This directory contains the simulation portion of the team repository. Hardware and MATLAB work are outside this checkout. For current results and limitations use the [final report](FINAL_REPORT.md).

## Submission

The course brief calls for a Week 15 submission. Keep the GitHub repository private until the submission deadline, then make it public at submission and include its URL in the report. Before publishing, replace the example maintainer addresses and agree on the package license. The [submission checklist](docs/submission-checklist.md) covers the remaining deliverables.
