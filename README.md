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
colcon build --base-paths src --packages-up-to mct443s_simulation
source setup_integration.bash
```

## Simulation workspace

| Path | Purpose |
| --- | --- |
| [src/mct443s_description](src/mct443s_description/) | Robot geometry, wheel and sensor frames, and model assets |
| [src/mct443s_simulation](src/mct443s_simulation/) | Task worlds, sensor bridges, measurement models and live course launcher |
| [src/amr_perception](src/amr_perception/) | Lane detection, obstacle detection, how free each lane is |
| [src/amr_localization](src/amr_localization/) | Wheel and gyro odometry, camera-corrected position on the track |
| [src/amr_planning](src/amr_planning/) | When to start, change lane, stop and finish |
| [src/amr_control](src/amr_control/) | Pure pursuit, LQR and motor voltage feedforward |
| [src/amr_hardware](src/amr_hardware/) | Camera, ESP32 bridge, robot dimensions, calibration and bench checks |
| [src/amr_bringup](src/amr_bringup/) | Launch files and settings for both tasks and both control setups |
| [src/amr_msgs](src/amr_msgs/) | Messages between the nodes |
| [src/amr_test_fixtures](src/amr_test_fixtures/) | Synthetic sensor data for the tests |
| [hardware](hardware/) | ESP32 firmware, Pi setup, wiring notes and bench viewers |
| [validation](validation/) | Experiment scripts, offline evaluation and tests |
| [evidence](evidence/) | Measured trajectories, ROS graphs, diagnostics and results |
| [docs](docs/) | TA notes, handover and historical project documentation |

See the [architecture](docs/architecture.md) for how the nodes fit together. The [final report](FINAL_REPORT.md), `evidence/` and `validation/` describe the earlier simulation version, which is on the `main` branch. Their scripts import the old `mct443s_navigation` package and do not run on this branch.

## Submission

The course brief calls for a Week 15 submission. Keep the GitHub repository private until the submission deadline, then make it public at submission and include its URL in the report. Before publishing, replace the example maintainer addresses and agree on the package license. The [submission checklist](docs/submission-checklist.md) covers the remaining deliverables.
