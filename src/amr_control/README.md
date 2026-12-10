# amr_control: path-tracking controller C1 (WP04)

This ROS 2 package (ament_python, ROS 2 Jazzy) runs the robot's path-tracking controller. It is for
teammates who build, run or tune it, in simulation or on the robot. Controller C1 combines a
dynamic feed-forward, a gain-scheduled discrete linear–quadratic regulator (LQR) and a latency
compensator, and it outputs motor voltages and duty cycles at 100 Hz. Simulation result: both
course tasks in 7.6–7.8 s with no tape contact
([WP4/results/RESULTS.md](../../WP4/results/RESULTS.md)).

## Quick start (Gazebo, 3 commands)

For step-by-step test scripts and where results are saved, see [WP4/STEPS.md](../../WP4/STEPS.md).

```
cd ~/wp04_ws && colcon build --symlink-install --packages-select amr_control mct443s_description mct443s_simulation
source install/setup.bash
ros2 launch amr_control sim_task.launch.py task:=1 headless:=false
```

The workspace `~/wp04_ws/src` holds links to `amr_control`, `mct443s_description` and
`mct443s_simulation` from this repository. The robot starts by itself after 0.5 s. Use
`task:=2` for the obstacle course.

## What is inside

| Path | What it is |
|---|---|
| `amr_control/core.py` | the controller step without ROS: buffers → predictor → reference → law → protection → stop logic |
| `amr_control/path_tracking_controller.py` | ROS node: 100 Hz timer around `core.py` |
| `amr_control/{params,feedforward,gains,protection,predictor,path,profile}.py` | one module per part of the design |
| `amr_control/sim/` | **simulation only**: motor emulator, fake lane sensor, Task 2 LiDAR stub, course geometry |
| `config/robot_params.yaml` | robot, motor and LQR design values (the one file to edit after measuring the robot) |
| `config/controller.yaml` | timing, timeouts, sensors, course |
| `config/lqr_gains.yaml` | **generated** gains, do not edit by hand |
| `launch/controller.launch.py` | the controller alone (robot or any simulator) |
| `launch/sim_task.launch.py` | full Gazebo run of one task |
| `tools/` | gain generator, offline simulation, run analysis, plots; `tools/hw/` for the bench |
| `test/` | unit, MATLAB-equivalence and offline-task tests |

The design is explained in [WP4/docs/control_design.md](../../WP4/docs/control_design.md). The topics
and the `/control/debug` layout are in [WP4/WP04_INTERFACES.md](../../WP4/WP04_INTERFACES.md).

## Run

**Gazebo.** `ros2 launch amr_control sim_task.launch.py task:=1|2` with these arguments:

| Argument | Default | Meaning |
|---|---|---|
| `task` | 1 | course task, 1 or 2 |
| `cam_delay` | 0.05 | simulated camera delay [s] |
| `lane_source` | fake | `fake` = WP04 lane sensor from ground truth; `wp01` = WP01's `/lane/pose` |
| `headless` | true | `false` opens the Gazebo window |
| `record` | false | `true` records a bag to `bag_dir` |
| `encoder_wheel_radius` | 0.034 | radius used to turn wheel speed into $v$ [m] (Gazebo DiffDrive value) |

Score a recorded run: `python3 tools/analyze_run.py <bag> --task 1`. It prints a table, appends
to `WP4/results/logs/runs.csv` and saves a plot.

**Real robot.** First follow [WP4/docs/hardware_kit.md](../../WP4/docs/hardware_kit.md). Then:

```
ros2 launch amr_control controller.launch.py task:=1
ros2 topic pub --once /task/state std_msgs/String "data: RUN"
ros2 topic echo /control/diagnostics
```

The controller outputs 0 V until it has RUN, a path, a camera pose, encoder and IMU data.
`/task/state STOP` switches the motors off at once.

**Offline (no ROS needed, seconds).** `python3 tools/offline_sim.py --task 2` runs the same core
on the robot model. `--sweep` runs the camera-delay sweep.

## Parameters

Each YAML entry has a comment with its meaning, unit and source. The most important ones:

| File | Key | Meaning |
|---|---|---|
| robot_params.yaml | `v_max`, `a_max`, `a_lat_max` | speed cap [m/s], acceleration [m/s²], lateral acceleration [m/s²] |
| robot_params.yaml | `battery_voltage` | usable voltage the gains are designed for [V] |
| robot_params.yaml | `allowed_e_y`, `allowed_e_psi_deg`, … | LQR (Bryson) weights: acceptable error of each state |
| robot_params.yaml | `identified_*` | measured motor values; `null` = datasheet |
| controller.yaml | `actuation_delay` | command-to-motor delay $T_{act}$ [s] |
| controller.yaml | `encoder_wheel_radius` | calibrated encoder radius [m] |
| controller.yaml | `cam_timeout_dr`, `cam_timeout_stop` | camera age for dead-reckoning / controlled stop [s] |
| controller.yaml | `right_wheel_joint`, `left_wheel_joint`, `*_sign` | wheel joints in `/joint_states` |

## Regenerating the gains

After any change to `robot_params.yaml`:

```
ros2 run amr_control generate_gains.py
```

This rewrites `config/lqr_gains.yaml` and prints the gain table. Every row must say `PASS`
(stable). The MATLAB twin `WP4/matlab/wp04_generateGains.m` gives the same gains to $10^{-9}$.

## Tests

```
cd ~/wp04_ws && colcon test --packages-select amr_control && colcon test-result --verbose
```

Current result: 38 tests, 0 failures. They cover the feed-forward, LQR stability and the YAML file,
gain interpolation, protection, the predictor, path curvature, the speed profile, function-level
and closed-loop equivalence with the MATLAB reference (`test/data`, written by
`WP4/matlab/wp04_dumpReference.m`), and both offline tasks with 0 tape contacts.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| Robot does not move, diagnostics `state: WAIT` | it waits for RUN, a camera pose, encoders and IMU (`path received` is shown too). Check `ros2 topic hz /lane/pose`, `/joint_states`, `/imu/data` and send RUN |
| `state: FAULT`, 0 V | encoder or IMU silent for more than 0.1 s: check the driver node |
| `state: STOPPING` mid-course | camera older than 0.6 s, or 5 slow steps in a row: check the lane node and the CPU load |
| Team node exits with code 127 | CRLF line ends in a team script on a Windows checkout. The WP04 launch already uses `prefix="python3"` |
| Behaviour unchanged after editing `robot_params.yaml` | the gains were not regenerated: run `generate_gains.py` and restart the node |
| Robot runs the lane changes late in Task 2 | encoder radius off: calibrate it (hardware kit, step 2) |
