# WP04 results

These are the measured results of controller C1 (feed-forward + gain-scheduled LQR + latency
compensator, voltage output) on both course tasks, for the team and the examiners. In every
simulation the robot finishes in 7.6–7.8 s with no tape contact and no collision. The largest
lateral error is 10.4 mm (Gazebo, Task 2), caused by a 0.6 % encoder scale error. Nothing has been
run on the real robot yet. Every number below comes from a run listed under "Sources".

## Summary

Settings: gear ratio 1:10.65, added mass 0.4 kg, $v_{max}$ = 1.4 m/s, $V_{bat}$ = 10.6 V, camera
30 Hz with 50 ms delay, encoder delay 10 ms, actuation delay 10 ms. Errors are of the **true** pose
against the path, over the race (start to the 10 m finish line). Gazebo rows give the range over
3 runs.

| Task | Measured in | Time [s] | RMS $e_y$ [mm] | Peak $e_y$ [mm] | Peak $e_\psi$ [deg] | Tape contacts | Collisions | Saturation [s] | Peak current [A] | RMS current [A] |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | MATLAB (`wp04_sim`) | 7.73 | 0.00 | 0.00 | 0.00 | 0 | 0 | 0.21 | 1.15 | 0.28 |
| 1 | Offline Python | 7.73 | 0.00 | 0.00 | 0.00 | 0 | 0 | 0.21 | 1.15 | 0.28 |
| 1 | Simulink `AMR_C1` | 7.73 | – | 0.00 (estimated) | – | – | – | 0.21 | – | – |
| 1 | Gazebo, 3 runs | 7.65 | 0.57–0.75 | 1.31–2.08 | 0.38–0.78 | 0 | 0 | 1.06–1.11 | 1.12–1.13 | 0.28 |
| 2 | MATLAB (`wp04_sim`) | 7.79 | 0.90 | 2.02 | 0.17 | 0 | 0 | 1.52 | 1.15 | 0.28 |
| 2 | Offline Python | 7.79 | 0.90 | 2.02 | 0.17 | 0 | 0 | 1.52 | 1.15 | 0.28 |
| 2 | Simulink `AMR_C1` | 7.79 | – | 0.39 (estimated) | – | – | – | 1.52 | – | – |
| 2 | Gazebo, 3 runs | 7.72 | 3.10–3.55 | 9.38–10.43 | 0.67–0.91 | 0 | 0 | 2.11–2.29 | 1.12–1.13 | 0.28 |
| 1, 2 | Real robot | not run | | | | | | | | |

- "–": not computed for that tool. The Simulink run is checked against `wp04_sim` instead (see below).
- Currents in Gazebo come from WP04's motor emulator, so they are model values, not measurements.
- **Not run: checks against the original `amrSim.m`.** That file is not in the repository (see
  [WP04_PLAN.md](../WP04_PLAN.md)). The MATLAB rows come from WP04's reconstruction `wp04_sim`. Its
  `robot`, `feedforward` and `linModel` are identical to `ControllerTest.m`.
- **Not run: real robot.** There is no hardware driver yet (WP05). The bench procedure is ready:
  [docs/hardware_kit.md](../docs/hardware_kit.md).

## Test groups

**Unit and equivalence tests.** `colcon test --packages-select amr_control`: 38 tests, 0 errors,
0 failures, 0 skipped. Python and MATLAB agree function by function to $10^{-9}$. They also agree
in closed loop: the largest voltage difference over a whole run is $1.5 \times 10^{-13}$ V, and the
finish times are equal. The Python and MATLAB gain generators give the same gains to $10^{-9}$.

**Simulink.** The model `AMR_C1` (built by `WP4/matlab/wp04_buildSimulink.m`) reproduces `wp04_sim`
exactly. The trajectory difference is 0.000 mm and the voltage difference is below $10^{-4}$ V, for
both tasks. Its "Peak $e_y$" is the error the controller sees (estimated pose), not the true error.

**Latency sweep (offline Python).** The camera delay was varied from 50 to 200 ms. There were no
tape contacts. The peak lateral error grew by only 0.1 mm, because the latency compensator predicts
the pose forward. The extra time is only the wait for the first camera frame at the start.

| Task | Camera delay [ms] | Time [s] | Peak $e_y$ [mm] | Tape contacts |
|---|---|---|---|---|
| 1 | 50 / 100 / 150 / 200 | 7.73 / 7.78 / 7.83 / 7.88 | 0.00 / 0.00 / 0.00 / 0.00 | 0 |
| 2 | 50 / 100 / 150 / 200 | 7.79 / 7.85 / 7.90 / 7.95 | 2.02 / 2.00 / 2.03 / 2.11 | 0 |

**Gazebo.** These runs use the team worlds and robot, the full ROS 2 node, the motor emulator, a
simulated camera (`fake_lane_sensor`, 30 Hz, 50 ms) and the Task 2 LiDAR stub. All 6 runs finished
with no contact. Task 2 errors are larger than offline because the encoder speed reads 0.6 % low
(ratio 0.994 in all 6 runs). x is estimated from the encoders, so the robot starts each lane change
a little late. On a lane change with slope up to 0.25, that gives about 9 mm of lateral error. The
hardware kit calibrates the encoder radius for this reason. The Gazebo times are 0.07–0.08 s
shorter than offline. Gazebo times start at the first motor command, not at t = 0, and the
robot really drives 0.6 % faster than it estimates.

**Original `ControllerTest.m`** (for reference: own motor data, no added mass, no delays, gear
1:10.65). Task 1 7.41 s, peak $e_y$ 0.00 mm. Task 2 7.47 s, peak $e_y$ 0.09 mm. Peak current 1.32 A,
RMS 0.29 A. Its peak torque of 2.28 kgf·cm is above the 2.20 kgf·cm stall torque at 10.6 V, so that
script slightly overloads the motor. C1's current limit prevents this.

## Plots

| Plot | Shows |
|---|---|
| [offline_task1.png](plots/offline_task1.png), [offline_task2.png](plots/offline_task2.png) | offline Python runs: track, errors, speed, voltages, currents |
| [equivalence_task1.png](plots/equivalence_task1.png), [equivalence_task2.png](plots/equivalence_task2.png) | MATLAB vs Python overlay |
| [latency_sweep.png](plots/latency_sweep.png) | time and peak error vs camera delay |
| [gazebo_task1_run1.png](plots/gazebo_task1_run1.png) … [gazebo_task2_run3.png](plots/gazebo_task2_run3.png) | the 6 Gazebo runs (true pose) |
| [simulink_task1.png](plots/simulink_task1.png), [simulink_task2.png](plots/simulink_task2.png) | Simulink `AMR_C1` runs |
| [controllertest_task1.png](plots/controllertest_task1.png), [controllertest_task2.png](plots/controllertest_task2.png) | original `ControllerTest.m` |
| [motor_fit_demo.png](plots/motor_fit_demo.png) | hardware-kit motor fit on **synthetic** data (tool check only) |

## Sources

| Numbers | Produced by | Log |
|---|---|---|
| MATLAB | `WP4/matlab/wp04_runBaseline.m` | printed table |
| Offline Python, latency sweep | `src/amr_control/tools/offline_sim.py --sweep` | [logs/latency_sweep.csv](logs/latency_sweep.csv) |
| Gazebo | `sim_task.launch.py` + `tools/analyze_run.py` | [logs/runs.csv](logs/runs.csv) |
| Simulink | `WP4/matlab/wp04_runSimulink.m` | [logs/simulink_task1.csv](logs/simulink_task1.csv), [logs/simulink_task2.csv](logs/simulink_task2.csv) |
| ControllerTest | `WP4/matlab/wp04_runControllerTest.m` | [logs/controllertest_task1.csv](logs/controllertest_task1.csv), [logs/controllertest_task2.csv](logs/controllertest_task2.csv) |
