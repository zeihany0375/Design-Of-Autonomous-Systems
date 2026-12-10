# WP04: control design and implementation

This folder holds all of work package 4 (WP04): the robot's path-tracking controller. It is for
the team, the teaching assistants and the examiners. Controller C1 combines a dynamic
feed-forward, a gain-scheduled linear–quadratic regulator (LQR) and a latency compensator, and it
outputs motor voltages. **Status:** done and tested in MATLAB, Simulink, offline Python and Gazebo
(both tasks in 7.6–7.8 s, no tape contact). Not run on the real robot yet.

## Start here

0. [STEPS.md](STEPS.md): copy-paste commands to build, test and run everything, and where results are saved.
1. [results/RESULTS.md](results/RESULTS.md): what was measured, in one table.
2. [docs/control_design.md](docs/control_design.md): how the controller works and why (report chapter).
3. [../src/amr_control/README.md](../src/amr_control/README.md): build and run the ROS 2 package.
4. [WP04_INTERFACES.md](WP04_INTERFACES.md): topics, frames, timing, and what WP04 needs from WP01, WP03 and WP05.
5. [docs/hardware_kit.md](docs/hardware_kit.md): bench checklist for the first runs on the real robot.

## What is in this folder

| Path | What it is |
|---|---|
| [STEPS.md](STEPS.md) | copy-paste run and test steps, results locations, which files are the controller |
| [run/](run/) | one script per test step (build/test, offline, Gazebo watch, Gazebo record + score, robot score) |
| [WP04_PLAN.md](WP04_PLAN.md) | the approved plan, ticked off, with the environment check, assumptions and findings |
| [WP04_INTERFACES.md](WP04_INTERFACES.md) | topic table, `/control/debug` layout, frames, timing, requests to other work packages |
| [docs/control_design.md](docs/control_design.md) | report chapter: model, LQR, scheduling, feed-forward, latency compensation, limits, results |
| [docs/hardware_kit.md](docs/hardware_kit.md) | motor identification, calibration, latency, gains, speed stages, tuning guide |
| [results/RESULTS.md](results/RESULTS.md) | summary table, test groups, plot index |
| [results/plots/](results/plots/) | all figures (PNG, 150 dpi) |
| [results/logs/](results/logs/) | CSV logs with units in the column names |
| `results/bags/` | recorded runs (ros2 bags), made by `run/4_gazebo_record.sh`, not in git |
| [matlab/](matlab/) | MATLAB reference (table below) |
| [.gitignore](.gitignore) | keeps archives, `.mat` files, Simulink caches and build output out of git |
| `WP04_Simple/`, `WP02_Modeling/` | earlier controller studies and the WP02 model. Local reference only, not in git (large meshes) |

## MATLAB files (`matlab/`)

Run them from `WP4/matlab` in MATLAB R2025b. Simulink and the Control System Toolbox are needed
only for the Simulink model.

| File | What it does |
|---|---|
| `wp04_lib/` | controller and model functions, one per file (`robot`, `feedforward`, `linModel`, `protect`, `predictState`, …) |
| `wp04_sim.m` | closed-loop simulation of C1 with camera, encoder and actuation delays (1 ms plant, 10 ms controller) |
| `wp04_runBaseline.m` | runs both tasks and prints the reference metrics table |
| `wp04_generateGains.m` | MATLAB twin of `generate_gains.py` (same gains to $10^{-9}$) |
| `wp04_dumpReference.m` | writes the test vectors in `src/amr_control/test/data` |
| `wp04_checkLib.m` | compares `wp04_lib` with the original scripts that are present (`ControllerTest.m`) |
| `wp04_buildSimulink.m`, `wp04_slBlocks.m` | build the Simulink model `AMR_C1.slx` (generated, not in git) |
| `wp04_runSimulink.m` | runs `AMR_C1` for both tasks and compares it with `wp04_sim` |
| `wp04_runControllerTest.m` | runs the original `ControllerTest.m` with the team settings and saves CSV logs |

MATLAB on this computer cannot export figures in batch mode. The scripts therefore write CSV files,
and `src/amr_control/tools/make_plots.py` draws all the plots.
