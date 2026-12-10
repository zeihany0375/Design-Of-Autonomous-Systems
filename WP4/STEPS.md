# WP04: how to run and test (copy-paste steps)

This page is for teammates who want to run the controller. Copy each command into the terminal
it names. Every run script is in [run/](run/), and every result is saved under
[results/](results/) (table at the end). The controller itself is the ROS 2 package
[../src/amr_control/](../src/amr_control/). The section "The controller package" says which
files you need on the robot.

## Where things are

| Folder | What is in it |
|---|---|
| [../src/amr_control/](../src/amr_control/) | **the controller package** (ROS 2). This is what runs on the robot |
| [run/](run/) | one script per test step (this page uses them) |
| [results/logs/](results/logs/) | measured numbers as CSV (`runs.csv` = one row per scored Gazebo run) |
| [results/plots/](results/plots/) | plots of every scored run (PNG) |
| `results/bags/` | recorded runs (ros2 bags). Created by step 4, not in git (large files) |
| [matlab/](matlab/) | MATLAB and Simulink reference of the same controller |
| [docs/](docs/) | design chapter and hardware checklist |

## Step 0: open the right terminal (every time)

ROS 2 is installed only inside WSL Ubuntu, not in Windows. In **PowerShell**, type:

```bash
wsl -d Ubuntu-24.04
```

Then go to the repository (the same path for every step):

```bash
cd "/mnt/f/Mechatronics/SemsterSeven/AutonomousSystems/Project/SimulationForControllers/Design-Of-Autonomous-Systems"
```

The scripts load ROS 2 for you. You only need `source /opt/ros/jazzy/setup.bash` and
`source ~/wp04_ws/install/setup.bash` when you type `ros2 ...` commands yourself. If you see
`ros2: command not found`, you skipped them.

## Step 1: build and unit tests (1 minute)

```bash
bash WP4/run/1_build_and_test.sh
```

**Expect:** `Summary: 38 tests, 0 errors, 0 failures, 0 skipped`. Run this again after any
change to the package.

## Step 2: offline simulation, no Gazebo (10 seconds)

```bash
bash WP4/run/2_offline_sim.sh
```

**Expect:** task 1 about 7.73 s, task 2 about 7.79 s with a peak error of 2.02 mm, `PASS` on
every line of the latency table. Nothing is saved; the results print in the terminal.

## Step 3: watch a Gazebo run (nothing saved)

```bash
bash WP4/run/3_gazebo_watch.sh 2
```

The number is the task: `1` (lane) or `2` (obstacles). The Gazebo window opens and the robot
starts by itself after about 0.5 s. Press **Ctrl+C** to close.

To see the controller state while it runs, open a **second** terminal (step 0 again) and type:

```bash
source /opt/ros/jazzy/setup.bash && source ~/wp04_ws/install/setup.bash
ros2 topic echo /control/diagnostics
```

## Step 4: record and score a Gazebo run (main test)

```bash
bash WP4/run/4_gazebo_record.sh 2 run1
```

- `2` is the task, `run1` is the run name. Use a **new name for every run** (`run2`, `run3`, …),
  because the script refuses to overwrite an earlier recording.
- When the robot has stopped after the finish line (about 10 s), press **Ctrl+C once**.
  The script waits for the recording to close and then scores the run by itself.

**Expect:** a table ending with `result PASS`, about 7.7 s, 0 tape contacts, 0 collisions.
Task 2 shows a peak error of about 10 mm in Gazebo.

**Saved:**

| What | Where |
|---|---|
| the recording | `WP4/results/bags/run1/` |
| one new row of numbers | [results/logs/runs.csv](results/logs/runs.csv) |
| the plot (path, errors, voltages) | `WP4/results/plots/gazebo_run1.png` |

### Variants (add launch arguments after the run name)

```bash
bash WP4/run/4_gazebo_record.sh 2 cam150 cam_delay:=0.15                 # slower camera, 150 ms
bash WP4/run/4_gazebo_record.sh 2 encfix encoder_wheel_radius:=0.0342    # corrected encoder radius
bash WP4/run/4_gazebo_record.sh 1 lane_fast headless:=true               # no window (faster)
```

The arguments are saved in the `label` column of `runs.csv`, so you can tell runs apart later.

## Step 5: score a recording again

If scoring failed, or you want the plot again:

```bash
bash WP4/run/5_analyze.sh 2 run1 "my note"
```

This means task `2`, run name `run1`, and an optional note. Each call adds another row to
`runs.csv`.

## Step 6: MATLAB and Simulink (Windows)

Open MATLAB R2025b. In the MATLAB command window:

```matlab
cd('F:\Mechatronics\SemsterSeven\AutonomousSystems\Project\SimulationForControllers\Design-Of-Autonomous-Systems\WP4\matlab')
wp04_checkLib          % model functions vs. original scripts: every line PASS
wp04_runBaseline       % both tasks: same numbers as step 2
wp04_runSimulink       % builds AMR_C1.slx, runs it, compares with wp04_sim: max dXY 0.000 mm
open_system('AMR_C1')  % look at the Simulink model
```

`wp04_runSimulink` saves `WP4/results/logs/simulink_task1.csv` and `simulink_task2.csv`. To turn
them into plots, run this in the **WSL** terminal:

```bash
python3 src/amr_control/tools/make_plots.py
```

## Step 7: real robot (when WP05's motor driver exists)

Follow [docs/hardware_kit.md](docs/hardware_kit.md) in order: it has the commands for motor
identification, calibration, latency and the speed stages. Save robot recordings into
`WP4/results/bags/<name>/` and score them with:

```bash
bash WP4/run/6_score_robot.sh <name> --straight
```

**Pass:** camera offset below 30 mm and saturation below 30 %. Without ground truth, nothing
is added to `runs.csv`. Copy the printed table into your notes.

## Where results are saved (all steps)

| Produced by | File | In git? |
|---|---|---|
| step 4 / 5 (Gazebo) | `WP4/results/bags/<name>/` (recording) | no |
| step 4 / 5 (Gazebo) | [results/logs/runs.csv](results/logs/runs.csv) (one row per run) | yes |
| step 4 / 5 (Gazebo) | `WP4/results/plots/gazebo_<name>.png` | yes |
| step 6 (Simulink) | `WP4/results/logs/simulink_task{1,2}.csv` | yes |
| `make_plots.py` | `WP4/results/plots/offline_*.png`, `simulink_*.png`, `latency_sweep.png`, … | yes |
| `generate_gains.py` | `src/amr_control/config/lqr_gains.yaml` (the gains the robot uses) | yes |
| steps 1–3 | nothing (printed in the terminal) | – |

The meaning of every column and plot is in [results/RESULTS.md](results/RESULTS.md).

## The controller package

The controller is **only** [../src/amr_control/](../src/amr_control/). The other packages in
`src/` belong to other work packages, and `WP4/` holds the documents, MATLAB and results.

| Part | Needed on the robot? | What it is |
|---|---|---|
| `amr_control/path_tracking_controller.py` | yes | the ROS 2 node (100 Hz) |
| `amr_control/core.py` and the other `amr_control/*.py` | yes | the controller maths, no ROS |
| `config/robot_params.yaml` | yes | robot and motor values: edit after measuring the robot |
| `config/lqr_gains.yaml` | yes | gains, generated from `robot_params.yaml` |
| `config/controller.yaml` | yes | course, timing and safety settings |
| `launch/controller.launch.py` | yes | starts the controller alone |
| `amr_control/sim/`, `sim/`, `launch/sim_task.launch.py` | no | Gazebo helpers (fake camera, motor emulator) |
| `tools/`, `test/` | no | scoring, plots, gain generator, unit tests |

To use it in another ROS 2 workspace, copy or link the whole `src/amr_control` folder into that
workspace's `src/` and build it. The extra simulation files do no harm on the robot.

```bash
cd ~/your_ws && colcon build --packages-select amr_control && source install/setup.bash
ros2 launch amr_control controller.launch.py task:=1
```

On its own, the controller waits for its inputs: `/joint_states`, `/imu/data`, `/lane/pose`,
`/battery/state`, `/task/state` and, from WP03, `/planning/path_segments`. It sends `/motor/cmd_duty` and `/motor/cmd_voltage`. The full
topic list is in [WP04_INTERFACES.md](WP04_INTERFACES.md).

## Common problems

| Message | Fix |
|---|---|
| `ros2: command not found` | you are in PowerShell, or you did not run the two `source` lines (step 0) |
| `... already exists: choose another run name.` | use a new run name in step 4 |
| `malformed launch argument` | launch arguments need `:=`, e.g. `task:=2`, not `task=2` |
| `the controller never sent a non-zero voltage` | another Gazebo run was still open; close all terminals, run `pkill -f "gz sim"`, try again |
| Gazebo window stays black | wait 10–20 s on the first start, or add `headless:=true` |
