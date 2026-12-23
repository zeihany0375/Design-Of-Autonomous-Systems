# Running the simulation

All commands to build, run, watch and test the Gazebo simulation.

You need Ubuntu 24.04 (WSL2 works), ROS 2 Jazzy and Gazebo Harmonic. Run every command from the main project folder, for example `~/amr_new`.

## 1. Set up once

```bash
cd ~/amr_new
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to mct443s_simulation
```

**Only on WSL:** build the window fix too. Without it, the robot seems to stop and then jump forward whenever the WSL clock is corrected. It needs Gazebo Sim 8.15.0.

```bash
bash .task2_scene_clock/build.bash
```

Build again with the first block after you change any source file.

## 2. In every new terminal

```bash
cd ~/amr_new
source setup_integration.bash
```

This also turns the WSL window fix on. All commands below need it. Use a fresh terminal, never one where another version of this project was sourced.

## 3. Run a task

Run one at a time. The robot starts by itself after a few seconds.

```bash
ros2 run mct443s_simulation run_course task1
```

```bash
ros2 run mct443s_simulation run_course task2
```

- **Task 1:** follows the 10 m lane. Takes about 34 simulated seconds.
- **Task 2:** moves left around the first box and right around the second. Takes about 42 simulated seconds.

The window stays open at the end. Press **Ctrl+C** in the terminal to close everything. Do not use Gazebo's reset button, because it ends the run.

## 4. See the camera while the robot drives

Start a task as in step 3. Then open a **second terminal**, do step 2 there, and run one of these.

**What the camera sees:**

```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

**The camera picture with the detected lane drawn on it.** This one needs the task started with `--with-tools`:

```bash
ros2 run mct443s_simulation run_course task2 --with-tools
```

```bash
ros2 run rqt_image_view rqt_image_view /debug/lane
```

Blue lines are the tapes the robot found, the pink dot is the lane centre, and red outlines are dark shapes it rejected.

`--with-tools` also opens RViz (camera, LiDAR, robot position) and RQT Graph (which node talks to which). It slows the simulation to at most 0.35 of real speed. The simulated times stay the same.

If the picture is empty, choose the topic again from the list at the top left of the window.

## 5. Get a score

These run without a window, compare the robot with its true position, and print the result.

```bash
ros2 run mct443s_simulation score_course.py task1
```

```bash
ros2 run mct443s_simulation score_course.py task2
```

| Line in the result | Meaning |
| --- | --- |
| `finished` | `true` if the robot reached the finish |
| `time_to_line_s` | Simulated seconds until the front of the robot crossed the 10 m line |
| `max_off_center_while_following_mm` | Largest distance from the lane centre |
| `wheel_on_tape_outside_lane_changes` | Should be `false` |
| `smallest_gap_to_each_box_mm` | Closest distance to each box. 0 means it touched |

## 6. Make it harder

Add these to `run_course` or `score_course.py`. They can be combined.

| Option | What it does |
| --- | --- |
| `--sensor-noise-profile nominal` | Normal sensor noise. `stress` is stronger, `baseline` (default) is none |
| `--sensor-noise-seed 7` | Different random noise. The same number repeats the same noise |
| `--obstacle-shift 0.5 -1.5` | Task 2 only: move the first box 0.5 m further and the second 1.5 m closer |
| `--speed 0.5` | Drive at 0.5 m/s |
| `--tiles` | Grey gaps between floor tiles. The 0.60 m tile size is an estimate |
| `--start-offset 0.03` | Start 3 cm left of the lane centre. Negative is right |
| `--start-heading 3` | Start turned 3 degrees to the left. Negative is right |
| `--camera-delay 0.08` | Deliver each picture 80 ms late |
| `--control hybrid` | LQR with motor voltage feedforward instead of pure pursuit |
| `--condition disturbed --slip-compliance 0.05` | Slippery wheels. Values of 0.2 and above made the robot fail |
| `--exit-on-finish` | `run_course` only: close the window at the finish |

Example with several together:

```bash
ros2 run mct443s_simulation score_course.py task2 --tiles --start-offset 0.03 --start-heading 3 --camera-delay 0.08 --sensor-noise-profile nominal
```

All options:

```bash
ros2 run mct443s_simulation run_course --help
```

## 7. Look at the data

In a second terminal after step 2, while a task runs. Ctrl+C stops a command.

```bash
ros2 topic list
ros2 topic hz /camera/image_raw
ros2 topic echo /odom --once
ros2 topic echo /cmd_vel
```

## 8. Run the unit tests

```bash
python3 -m pytest -q src/mct443s_simulation/test
```

## If something goes wrong

| Problem | What to do |
| --- | --- |
| The robot stops, then jumps forward (WSL) | Do the window fix in step 1, then step 2 in a new terminal |
| A topic is "already in use" | An old run is still open. Press Ctrl+C in its terminal. `pgrep -af "gz sim"` shows whether one is left |
| The Gazebo window closes with a graphics error | Start the run again |
| `Package 'mct443s_simulation' not found` | Do step 2 in this terminal |
| The robot moves in slow motion | The computer is slower than real time. The results use simulated time and are not affected |

## What is not simulated

The motors, the ESP32 and lens distortion. The model is also narrower than the real robot: its wheels are 0.19 m apart, the real ones 0.26 m. A good result here does not prove that the real robot will do the same.
