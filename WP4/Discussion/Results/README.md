# Results: which plot shows which test

Every plot has the test, the task and the settings in its title.
Task 1 = straight 10 m lane. Task 2 = lane changes around two obstacles.

## MATLAB

| Plot | Test |
|---|---|
| `1_Simscape_Robot_Model/Simscape_Task1.png`, `Simscape_Task2.png` | 3D robot with the full C1 controller, camera delay 50 ms |
| `2_Controller_Test/ControllerTest_Task1.png`, `ControllerTest_Task2.png` | `ControllerTest.m` run with gear 1:10.65 and 1.4 m/s: feed-forward + scheduled LQR, no delays |
| `3_Controller_Comparison/ControllerComparison_Task1.png`, `ControllerComparison_Task2.png` | four controllers on the same robot, camera delay 50 ms |
| `3_Controller_Comparison/CameraDelayTest_Task2.png` | 50 to 200 ms camera delay, latency compensator on and off |
| `4_Gear_Ratio_Test/GearRatioTest_BothTasks.png` | total gear ratio 1:5 to 1:30 |
| `5_Kalman_Filter/KalmanFilter_Task1.png`, `KalmanFilter_Task2.png` | C1 with sensor errors, without and with the Kalman filter, 20 noise seeds |
| `5_Kalman_Filter/LaneCheck_BothLanesBlocked.png` | box in both lanes, lane check off and on |

`5_Kalman_Filter` is simulation with partly assumed sensor errors, not a result of the real robot.

The numbers are in the `data/` folder next to each plot. To redo them: `RunAllTests` in MATLAB, then in WSL
`python3 Results/MATLAB/make_plots.py`.

## Gazebo

Robot with 1.8 kg and 0.26 m track width, the same as the Simulink model. Recorded on 23 Dec.
File name: `Gazebo_<task>_<camera delay>_<run>.png`. All numbers: `Gazebo/gazebo_runs_summary.csv`.

| Plots | Test |
|---|---|
| `Task1_Straight_Lane/Gazebo_Task1_cam50ms_run1` to `run3` | straight lane, camera delay 50 ms, repeated 3 times |
| `Task2_Obstacle_Avoidance/Gazebo_Task2_cam50ms_run1` to `run3` | two obstacles, camera delay 50 ms, repeated 3 times |
| `Task2_Obstacle_Avoidance/Gazebo_Task2_cam150ms_run1`, `run2` | two obstacles, camera delay 150 ms, repeated 2 times |

The recordings are in `Gazebo/recordings/` (not in git).

### Results with the old robot values

`Gazebo/Old_robot_1.857kg_0.1885m/` holds the earlier results. Do not mix them with the ones above.
Every plot there has a brown "OLD ROBOT VALUES" bar on top.

| Plots | Old recording name |
|---|---|
| `Task1_cam50ms_run1` to `run3` | `task1_run1` to `task1_run3` |
| `Task2_cam50ms_run1` to `run3` | `task2_run1` to `task2_run3` |
| `Task2_cam50ms_run4`, `run5` | `run1`, `run2` |
| `Task2_cam50ms_run6` | `cam150` (the name said 150 ms, the recording has 50 ms) |
| `Task2_cam50ms_run7` | `cam150_2` (same) |
| `Task2_cam50ms_run8` | new, 23 Dec, recorded from this folder before the update |
| `Task2_cam150ms_run1`, `run2` | `cam150_3`, `cam150_6` |

Two recordings have no plot because the robot never moved: `Task2_cam300ms_did_not_start` (`cam150_5`)
and `Task2_cam500ms_did_not_start` (`cam150_4`).
