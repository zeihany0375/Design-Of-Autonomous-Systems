# Validation

> Archive. These scripts and results belong to the earlier `mct443s_navigation` package on `main`. They are kept unchanged and do not run on this branch. Use `score_course.py` in `mct443s_simulation` to score the current nodes.

Record simulation and hardware results for both tasks. Retain all timed trials and identify the best completion time for each task. The brief allows three runs per task and at most five minutes between runs.

| Run ID | Simulation or hardware | Task | Completion time (s) | Completed? | Wheel-tape contacts | Collisions | Notes or evidence |
| --- | --- | --- | --- | --- | --- | --- | --- |
| | | | | | | | |

| Check | Expected observation |
| --- | --- |
| Task 1 nominal run | Robot maintains lane center, a stable heading, and controlled speed over 10 m. |
| Task 2 nominal run | Live detections precede right-to-left and left-to-right lane changes. The robot completes the track without collision. |
| Task 2 shifted obstacle in simulation | The lane-change request follows the sensed obstacle. This is an engineering check alongside the fixed-position course. |
| Sim-to-hardware integration | Camera, IMU, range sensor, and encoder data reach the expected nodes, and the command reaches the selected driver. |

Keep raw recordings under the ignored `validation/raw/` directory. Record the code commit and important settings alongside processed results.
