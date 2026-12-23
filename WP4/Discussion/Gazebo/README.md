# Run the model in Gazebo

In PowerShell type `wsl -d Ubuntu-24.04`, then go to this folder:

```bash
cd "/mnt/f/Mechatronics/SemsterSeven/AutonomousSystems/Project/SimulationForControllers/Design-Of-Autonomous-Systems/WP4/Discussion/Gazebo"
```

| Step | Command | What it does |
|---|---|---|
| 1 | `bash run/1_build_and_test.sh` | build and 38 unit tests (needed once, and after a change in `src/`) |
| 2 | `bash run/2_offline_sim.sh` | quick check without Gazebo |
| 3 | `bash run/3_gazebo_watch.sh 2` | **watch the robot**, nothing saved. `1` = straight lane, `2` = obstacles |
| 4 | `bash run/4_gazebo_record.sh 2 Task2_cam50ms_run4` | record and score. Press Ctrl+C once after the robot stops |
| 5 | `bash run/5_analyze.sh 2 Task2_cam50ms_run1` | score a recording again |
| 6 | `bash run/6_score_robot.sh <run name>` | score a recording of the real robot |

For another camera delay add `cam_delay:=0.15` to step 3 or 4.
Use a new run name for every recording. Plots and numbers go to `../Results/Gazebo/`.
The workspace is `~/wp04_discussion_ws`, separate from the old `~/wp04_ws`.
