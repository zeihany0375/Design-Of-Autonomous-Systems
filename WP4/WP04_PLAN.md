# WP04 plan and progress

This is the approved WP04 plan, copied from the task prompt, with items ticked off as they are done.
It is for the WP04 implementer and for the team, to see the progress.
It starts with the environment check (Step 0a), the open blockers and the assumptions made.
**Current status: Step 0a done. Blocked: `amrSim.m` (the reference controller) is not in the repository.**

## Environment check (Step 0a, 2026-12-10)

| Item | Found | Notes |
|---|---|---|
| Operating system | Windows 11 Pro | |
| WSL2 distributions | `Ubuntu-24.04` (24.04.4), `Ubuntu` (24.04.3) | Both WSL version 2 |
| ROS 2 | Jazzy, in WSL `Ubuntu-24.04` only (`/opt/ros/jazzy`) | Not installed natively on Windows. `ros_gz_bridge`, `ros_gz_sim`, `xacro`, `diagnostic_msgs`, `robot_state_publisher`, `rosbag2_py` present |
| Gazebo | Harmonic, `gz sim` 8.10.0, in WSL `Ubuntu-24.04` | Comes with the ROS vendor packages |
| colcon | `/usr/bin/colcon` in WSL `Ubuntu-24.04` | |
| Python (WSL `Ubuntu-24.04`) | 3.12.3: numpy 1.26.4, scipy 1.11.4, pyyaml 6.0.1, pytest 7.4.4, matplotlib 3.6.3 | All needed libraries present. **All Python work runs here.** |
| Python (Windows) | 3.13.13, scipy missing | Not used, so nothing installed |
| MATLAB | R2025b Update 6 (`F:\Matlab`) | Simulink, Control System Toolbox and ROS Toolbox present |
| Git | Repository, remote `origin` = team GitHub repo | Branch `wp04-control` created from `main` (commit 9052f0f). Nothing pushed. |
| Repo path in WSL | `/mnt/f/Mechatronics/SemsterSeven/AutonomousSystems/Project/SimulationForControllers/Design-Of-Autonomous-Systems` | Build speed on `/mnt/f` to be checked in Step 2 |

## Blockers and findings

1. **`amrSim.m` is missing.** The prompt names `WP4/WP04_Simple/amrSim.m` as the source of truth. It is not in the folder, not in `WP04_Simple.zip`, and not anywhere on drive F:. `Benchmark.m` and the `.mat` results are missing too. Only `ControllerTest.m`, `GearSweep.m` and `Controller_Summary.md` exist. `ControllerTest.m` holds a simpler version (feed-forward + LQR, without the latency compensator, `protect` or `predictState`). Steps 0–6 need `amrSim.m`.
2. The MATLAB files sit one level deeper than in the prompt: `WP4/WP04_Simple/WP04_Simple/` and `WP4/WP02_Modeling/WP02_Modeling/`.
3. The team repo is no longer a scaffold. `mct443s_simulation` now has `worlds/task1.sdf`, `worlds/task2.sdf`, `config/bridge.yaml` and `launch/simulation.launch.py`. `mct443s_description` has `urdf/simulation.urdf.xacro`. `mct443s_navigation` has lane detection, obstacle detection and state estimation. Its `motion_controller.py` is still a one-line stub. Step 3 will reuse the team worlds and robot (as the plan allows) instead of adding WP04 copies.

## Assumptions

- All builds, tests and Python tools run in WSL `Ubuntu-24.04`. MATLAB runs on Windows.

---

## Approved plan (section 6 of the task prompt)

### Files WP04 creates (never edit other WPs' packages or the team's shared docs)

```
Design-Of-Autonomous-Systems/
  WP4/                                  WP04 home
    WP04_PLAN.md                        this plan, ticked off
    WP04_INTERFACES.md                  topics, frames, timing, requests to other WPs
    README.md                           index of everything in WP4 (what each file is, where to start)
    .gitignore                          *.zip, *.mat, build output
    WP04_Simple/, WP02_Modeling/        existing, reference only (amrSim.m is edited only for bug fixes)
    matlab/
      wp04_lib/          verbatim copies of the amrSim local functions
      wp04_checkLib.m    fails if any wp04_lib function differs from WP04_Simple/amrSim.m
      wp04_generateGains.m   -> src/amr_control/config/{robot_params,lqr_gains}.yaml
      wp04_dumpReference.m   -> small CSV test vectors + closed-loop logs for equivalence tests
      wp04_buildSimulink.m   builds AMR_C1.slx programmatically (bonus)
    docs/
      control_design.md   report chapter (readable, with figures)
      hardware_kit.md     WP05 adaptation procedure + tuning guide
    results/
      RESULTS.md          one summary table + links to plots
      plots/*.png, logs/*.csv
  src/amr_control/                      ament_python package (must live in src/ for colcon)
    amr_control/
      params.py        load YAML, derive m_eq, J_eq, motor constants (massAdd, gear scaling)
      feedforward.py   voltage feed-forward (amrSim feedforward)
      gains.py         linModel, zoh, dlqr, gain interpolation + e_y fade
      protection.py    steering priority, ±V_bat, current band (amrSim protect)
      predictor.py     time-stamped ring buffers + predictState
      path.py          buildPath from segments, windowed nearest point (−30/+150 samples), errors
      profile.py       profileGen
      core.py          ControllerCore.step(t) -> command, diagnostics (no ROS imports)
      path_tracking_controller.py   ROS node, 100 Hz timer wrapping core.py
      sim/motor_emulator.py, sim/fake_lane_sensor.py, sim/task2_ref_stub.py   (simulation only)
    config/robot_params.yaml, lqr_gains.yaml, controller.yaml   (every entry commented with units)
    launch/controller.launch.py, sim_task.launch.py
    sim/worlds/task1.sdf, task2.sdf ; sim/urdf/amr_gz.urdf.xacro ; sim/bridge.yaml
    tools/generate_gains.py, offline_sim.py, analyze_run.py, make_plots.py,
          hw/{motor_step_test.py, fit_motor.py, calib_encoders.py, measure_latency.py}
    test/ test_feedforward.py, test_gains.py, test_protection.py, test_predictor.py,
          test_path_profile.py, test_equivalence.py, test_offline_tasks.py, data/*.csv
    README.md
```

### Interfaces (in `WP4/WP04_INTERFACES.md`; standard messages only)

| Topic | Type | Owner | Meaning |
|---|---|---|---|
| `/lane/pose` | geometry_msgs/PoseStamped | WP01 | stamp = image capture time. position.y = axle-centre offset from the centre of the detected lane [m, left +]. Yaw = heading relative to the lane [rad]. position.x = look-ahead distance of the measurement [m] (0 = at the axle; otherwise WP04 converts y_axle = y_la − L·sinψ). Published only when valid. |
| `/joint_states` | sensor_msgs/JointState | WP01 sim / WP05 hw | wheel velocities [rad/s]; joint names are a parameter |
| `/imu/data` | sensor_msgs/Imu | WP01 / WP05 | angular_velocity.z = yaw rate [rad/s] |
| `/battery/state` | sensor_msgs/BatteryState | WP05 | voltage [V], used for duty = V/V_bat |
| `/planning/path_segments` | std_msgs/Float64MultiArray | WP03 | [x0, y0, psi0, then rows type, length, p1, p2]. amrSim buildPath format: 1 straight, 2 arc, 3 clothoid κ0→κ1, 4 quintic lane change (p1 = lateral shift). Track frame. A new message triggers a replan. |
| `/task/state` | std_msgs/String | WP03 | IDLE / RUN / STOP |
| `/motor/cmd_voltage` | std_msgs/Float64MultiArray | WP04 → WP05 | [V_R, V_L] [V], LQR + feed-forward output after protection |
| `/motor/cmd_duty` | std_msgs/Float64MultiArray | WP04 → WP05 | [d_R, d_L] [−1..1] = V / V_bat_measured; applied as PWM |
| `/control/diagnostics` | diagnostic_msgs/DiagnosticArray | WP04 | readable key/values at 10 Hz |
| `/control/debug` | std_msgs/Float64MultiArray | WP04 | 100 Hz numeric log, documented layout |

Track frame: x along the road from the start line (reset to 0 on RUN); y lateral (0 = road centre line in Task 2, lane centre in Task 1); ψ heading. Encoder v and IMU Ω propagate the pose; a camera measurement corrects y and ψ at its timestamp. Lane identity (right −0.2 m, left +0.2 m) = lane centre nearest the predicted y.

### Step 0 – Setup and baseline

- [x] Environment check (section 1) and git branch `wp04-control`. Create `WP04_PLAN.md`, `README.md`, `.gitignore`.
- [ ] Run amrSim in MATLAB: C1, task1 and task2, gear 10.65, massAdd 0.4, v_max 1.4. Reference-number table here. Run ControllerTest.m once with the same settings; save its figure to `WP4/results/plots/`. **Blocked: amrSim.m missing.**
- [ ] Review amrSim for bugs: predictor indexing vs Uiss and nAct; vG lower bound max(v_top, 0.4); dvds after replans; stop logic. Real bugs: report, fix in own commit, rerun baseline.

### Step 1 – Offline gain tools (single-command regeneration)

- [ ] `WP4/matlab/wp04_lib/` verbatim copies + `wp04_checkLib.m`.
- [ ] `wp04_generateGains.m` and `tools/generate_gains.py`: parameters as amrSim, vG, LQR gains at 6 speeds, commented YAML with generation header, readable gain table.
- [ ] One command regenerates `lqr_gains.yaml` from `robot_params.yaml`. Test: Python and MATLAB gains equal to 1e-9.

### Step 2 – ROS 2 package amr_control

- [ ] Pure modules port amrSim function by function, each with a unit test.
- [ ] `core.py` 10 ms step: buffers → predictor → nearest path point → reference (index + 2) → law (FF − K(v_r)e with e_y fade) → protection → stop logic.
- [ ] Node: 100 Hz timer (sim time), callbacks fill time-stamped buffers, publishes commands, diagnostics, debug.
- [ ] Output = exact amrSim C1 voltages; `/motor/cmd_voltage` and `/motor/cmd_duty`. One controller, one output mode.
- [ ] Safety events with readable log messages: zero output until valid + RUN; camera age > 0.3 s dead-reckon; > 0.6 s controlled stop at a_max/2; watchdog; STOP; stop at stop_x.
- [ ] Every number in a commented `controller.yaml`; `controller.launch.py` loads the 3 YAML files.

### Step 3 – Gazebo integration (sim-only helpers in amr_control/sim)

- [ ] Use WP01 worlds and robot if delivered, otherwise minimal WP04 fixtures (task1/task2.sdf, amr_gz.urdf.xacro, bridge.yaml).
- [ ] `motor_emulator`: amrSim robot() dynamics with DC motors (RK4 at 2 ms), voltage in, v and Ω to DiffDrive cmd_vel, motor currents published.
- [ ] `fake_lane_sensor`: ground truth at 30 Hz, `/lane/pose` stamped at capture time, delayed by cam_delay, optional noise and dropouts; launch argument switches to WP01's detector.
- [ ] `task2_ref_stub`: amrSim LiDAR rule from `/scan`, publishes `/planning/path_segments` and `/task/state` (test stub only).
- [ ] `sim_task.launch.py task:=1|2 cam_delay:=0.05`, recorded with ros2 bag.
- [ ] `tools/analyze_run.py <bag>`: metrics table, appends to `results/logs/runs.csv`, plots to `results/plots/`.

### Step 4 – Tests

- [ ] Unit tests (feed-forward, LQR stability + YAML match, interpolation and fade, protection, predictor, path κ and dκ/ds, profile limits).
- [ ] Equivalence (a) function level ≤ 1e-9.
- [ ] Equivalence (b) closed loop: U within 1e-3 V each step, T_finish within ±1 step; overlay plot.
- [ ] Offline task tests: 0 tape contacts; latency sweep 50/100/150/200 ms table and plot.
- [ ] Gazebo: 3 runs per task, numbers from `analyze_run.py`.
- [ ] Update `results/RESULTS.md`.

### Step 5 – Hardware adaptation kit for WP05

- [ ] Motor identification (`fit_motor.py`), calibration, latency, battery.
- [ ] One-command gain regeneration, staged tests with pass criteria.
- [ ] Tuning guide table.

### Step 6 – MATLAB/Simulink bonus

- [ ] `wp04_buildSimulink.m` builds `AMR_C1.slx` (named, colour-grouped subsystems; task selector; scopes).
- [ ] Check against amrSim (T and peak e_y within a few percent); save scope plots.

### Step 7 – Documentation

- [ ] `src/amr_control/README.md`
- [ ] `WP4/WP04_INTERFACES.md` (with requests to WP01, WP03, WP05)
- [ ] `WP4/docs/control_design.md`
- [ ] `WP4/README.md` final index

### Verification (end to end)

- [ ] MATLAB and Python gain generators give identical YAML.
- [ ] `colcon build` / `colcon test` / `colcon test-result --verbose`: all pass.
- [ ] `offline_sim.py --task 1|2` reproduces the Step 0 reference numbers.
- [ ] Gazebo runs recorded and analysed; results in `RESULTS.md`.
- [ ] Readability check of every Markdown file, plot, YAML file and terminal output.
