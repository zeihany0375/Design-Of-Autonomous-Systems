# Hardware kit: bringing controller C1 onto the real robot

This is the bench checklist for the first runs on the real robot. Work through it in order.
Steps 1–4 replace datasheet guesses with measured values, step 5 recomputes the gains, and
steps 6–7 raise the speed in stages, each with a pass/fail test. The controller itself is not
changed. **Status: written and tested only on simulated or synthetic data; not run on hardware yet.**

## What you need

| Item | Used in | Note |
|---|---|---|
| Robot on blocks (wheels free) | 1, 3 | a box under the chassis |
| Multimeter | 1 | winding resistance $R_a$ |
| 5 m tape line, tape measure | 2, 6 | the straight Task 1 lane works |
| Charged battery | all | log its voltage on `/battery/state` |
| WP05 driver node | all | subscribes `/motor/cmd_duty`, publishes `/joint_states` and `/imu/data` |
| WP01 lane node | 3, 6, 7 | publishes `/lane/pose` (see [WP04_INTERFACES.md](../WP04_INTERFACES.md)) |

Every tool below is installed with the package: `ros2 run amr_control <tool>.py`. Paths are
relative to `src/amr_control`. Values go into two files:
[config/robot_params.yaml](../../src/amr_control/config/robot_params.yaml) (robot and motor) and
[config/controller.yaml](../../src/amr_control/config/controller.yaml) (timing and sensors).

| Symbol | Meaning | Unit | Where it goes |
|---|---|---|---|
| $R_a$ | motor winding resistance | Ω | `identified_R_a` |
| $k_t$, $k_e$ | torque and back-EMF constants at the wheel | N·m/A, V·s/rad | `identified_k_t`, `identified_k_e` |
| $I_0$ | friction (no-load) current | A | `identified_I_0` |
| $T_{rr}$ | rolling-resistance torque per wheel | N·m | `identified_T_rr` |
| $r_{enc}$ | effective wheel radius seen by the encoders | m | `encoder_wheel_radius` |
| $b$ | effective track width | m | `track_width` |
| $T_{act}$ | command-to-motion delay | s | `actuation_delay` |
| $V_{bat}$ | battery voltage under load | V | `battery_voltage` |

## 1. Motor identification

**Safety:** the controller must not run during steps 1–3. These tools and the controller both
publish on `/motor/cmd_duty`.

1. Measure $R_a$ at the motor terminals with the rotor blocked. Take 4 rotor positions and use the mean.
2. Wheels on blocks: `ros2 run amr_control motor_step_test.py --mode blocks --out blocks.csv`
3. Robot on the floor, with 3 m of free space ahead:
   `ros2 run amr_control motor_step_test.py --mode floor --out floor.csv --max-duty 0.6`
4. Optional, for gear backlash: `--mode reversal --out reversal.csv`. Look at the wheel speed around
   each sign change. A dead time above 30 ms is worth reporting.
5. Fit: `python3 tools/hw/fit_motor.py --blocks blocks.csv --floor floor.csv --R-a <measured>`
6. Paste the printed `identified_*` lines into `robot_params.yaml`.

Pass: the left and right fits differ by less than 10 %, and the fitted curve in
`WP4/results/plots/motor_fit.png` lies on the measured points. The fit was checked with
`--demo` (synthetic data, plot `motor_fit_demo.png`): $k_e$ within 0.01 %, $k_t$ +3.8 %,
$T_{rr}$ +7 %, $I_0$ −1.5 %.

## 2. Encoder and track-width calibration

1. Push the robot by hand exactly 5.00 m along the tape:
   `ros2 run amr_control calib_encoders.py --straight --distance 5.0`
   Put $r_{enc}$ into `controller.yaml encoder_wheel_radius`. Pass: left and right differ by less than 2 %.
2. Turn the robot in place 10 times:
   `ros2 run amr_control calib_encoders.py --turn --turns 10 --r-enc <r_enc>`
   Put $b$ into `robot_params.yaml track_width`.

Why this matters: in Gazebo the encoder radius was 0.6 % off from the true one. That alone
raised the Task 2 peak lateral error from 2 mm to about 10 mm (see
[RESULTS.md](../results/RESULTS.md)).

## 3. Latency

1. Camera: `ros2 run amr_control measure_latency.py --camera --seconds 20`. This gives the time
   from stamp to arrival and the frame rate.
2. **LED test** (time before the stamp, which the tool cannot see). Point the camera at an LED
   that a GPIO pin switches, and log the switch time. Find the first frame that shows the LED on.
   Then: time before stamp = frame stamp − switch time. Do it 10 times.
3. Actuation (robot on blocks):
   `ros2 run amr_control measure_latency.py --actuation --duty 0.4 --repeats 10`
   Put the printed value into `controller.yaml actuation_delay`.

The controller corrects the camera delay itself from the stamp, so no setting is needed for it.
The stamp must be the **capture** time. Pass: camera delay (stamp to arrival, plus time before
the stamp) below 150 ms. Simulation showed no contacts up to 200 ms (latency sweep in RESULTS.md).

## 4. Battery

Check that `/battery/state` publishes the voltage under load. The controller converts volts to
duty with the live value. If the topic goes silent for 2 s it falls back to
`battery_voltage_default`. Set `battery_voltage` in `robot_params.yaml` to the lowest voltage seen
while driving at full speed. It sets the voltage limit the gains are designed for.

## 5. Regenerate the gains

```
ros2 run amr_control generate_gains.py
```

This prints the gain table. Pass: every row says `PASS` (all closed-loop poles inside the unit
circle). Then restart the controller. With `colcon build --symlink-install` there is no need to rebuild.

## 6. Speed stages (Task 1, straight lane)

Set `v_max` in `robot_params.yaml`, regenerate the gains (step 5), and do 3 runs per stage.
Record each run and score it:

```
ros2 bag record -o s1_run1 /control/debug /control/diagnostics /lane/pose /motor/cmd_duty /joint_states
ros2 launch amr_control controller.launch.py task:=1
ros2 topic pub --once /task/state std_msgs/String "data: RUN"
python3 tools/hw/score_hw_run.py s1_run1 --straight
```

| Stage | `v_max` [m/s] | Pass (all 3 runs) |
|---|---|---|
| 1 | 0.4 | peak camera offset < 30 mm, saturation < 30 %, no tape contact (watch) |
| 2 | 0.8 | same |
| 3 | 1.1 | same |
| 4 | 1.4 | same; finish time within 10 % of the simulation (7.7 s) |

Stop at the first failed stage and use the tuning guide below. Keep `/control/diagnostics` open
(`ros2 topic echo /control/diagnostics`). Its `state` changes to `DEAD_RECKON` or `STOPPING`
when the camera is late.

## 7. Task 2

Run Task 2 at the last speed that passed, with the WP03 planner (or `task2_ref_stub`) sending
the path. `score_hw_run.py` without `--straight` reports the camera offset only as information,
because it is not an error during lane changes. Judge the run by eye, from a video or the
marks: no tape contact and no obstacle touched. Pass: 3 clean runs.

## Tuning guide

Only the inputs below are meant to change. The controller structure stays fixed.

| Symptom | Likely cause | What to change |
|---|---|---|
| Slow weave at all speeds | delay longer than assumed | measure again (step 3): `actuation_delay`, camera stamp |
| Weave only at high speed | heading gain too low at speed, or camera delay | check the camera stamp; then lower `allowed_e_psi_deg` (stronger heading gain) |
| Robot drifts in x during Task 2 lane changes | encoder radius | redo step 2 |
| Saturation > 30 % | too little voltage headroom | lower `v_max` or `a_max`; check `battery_voltage` |
| Jerky voltages, motor noise | gains too high for the sensor noise | raise `allowed_e_y` / `allowed_e_psi_deg` (softer) |
| Robot stops in the middle | camera silent > 0.6 s | check the WP01 node rate; `cam_timeout_stop` is a safety setting, do not raise it above 1 s |
| Heading jumps on lane edges | lane identity switch | check `lane_centres_task*` in `controller.yaml` |
| Motor hot after a few runs | no thermal model; stall currents | pause between runs; report it (open risk) |

After every change of `robot_params.yaml`, regenerate the gains (step 5).
