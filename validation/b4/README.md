# B4 independent validation

> Historical branch results. See the [final live measurements](../../FINAL_REPORT.md) and [current commands](../../run_simulation.txt) for the consolidated workspace.

The baseline was `a52c700313dc2feb0b986cd8ccb1e7333b3ba1b0`. All 81 existing offline regressions passed before the implementation. The final offline run passed **103 tests**, including 22 new assertions grouped as parametrized cases. The navigation package built in an isolated workspace, and all four navigation executables were registered. The method and interface are described in the [state estimation handover](../../docs/state-estimation.md).

## Checkpoints

| Checkpoint | Result | Evidence |
| --- | --- | --- |
| B4-A | PASS, foundation | Seven tests against analytic B1 paths, wheel signs, wrapping, rigid twist and axle offset, IMU rotation, bracketing and stationary gating. |
| B4-B | PASS, implementation checks | M1–M6 valid-output and covariance checks, M3 endpoint equivalence, scalar Joseph update, numerical EKF Jacobian and direct-history tests. |
| B4-C | Evaluation complete, provisional accuracy and relative-yaw gates FAIL | Independent E01–E09 matched replay. Provisional M2 selected on development scores. Held-out trajectory and consistency files preserve unsuccessful scenarios. |
| B4-D | PASS, isolated ROS communication and sustained timing | Package build, odometry/TF agreement, stale invalidation, history query, three 61 s bench runs isolated simulated-clock jump checks and previous stage smoke checks. Production bridge, computer, hardware and closed-loop behavior remain unverified. |

## Numerical findings

Ground truth is independently generated from piecewise analytic straight and circular segments. Sensor recordings quantize signed encoder positions and sample a noisy biased gyro. Faults affect measurements only. Development seeds 101–104 drive a bounded parameter search. The selected configurations are then frozen for the nominal held-out seeds 900–904 and disturbed seeds 1000–1004. The nominal set uses 600 ticks per turn, 50 Hz wheel and 100 Hz IMU, matched geometry, 0.01 rad/s white gyro noise, 0.025 m/s² accelerometer white noise per axis, ±0.018 rad/s constant bias, up to ±1 ms acquisition jitter and up to 5 ms delivery delay. These are bench settings and need hardware characterization.

| Method | Nominal position RMSE (mm) | Nominal heading RMSE (deg) | Disturbed position RMSE (mm) | Disturbed heading RMSE (deg) |
| --- | ---: | ---: | ---: | ---: |
| M1 | 0.11 | 0.023 | 685.22 | 17.15 |
| M2 | 16.05 | 0.423 | 250.03 | 6.17 |
| M3 | 16.05 | 0.423 | 250.03 | 6.17 |
| M4 | 15.18 | 0.401 | 288.07 | 7.18 |
| M5 | 17.82 | 0.414 | 247.67 | 5.84 |
| M6 | 17.82 | 0.414 | 247.67 | 5.84 |

Entries are means of per-trajectory RMSE on valid samples. All methods retained 100% of nominal continuous poses and 95.06% of disturbed continuous poses. The loss case contributes errors only while pose remains valid. Read availability alongside error. The development score combines normalized position, heading, velocity, delay and validity. The simplest method within 20% of the lowest score is selected using the fixed method order M1–M6. M2 scored 3.505 versus 3.461 for M4 and 6.722 for M1. M3 selected α=1, which gives M2 after calibration. M5/M6 modestly improved disturbed averages and added state/covariance complexity. M1 remained substantially more accurate on the nominal matched-geometry fixtures. M2 is the bench default for differential wheel-slip robustness and simplicity. Physical deployment selection remains open.

| Criterion | M2 result |
| --- | --- |
| Mathematical verification | PASS. M1 ideal maximum error about 2 × 10⁻⁹ mm and 3.1 × 10⁻¹² deg. Independent B1 comparisons and frame sign and offset checks pass. Full TF/odom comparison agrees in the DDS bench. |
| Nominal pose trajectory RMSE ≤50 mm; yaw RMSE ≤1° | FAIL. `two_changes` was 60.13 mm and 1.101°, ending 140.20 mm from truth. Bias accumulation and discretization of rate changes are limitations of gyro-integrated heading. |
| Nominal final error over 10 m ≤100 mm | PASS. Straight final error 12.88 mm. |
| Nominal speed, yaw-rate and measured delay | PASS. Worst RMSE 0.0068 m/s and 0.0289 rad/s. Worst measured source-interval response to 90% of a step 21.24 ms. The straight fixture has no yaw-rate step. |
| Nominal 100 ms relative translation, ≤5 mm RMSE and ≤10 mm max | PASS. Worst trajectory RMSE 0.164 mm and maximum 0.913 mm. |
| Nominal 100 ms relative yaw, ≤0.25° RMSE and ≤0.5° max | FAIL on maximum. Worst RMSE 0.078° and maximum 0.5275°. `two_changes` also exceeded the maximum at 0.5014°. |
| Disturbed relative motion | Common slip exceeded 10 mm translation max. Differential slip gave 4.54 mm translation RMSE and 0.530° max yaw. The injected gyro fault gave 0.979° yaw RMSE and 2.189° max; its trajectory heading RMSE was 28.39°. |
| History and continuity | Valid history on bracketed continuous intervals; analytic interpolation passes. The held-out wheel outage retained 199 of 370 continuous pose updates and invalidated the remainder. |

Relative comparisons pair measured encoder epochs nearest 100, 500 and 1000 ms, within ±11 ms, skip gaps exceeding 40 ms and compare truth at the same epochs. The separate history metric queries an interpolated pose 105 ms in the past and reports **absolute pose error** at that time. It includes estimator error. The exact-arc history test isolates interpolation error. Absolute duration, threshold crossings and jitter can affect relative maxima, especially near synthetic step transitions. B3-R2 readiness therefore remains open, including exact ray-time relative motion, physical scan timing and target-system measurement.

## Experiment evidence

| Experiment | Evidence and limits |
| --- | --- |
| E01 ideal motion | [ideal.csv](results/ideal.csv), independent B1 motion tests, geometry figure. Includes stationary, reverse, signed turns, near-zero curvature, 8-shaped, S-shaped, square, variable time and initial heading. Fused methods still see sampled rate transitions. |
| E02 geometry | [geometry_sensitivity.csv](results/geometry_sensitivity.csv). Radius, differential radius, one-wheel radius, track, offset and combined perturbations. Gyro can reduce geometry-induced yaw drift while radius scale error remains in distance. |
| E03 sensor noise | [sensor_stress.csv](results/sensor_stress.csv). Wrapped/unwrapped 0, 100, 300, 600 and 1200 ticks and gyro noise × bias grid. White synthetic noise with separate vibration and slip trials. |
| E04 slip | Same sensor stress file, four magnitudes with left, right and common slip compared across M1–M6. Injected faults demonstrate practical non-observability of common slip and ambiguity of disagreement. |
| E05 course motion | [held_out.csv](results/held_out.csv), [held-out trajectory](results/held_out_trajectory.png). Includes straight, slow, paired lane changes, figure-eight and lane-change maneuvers. The analytic trajectories use piecewise constant rates with discontinuous transitions. |
| E06 bias | [bias.csv](results/bias.csv), [calibration figure](results/geometry_calibration_and_alignment.png) and external-rotation unit test. Fixed, stationary and M5 online bias; 1, 2, 5 s windows, moving start, gyro drift/step and accelerometer vibration. The bench bias grid does not estimate physical stationary precision/recall or cover every fault combination. M6 online behavior is included in matched replay and the disturbance figure. |
| E07 tuning | [development.csv](results/development.csv), [tuning.csv](results/tuning.csv) and [frozen configuration](results/configuration.json). Bounded weight and Q/R choices. Initial covariance, update scheduling and integration policies are fixed within each method. This is a comparative search with a prespecified score and secondary consistency and timing evaluation. |
| E08 alignment | [alignment.csv](results/alignment.csv), wheel/IMU loss cases in held-out comparisons, synchronization and continuity unit tests. Wait values 0/10/20/30 ms; delay injection up to 0/5/10/20/50 ms per stream and jointly. Freshness and actual usable bracketing govern fallback. Arbitrary host clock and live bridge discontinuities remain integration work. |
| E09 consistency | [consistency.csv](results/consistency.csv), [sensitivity and consistency figure](results/sensitivity_and_consistency.png), [filter diagnostics figure](results/filter_diagnostics_and_relative_motion.png). |
| E10 ROS | [Smoke](results/ros_smoke.csv), [sustained runs](results/ros_runs.csv), [time windows](results/ros_windows.csv), [timing figure](results/ros_throughput_and_latency.png). |

With opposite 5% radius perturbations, yaw RMSE was 71.55° for M1, 0.309° for M2 and 4.27° for M5 on the same lane-change record. With a +5% separation perturbation, those values were 0.678°, 0.309° and 0.553°. On the slow-motion quantization case, the M2 speed RMSE fell from 0.0249 m/s at 100 ticks to 0.00645 m/s at 600 ticks and 0.00285 m/s at 1200 ticks. At 30% one-wheel slip, M2 reduced heading RMSE from 84.40° to 0.194° while speed RMSE remained 0.0732 m/s. These are injected perturbations.

With a 2 s calibration window and injected stationary drift, bias RMSE was 0.00324 rad/s with the fixed policy, 0.00084 rad/s with repeated stationary updates, and 0.00318 rad/s for the M5 online comparison. Calibration first completed at 5 s in the moving-start fixture after a stationary window became available. The deliberately external 0.2 rad/s rotation with stationary wheels was rejected by the stationary gate. The qualification thresholds must be checked against physical motion and vibration.

E09 uses one terminal three-dimensional pose NEES per independent seed, 30 seeds per tested method. Means for M2/M5/M6 are 2.31, 3.31 and 3.31. Each has 29/30 endpoints inside the marginal 95% χ²(3) interval. M5 and M6 record 90/8130 pre-adjustment NIS samples above the respective 95% bounds, about 1.11%, which is consistent with conservative nominal innovation covariance and temporal dependence. Mean NIS was 1.23 for M5 (2D) and 1.70 for M6 (3D). These checks characterize synthetic nominal trials. They do not establish physical uncertainty, bias calibration consistency or reliable confidence bounds under gross slip. The E07/E09 CSVs expose the candidate settings and metrics for review.

## ROS verification

Ubuntu 24.04.4 LTS, WSL2 kernel 6.18.33.2, ROS 2 Jazzy, Cyclone DDS RMW 2.2.4. Python and NumPy versions are in the configuration file. The bench used separate wheel, IMU, estimator, odometry, TF and optional diagnostics processes. Each sustained run measured 61 s after 4 s of warm-up, with an intentional 350 ms interruption after measurement. Wheel and IMU publishers delivered 3050 and 6100 inputs per measured run. Identical-state TF matched all 3050 odometry messages in each run. History queries succeeded 64/64 per run.

| Method / diagnostics | Odometry Hz | Nominal VALID retention | Core P95 (ms) | Callback P95 (ms) | Source latency P95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| M2 / enabled | 50.000 | 99.90% | 0.876 | 2.184 | 8.133 |
| M2 / disabled | 50.001 | 99.97% | 0.719 | 2.114 | 11.546 |
| M1 / enabled | 50.000 | 100% | 0.295 | 0.700 | 1.536 |

All runs passed the specified throughput, 99% valid retention, 2 ms core, 5 ms callback and 30 ms source latency gates. Unique odometry retention was 100%; 3 and 1 M2 intervals respectively were degraded. Each one-second window held 49–51 outputs and the peak in-flight upper bound was 2. No source-vs-monotonic timing divergence exceeded the 2 ms bench alarm. Most of the M2 on/off latency difference was in sync wait. Independent timing schedules prevent attributing the difference to diagnostic publication. The history query offline P95 is archived separately from filter evaluation metrics. Synthetic latency covers source stamping through DDS receipt, including sync and computation. It excludes physical acquisition, actual drivers, actuator response and Raspberry Pi performance. Diagnostics-off runs lack heartbeat-derived rejection and invalidation observations. Odometry validity and stale invalidation were observed in the enabled smoke run.

The isolated ROS clock check passed simulated-time activation, stale invalidation, backward reset, reinitialization and a forward jump reset.

Previous cross-process checks for the five B1 streams and prefixed static TF, B2 lane geometry, B3 classifications and B3-R1 uncertain clearance also passed. The existing B1 mock publisher shutdown race recurred during lane smoke cleanup after the expected B2 observations had been collected. B4 leaves that fixture unchanged.

## Approved decisions

| Decisions | B4 disposition |
| --- | --- |
| D50–D54 | D50 planar wheel/IMU state; D51 independent M1; D52 direct fusion before recursive filters; D53 no camera/LiDAR correction; D54 separate validation truth. |
| D55–D60 | D55 configurable signed wheels; D56 exact stable arc; D57 axle integration and rigid base shift; D58 timestamped positions; D59 configurable radii/track/offset; D60 plausibility, wrap and dropout checks. |
| D61–D66 | D61 rotate IMU into body; D62 stationary bias gate; D63 compare fixed, repeated stationary and online bias; D64 use acceleration for gating; D65 bracket and integrate gyro; D66 explicit initializing/degraded/invalid semantics. |
| D67–D72 | D67 incremental blend; D68 bounded adaptive weighting and unlabeled disagreement; D69 reduced [ω,bias] filter; D70 guarded online bias; D71 full planar EKF comparison; D72 transparent custom implementation. Optional `robot_localization` was not evaluated. |
| D73–D80 | D73 noise and encoder-quantization models; D74 time-scaled process noise and bounded tuning; D75 initial uncertainty floors and calibration; D76 observability limits; D77 pre-adjustment NIS and bounded R adjustment; D78 pose/twist covariance and frame coupling; D79 bounded valid history; D80 independent holdout and endpoint consistency checks. |
| D81–D86 | D81 standard odometry frames; D82 covariance and unobserved-axis policy; D83 opt-in single TF and separate truth; D84 per-quantity validity; D85 independent diagnostics; D86 bounded wait, expiry and reset. |
| D87–D91 | D87 matched replay; D88 trajectory, interval, velocity, response and covariance metrics; D89 approved gates applied and failures preserved; D90 provisional M2 by simplicity and disturbance performance; D91 reproducible scripts, CSVs and figures. |

## Reproduction

Run from the repository root. Numeric evidence and figures go to a separate directory to preserve the archive.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation"
export OPENBLAS_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/static/test_static.py
python3 -B validation/b4/run.py --out /tmp/mct443s-b4-offline
```

Use the system Jazzy Python and an isolated build. Install Cyclone DDS through the normal host package workflow if unavailable. Domain 91 is for independent testing only. Coordinate the domain, middleware, clock and discovery settings for integration.

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
repo="$PWD"
bench="$(mktemp -d /tmp/mct443s-b4.XXXXXX)"
source /opt/ros/jazzy/setup.bash
colcon --log-base "$bench/log" build --base-paths "$repo/src/mct443s_navigation" \
  --build-base "$bench/build" --install-base "$bench/install" \
  --packages-select mct443s_navigation
source "$bench/install/local_setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 pkg executables mct443s_navigation
python3 -B "$repo/validation/b4/ros_run.py" "$bench/smoke" --smoke
python3 -B "$repo/validation/b4/ros_run.py" "$bench/sustained"
python3 -B "$repo/validation/b4/ros_clock_smoke.py"
PYTHONPATH="$repo/validation/b4:$PYTHONPATH" python3 -B -c \
  'from pathlib import Path; from figures import render_ros; import sys; render_ros(Path(sys.argv[1]))' \
  "$bench/sustained"
```

Matplotlib is used for figure generation. Runtime requires NumPy and the declared ROS dependencies. The archived CSVs separate timing and ROS runs from deterministic replay. A new performance run produces host- and scheduler-dependent values.

## Batch 3 probabilistic motion validation

### Identification

For each ground-truth interval, project the displacement onto the midpoint heading and divide by `sinc(Δyaw/2)` to recover signed axle travel `Δs`. Wrap the heading difference and also compute the lateral component to identify departures from the differential-drive model. The equivalent wheel travels are `Δs − track × Δyaw/2` and `Δs + track × Δyaw/2`. Subtract measured signed wheel travel and sum each wheel's residual over the trial. Exposure `D` is the sum of absolute measured increments for that wheel. The residual measures disagreement between wheel travel and actual motion.

Within each distance and wheel group, estimate sample variance about the reference and disturbed means. Fit `k = max(0, Σ[D × (V_disturbed − V_reference)] / Σ[D²])` over the groups using mean disturbed wheel travel. The slope has units of metres. The 95% bootstrap ranges use 1,000 draws of whole paired trials within each target distance. The systematic fixture has only five independent pairs per distance, so its bootstrap range describes this fixture and sample.

- **Independent-error verification.** At 1 m and 2 m, 1,024 pairs per distance share endpoint encoder-position errors with σ = 0.15 mm. Disturbed trials add independent zero-mean wheel increments with variance `1e-5 m × |d|`. The fit was **9.61 × 10⁻⁶ m**, with a paired bootstrap range of **[9.12 × 10⁻⁶, 1.01 × 10⁻⁵] m**.
- **Systematic-slip fixture.** The existing B4 sensor generator used identical noise, quantization and delivery settings across five paired seeds at each distance, with disjoint seeds between distances. The disturbed settings applied +6% and +2% measured travel offsets to the left and right wheels. The constrained fit was **1.92 × 10⁻⁹ m**, with a paired bootstrap range of **[0, 4.63 × 10⁻⁹] m**. The change was predominantly in the residual mean. Both studies used analytic synthetic motion. Gazebo and hardware coefficients remain unidentified.

| Target (m) | Wheel | Mean measured travel ref → disturbed (m) | Mean residual ref → disturbed (mm) | Residual variance ref → disturbed (mm²) |
| --- | --- | ---: | ---: | ---: |
| 1 | Left | 1.000 → 1.060 | 0.017 → −60.013 | 0.00859 → 0.01608 |
| 1 | Right | 1.000 → 1.020 | 0.017 → −19.922 | 0.00859 → 0.00859 |
| 2 | Left | 2.000 → 2.120 | 0.029 → −119.959 | 0.00778 → 0.00778 |
| 2 | Right | 2.000 → 2.040 | 0.029 → −39.991 | 0.00778 → 0.01409 |

[Identification statistics](motion_noise_results/identification.csv) · [Systematic trial residuals](motion_noise_results/identification_trials.csv) · [Residual variance plot](motion_noise_results/wheel_variance.png)

### Held-out estimator comparison

Five recordings use seeds 901–905, disjoint from the identification seeds 443–452. Each has a 2.4 s stationary start, a straight segment, an in-place rotation and a curve. Each method receives the same 50 Hz, 600-count wheel and 100 Hz IMU recordings with the systematic-slip settings. The comparison uses 0 → 1e-5 m as a **provisional sensitivity test**. Validity is the fraction of expected wheel updates with a continuous pose, including the existing startup fallback for M2 and M6. Each configuration returned 100% continuous poses.

| Method | Position RMSE (mm) | Heading RMSE (°) | Final position (mm) | Final absolute heading (°) | Horizontal coverage (%) | Heading coverage (%) | Terminal NEES |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| M1 | 115.46 → 115.46 | 10.05 → 10.05 | 252.23 → 252.23 | 19.67 → 19.67 | 27.45 → 27.66 | 29.15 → 29.70 | 148.28 → 56.53 |
| M2 | 28.90 → 28.90 | 0.128 → 0.128 | 31.03 → 31.03 | 0.254 → 0.254 | 27.62 → 27.87 | 100 → 100 | 40.96 → 28.14 |
| M6 | 36.49 → 30.08 | 1.128 → 0.314 | 73.48 → 42.28 | 3.424 → 1.088 | 27.62 → 27.87 | 89.87 → 100 | 79.07 → 33.58 |

Metrics in the table are equally weighted means across trials. The 95% horizontal confidence ellipse uses χ²(2) threshold 5.991, and heading uses ±1.96σ with wrapped error. NEES uses a positive-definite solve of the planar covariance in the same frame as the error. No matched samples were excluded for invalid covariance or missing truth. For each method and model, **0/5** independent terminal NEES values fell within the marginal 95% χ²(3) interval. Trajectory coverage and per-trial mean NEES are descriptive because adjacent samples are dependent. The wider model reduced NEES, while horizontal coverage stayed near 28% and the systematic bias remained evident. M6 improved on this fixture, with M2 giving the lowest position and heading RMSE in the comparison. Persistent slip, geometry errors and lateral skidding remain outside the validated model.

[Configuration and fits](motion_noise_results/configuration.json) · [Per-trial metrics](motion_noise_results/replays.csv) · [Estimator and covariance summary](motion_noise_results/comparison.csv) · [Representative trajectory, errors and confidence ellipses](motion_noise_results/held_out_motion.png)

### Gazebo readiness and recording

The first stationary nominal Task 2 check used Jazzy, Harmonic, the monochrome camera, 600 encoder counts and estimator ticks of 600. Wheel acquisition was **1,000 Hz**, IMU was **100 Hz**, and the received odometry stream was **744.20 Hz** in simulation time. The odometry rate measures published accepted updates observed by the bag recorder. All 3,786 odometry stamps matched a recorded wheel stamp with valid IMU brackets, and all 101 M2 diagnostics reported `VALID` with gyro fusion. Neither wheel nor odometry met the 45–55 Hz readiness band. [Readiness metrics](motion_noise_results/gazebo_readiness.json)

A second stationary capture paired all 4,057 wheel stamps with Gazebo truth and retained the MCAP bag, truth CSV and parameters under `validation/raw/motion_noise_readiness` on the validation machine. Wheel and observed odometry rates were 1,000 Hz and 758.81 Hz. Live diagnostics reported `VALID`. Offline replay latched continuity loss and an instrumented replay counted seven encoder queue overflows. The 20 identification runs and five held-out motion runs were blocked by the sampling mismatch and lack of a supplied disturbance. Batch 1's stress initialization, RGB throughput and time-only reset issues remain open. Member A should confirm the 50 Hz publication and estimator update path, provide the disturbance and confirm its repeatability. Use a fresh simulation per run. [Capture and replay check](motion_noise_results/gazebo_capture_check.json) · [Batch 1 results](../sensor_noise/README.md)

### Batch 3 reproduction

From the repository root, use the Jazzy environment and the installed workspace for ROS checks. NumPy and Matplotlib are sufficient for the synthetic command.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/mct443s_navigation:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1
python3 -B validation/b4/motion_noise.py /tmp/mct443s-batch3
python3 -B -m pytest -q -p no:cacheprovider validation/b4/test_motion_noise.py \
  src/mct443s_navigation/test/test_state_foundation.py \
  src/mct443s_navigation/test/test_state_estimation.py validation/integration
```

The focused suite reported **57 passed**. To repeat the readiness check, use the [same-host DDS settings](../../docs/gazebo-simulation.md#same-host-perception-check), a free ROS domain and a fresh Gazebo partition shared with the capture terminal. In a fresh trial directory, save a copy of the installed simulation's `gazebo_perception.yaml` with `ticks: 600` and `motion_noise_per_m: 0.0` under the state estimator's parameters. Start simulation and navigation in separate terminals.

```bash
description_share="$(ros2 pkg prefix --share mct443s_description)"
ros2 launch mct443s_simulation simulation.launch.py world:=task2 headless:=true \
  camera_config:="$description_share/config/camera_mono.yaml" \
  sensor_noise_profile:=nominal sensor_noise_seed:=443
```

```bash
ros2 launch mct443s_navigation perception_estimation.launch.py \
  config_file:="$trial/gazebo_perception.yaml" base_frame:=base_footprint \
  odom_topic:=/odom publish_odom_tf:=true
```

Capture truth first and keep it running past the final wheel stamp. The example uses a finite capture window from each terminal. Supply the same existing `trial` path in both terminals.

```bash
gz topic -e -t /world/task2/pose/info --json-output -d 15 \
  | python3 -B validation/b4/gazebo_motion.py truth auto_car "$trial/truth.csv"
```

```bash
timeout -s INT -k 4 9 ros2 bag record --use-sim-time -o "$trial/bag" \
  /clock /joint_states /imu/data /odom /perception/diagnostics
python3 -B validation/b4/gazebo_motion.py readiness "$trial/bag" \
  --encoder-counts 600 --estimator-ticks 600
```

Use the world pose of `auto_car`, whose reference point is the model's `base_footprint`. Child poses in the Gazebo pose array can be parent-relative. For a verified world pose of `base_link`, record that truth point so replay can subtract the 0.057226 m axle offset along the sample heading. Replay interpolates supported intervals in SE(2), rebases at the first wheel acquisition and preserves sensor acquisition and bag delivery stamps. The raw bag retains original wheel velocities, IMU covariances, estimated pose and covariance, and estimator diagnostics.

Save each trial's exact `gazebo_perception.yaml` and a `metadata.json` with `seed`, `trajectory`, `condition` (`reference`, `disturbed` or `readiness`), `distance_m` (identification only), `truth_point`, `encoder_counts`, and `sensor_noise` (profile and any overrides). Include a stationary calibration window before movement. Once the readiness gate passes, use five matched reference/disturbed seed pairs at each of 1 m and 2 m, then five new disturbed seeds for the straight–rotation–curve holdout. Pass the trial directories after the output directory.

```bash
python3 -B validation/b4/gazebo_motion.py capture-check validation/raw/motion_noise_readiness
python3 -B validation/b4/gazebo_motion.py identify "$fit_output" "${identification_trials[@]}"
python3 -B validation/b4/gazebo_motion.py replay "$replay_output" "${held_out_trials[@]}" \
  --fit "$fit_output/fit.json"
```

For a sensitivity comparison, omit `--fit` to use 1e-5 m. The fit file retains identification seeds, and held-out replay rejects overlap.
