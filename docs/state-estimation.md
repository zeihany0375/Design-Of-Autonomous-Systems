# B4 state estimation and integration handover

B4 estimates local planar motion from wheel positions and the IMU gyroscope. The provisional bench default is M2, encoder distance with calibrated gyroscope heading increments. Synthetic results establish mathematical correctness and bench feasibility. The nominal two-lane-change case misses pose targets, and physical validation and planner acceptance remain open. See the checkpoint record, per-method comparisons, figures and reproduction commands in [B4 validation](../validation/b4/README.md).

## Geometry and measurement model

The exported joint names are `Left_Wheel_Joint` and `Right_Wheel_Joint`. With the robot moving forward, the left joint angle decreases and the right increases. The rear axle midpoint lies 0.057226 m behind `base_link`, wheel separation is 0.18850 m, and the nominal wheel radii are 0.034 m. Confirm both effective radii, separation and signs under physical load. The exported IMU origin relative to `base_link` is approximately (−0.00057449, 0.00023966, 0.07543) m. Use the actual mount TF for rotation. Positive body x is forward, positive y is left, and positive yaw is counterclockwise about +z.

For joint position changes Δq, signed wheel distances are `dL = rL sL ΔqL` and `dR = rR sR ΔqR`. The axle increment is `d = (dL + dR)/2` and wheel heading increment is `θw = (dR − dL)/track`. With the chosen heading increment θ and current yaw ψ, the axle translation is `d sinc(θ/2)[cos(ψ+θ/2), sin(ψ+θ/2)]` and yaw advances by θ. Here sinc(x) = sin(x)/x, with limit 1. At offset a, the base pose adds `a[cos ψ, sin ψ]` at the updated yaw. The child-frame twist is `[d/Δt, aω, ω]` for the direct methods, with `ω = θ/Δt`. A pure axle rotation thus moves the base sideways and traces a circle of radius a around the axle.

Continuous positions are the default. For wrapped positions, use the shortest signed difference only when the interval and configured rotation bound guarantee an unambiguous result. Invalid or excessive increments can break the local pose chain. Encoder velocity arrays are optional. The estimator uses position differences because they preserve displacement at low speed and across irregular intervals.

The adapter rotates gyro and specific force into the body frame using source-time IMU TF. Gyro orientation is unused. The interval yaw observation is the trapezoidal integral of the rotated z-rate minus bias times interval length. Interpolate at encoder interval edges only with bracketing IMU samples. Specific force checks stationary plausibility. Integrating it as velocity would require gravity, attitude, bias and lever-arm characterization. The stationary gate combines both wheel speeds, gyro magnitude/spread and acceleration magnitude/spread during a configurable window. Start level and stationary for at least two seconds with good sensor delivery. Slow external rotation below the thresholds can contaminate calibration. Fixed policy holds the first qualified bias and stationary policy permits updates during later qualified stops.

## Estimator methods and uncertainty

| Method | Model and tradeoff |
| --- | --- |
| M1 | Wheel distance and wheel yaw. Independent baseline and useful with verified encoder measurements and low slip. |
| M2 | Wheel distance with bias-corrected gyro yaw. Preserves simple interval response and reduces differential wheel-slip heading error. Common wheel slip still corrupts distance. |
| M3 | Fixed increment blend θ = (1−α)θw + αθg. α=0 reproduces wheel increments and α=1 reproduces M2 after initialization. |
| M4 | Bounded blend combining the configured gyro preference with the relative measurement variances. Disagreement is reported without assigning a fault to either sensor. |
| M5 | Reduced rate state [ω, gyro bias], with an auxiliary correlated pose propagation. Correct using wheel rate and raw gyro rate, then integrate wheel distance and filtered yaw. Correlation from successive encoder increments and the shared distance/angular measurement is approximated. |
| M6 | Planar EKF with [x, y, ψ, v, ω, bias]. Correct the interval rates from correlated wheel v/ω and raw gyro, then propagate pose through the exact arc Jacobian. Encoder pose is never supplied as a second measurement. |

In the filters, P describes state uncertainty, Q adds time-scaled random-walk uncertainty and R describes measurement uncertainty. Kalman correction uses residual `ν = z−Hx`, `S = HPHᵀ+R`, gain `K = PHᵀS⁻¹` and the Joseph covariance update `(I−KH)P(I−KH)ᵀ+KRKᵀ`. For [ω, bias], H has rows [1,0] and [1,1], giving rank two only while both measurements are informative. Large disagreement inflates both angular measurement variances by a bounded factor. This protects the bias update from some disturbances without proving which source is reliable.

Gyro covariance is rotated and integrated using trapezoidal weights, with a 0.01 rad/s standard-deviation fallback for unspecified covariance and a calibration-based white-noise floor. Bias uncertainty uses the stationary sample statistics and a floor. Arc and base-offset Jacobians propagate pose covariance, and the rigid-body twist Jacobian propagates the lateral velocity and its correlations. Initial global pose, absolute heading and common-mode wheel slip are unobservable.

### Distance-dependent wheel uncertainty

The baseline per-wheel displacement variance combines the existing fixed floor and a quantization term for the difference of two encoder positions. For wheel radius `r_i` and effective counts per wheel revolution `ticks`, the quantization variance is `(2π r_i / ticks)² / 6` when `ticks > 0`, and zero otherwise. The distance-dependent model uses the same signed wheel distances as the deterministic motion model.

```text
variance_i = wheel_sigma_m² + quantization_variance_i + motion_noise_per_m × |d_i|
Σ_wheel = diag(variance_L, variance_R)
Q_u = J Σ_wheel Jᵀ,  J = [[1/2, 1/2], [−1/track, 1/track]]
```

`wheel_sigma_m` and `d_i` are in metres. `motion_noise_per_m` has units m²/m (metres) and is shared by both wheels. It defaults to 0.0, which recovers the prior covariance. The provisional value `0.00001` adds about 3.16 mm of wheel displacement standard deviation over one metre under the independent-increment assumption. The added variance models uncertainty in how wheel rotation translates to robot motion. Encoder measurements enter the estimator as received. Additivity applies to the sum of individual wheel variances for monotonic travel and assumes independent increments and independent wheels.

M1 and the wheel fallback propagate the full distance–yaw covariance. Fused M2 uses its distance variance and the gyro heading covariance. M3 and M4 scale wheel yaw variance by the squared wheel weight and the cross-covariance by the wheel weight. M4 also uses the wheel yaw variance to set its gyro weight. M5 divides the wheel yaw variance by the squared interval duration for its rate update and uses the wheel distance variance in pose propagation. It retains the existing approximation of distance–yaw correlation. M6 divides the full distance–yaw covariance by the squared interval duration for its correlated wheel-rate update. The corrected filter covariance then propagates through the arc, with one wheel observation per interval.

To enable the experiment, copy the installed simulation `gazebo_perception.yaml` and edit these values under `/**/state_estimation` → `ros__parameters`. Use `ticks: 600` with the Batch 1 nominal or stress encoder profile. For a custom encoder resolution, enter the same effective count in both configurations. Use `ticks: 0` with unquantized encoders. The course launcher derives ticks from the effective simulation noise profile. For standalone estimation, set the matching value explicitly. The estimator uses `ticks` only to compute covariance.

```yaml
motion_noise_per_m: 0.00001
ticks: 600
```

```bash
ros2 launch mct443s_navigation perception_estimation.launch.py \
  config_file:="$PWD/gazebo_motion.yaml" base_frame:=base_footprint \
  odom_topic:=/odom publish_odom_tf:=true
```

Persistent slip, systematic radius or track errors, and correlated motion can invalidate the independent-increment model. The floor and the quantization approximation apply per interval, so their accumulated contributions depend on the sample rate. Adjacent encoder differences share a quantized position and can have correlated errors. Batch 1 observed 1,000 Hz wheel feedback in Harmonic against the intended 50 Hz. The 50 Hz synthetic replay establishes integration behaviour at that rate. Live covariance consistency remains unverified. [Batch 1 live results](../validation/sensor_noise/README.md)

#### Batch 2 validation

All 141 navigation, simulation sensor-noise, and integration regression tests passed in Ubuntu 24.04 with ROS 2 Jazzy. The estimator loaded both the default `(ticks=0, motion_noise_per_m=0.0)` and experimental `(ticks=600, motion_noise_per_m=0.00001)` Gazebo YAML at startup with M2.

For the synthetic comparison, [B4 replay](../validation/b4/run.py) evaluated one shared `slow` recording with seed 443, 50 Hz wheel samples, 100 Hz IMU samples, 600 counts per revolution, and 0.018 rad/s gyro bias. The 10.4 s trajectory consists of a stationary start, a straight segment and a curve. Each pair below runs from 0.0 to 0.00001 m. Terminal horizontal σ is `sqrt(Pxx + Pyy)`. All six replays produced 520 valid poses and ended in `VALID`.

| Method | Position RMSE (mm) | Heading RMSE (°) | Terminal horizontal σ (mm) | Terminal yaw σ (°) |
| --- | ---: | ---: | ---: | ---: |
| M1 | 0.0863 → 0.0863 | 0.02046 → 0.02046 | 21.719 → 24.290 | 2.0475 → 2.3813 |
| M2 | 0.4282 → 0.4282 | 0.05726 → 0.05726 | 15.749 → 15.876 | 1.3366 → 1.3366 |
| M6 | 0.5236 → 0.5212 | 0.05864 → 0.05982 | 15.456 → 15.660 | 1.2583 → 1.2795 |

M1 and M2 produced identical poses within each pair. M6 estimates changed slightly through the existing covariance-dependent Kalman gain. The replay verifies that the term reaches the intended covariance paths. It provides no hardware calibration or coefficient selection.

#### Batch 3 ground-truth evaluation

Batch 3 fits a shared variance-per-distance term to paired reference and disturbed wheel residuals. Signed ideal wheel travel comes from ground-truth axle arcs. Sensor delivery order feeds the same B4 estimator replay, with truth reserved for alignment and scoring. Independent synthetic errors recovered 9.61 × 10⁻⁶ m from a known 1.00 × 10⁻⁵ m input. The systematic-slip fixture fitted 1.92 × 10⁻⁹ m with an interval that included zero and large signed residual means. Held-out M1, M2 and M6 trials therefore compared the zero model with the provisional coefficient as a sensitivity check. None of the configurations reached nominal horizontal coverage.

The earlier stationary Gazebo readiness recordings matched the configured 600 encoder counts and estimator ticks and showed valid M2 gyro fusion. Wheel feedback was 1,000 Hz and observed estimator output was 744–759 Hz in simulation time. A synchronized truth and bag capture also reproduced an offline continuity loss at that input cadence. The [final live experiments](../FINAL_REPORT.md) now confirm 50 Hz wheel feedback and odometry, controlled WheelSlip and 17 synchronized recordings with continuous replay. The [handover](HANDOVER.md) reproduces the pilot identification. The follow-up random-contact fit in the final report selects 0.004333312980244574 m for the Gazebo configuration with team authorization. The standalone estimator default remains zero. [Batch 3 methods, results and reproduction](../validation/b4/README.md#batch-3-probabilistic-motion-validation)

## Running and consuming the estimate

Build and source the workspace with ROS 2 Jazzy. The executable launches with isolated development odometry; supply the real stream names or remap explicitly. For B1 fixtures run the separate cross-process validation commands in the [bench instructions](../validation/b4/README.md).

```bash
ros2 run mct443s_navigation state_estimation --ros-args \
  -p method:=M2 -p joint_topic:=/joint_states -p imu_topic:=/imu/data \
  -p imu_target_frame:=base_link -p publish_tf:=false
```

| Interface | Requirement |
| --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState`, acquisition stamp, radians, both driven joint names. Sensor-data best effort, volatile, depth 5. Bench input 50 Hz. |
| `/imu/data` | `sensor_msgs/msg/Imu`, acquisition stamp, source frame, rad/s and m/s², covariance conventions. Sensor-data best effort, volatile, depth 5. Bench input 100 Hz. |
| IMU TF and clock | Source-time transform from IMU frame to configured body frame. In simulation use one `/clock`, set `use_sim_time:=true` on the estimator and align publishers. Backward jumps, clock-source changes and forward jumps at least 1 s reset local state. A paused simulated clock pauses ROS-time freshness; test bridge stalls and host clock discontinuities during integration. |
| Odometry and TF | `nav_msgs/msg/Odometry`, reliable volatile depth 5. Pose in parent odom frame, twist expressed in child body frame. State stamp equals the encoder interval end. Both outputs carry identical pose and stamp when TF is enabled. Unsupported z, roll and pitch covariance diagonals are 1000. TF is opt-in and integration must assign one `odom → base_link` authority. |
| Development defaults | `/b4_dev/odom`, `b4_dev/odom` and `b4_dev/base_link`; `imu_target_frame` defaults to the child. Agree with Member A before opting into `production:=true` and `publish_tf:=true`. Truth uses a separate evaluation channel. |
| Diagnostics | `/b4_dev/diagnostics`, `diagnostic_msgs/msg/DiagnosticArray`, reliable volatile depth 5, nominal 20 Hz. Values include quantity-specific validity, source ages, status reason, bias, synchronization, covariance and disagreement. JSON values within key/value strings can be null for unavailable quantities. |
| History and reset | In-process SE(2) history retains 2 s and interpolates across gaps up to 40 ms. No extrapolation or interpolation across an invalid interval or reset. Relative transform expresses the end body frame in start body coordinates. Optional development JSON query/result topics use `start_s`, optional `end_s`, `valid` and `xy_yaw`. No relative covariance contract. `~/reset` uses `std_srvs/srv/Trigger` and establishes a new local origin. |

Default wait is 20 ms, gyro bracketing gap at most 25 ms, IMU freshness 50 ms and wheel freshness 100 ms. The alignment queue holds at most 16 pending wheel messages. `INITIALIZING` can provide a valid wheel-only pose after two accepted wheel samples while waiting for calibration. `DEGRADED` supplies wheel fallback when an aligned IMU interval is unavailable after calibration. `INVALID` latches lost pose continuity after irrecoverable encoder loss. Renewed wheel intervals can provide velocity in diagnostics, and a fresh calibrated gyro can report yaw rate independently. Invalid full pose suppresses fresh odometry and TF. Coordinate explicit reset and local-origin changes with consumers. A missing forward velocity must be treated as unavailable. The estimator issues no stop, resume or lane-change commands.

## Source map and integration work

| Source | Role |
| --- | --- |
| `core/kinematics.py`, `core/inertial.py` | Wheel validation, exact arc and frame transforms; IMU projection, bracketing and bias checks. |
| `core/estimation.py`, `core/sensor_alignment.py`, `core/motion_history.py` | M1–M6 models, covariance, causal waiting, degradation and bounded SE(2) history. |
| `state_estimation.py` | ROS topics, frame transforms, watchdog, reset, diagnostics and development history transport. |
| `fixtures/estimation_cases.py`, `validation/b4/` | Independent analytic truth, seeded sensor recordings, numerical and cross-process experiments. |

Member A must confirm the wheel publisher names and signs, encoder resolution and wrapping, effective geometry, IMU mount and noise under motion, sensor acquisition times and bridge QoS, simulated-time behavior, and truth/TF authority. Planning and control must agree on covariance use, age thresholds, startup and degraded transitions, reset ownership and invalid pose response. Physical LD06 ray timing and validated relative motion are prerequisites for a subsequent deskew investigation. B4 introduces no LiDAR, camera, mapping or absolute-position corrections.

## B4-R1 refinement

The two archived nominal yaw failures reproduced with the original inputs. Paired replay isolated the dominant effect to the acquisition phase of sampled gyro rates around abrupt angular-rate transitions. The exact rate transition inside a bracket is unavailable to the estimator. Startup bias and white noise contributed smaller errors to the original two-lane-change trajectory. The isolated sweep retained the 2 s stationary calibration and timestamp-aligned trapezoidal M2 configuration. Higher hypothetical gyro rates reduced phase-sensitive relative yaw peaks in the sweep. Physical rate, bandwidth, timestamp behavior and noise still require characterization. The original nominal failures remain open, and B4-R2 bias and fault robustness, B4-R3 history uncertainty and B3-R2 deskewing remain separate stages. [B4-R1 experiments and reproduction](../validation/b4_refinement/nominal_accuracy/README.md).

## B4-R2 refinement

Paired synthetic tests distinguish missing measurements, sensor-specific suspicious evidence and unresolved wheel/gyro disagreement. Offline rotational quality can be suspect while pose is continuous. Longitudinal common slip can corrupt distance with consistent rotation. A frozen-gyro fallback improved selected cases, while sustained gyro bias, slow external rotation and combined faults remained ambiguous or undetected. Retain M2 and review the diagnostic evidence before any transport change. The covariance audit found that rolling stationary updates change the bias mean without an explicit measurement covariance adjustment. Overlapping data prevent treating each rolling window as independent, and the tested variance addition did not restore coverage after bias steps. B4-R3 must address history reliability separately. [B4-R2 report and reproduction](../validation/b4_refinement/reliability/README.md).

## B4-R3 refinement

Exact-time queries and the existing SE(2) interval support passed mathematical checks, including rejection across the original 60 ms unsupported gap. The archived maximum near-100 ms yaw failure and a separate exact-duration figure-eight failure remain. Offline batched queries reduced computation in matched workloads, but actual publication timing limits causal scan coverage. No covariance candidate established operational relative uncertainty across abrupt turns, bias steps and common slip. A separately authorized synthetic investigation can use complete causal support and retain the uncertainty and reliability limitations. Gazebo and physical readiness remain blocked by verified sensor timing, integration and characterization. The existing M2 and development history transport remain in service without changes. [Validation and B3-R2 handover](../validation/b4_refinement/motion_history/README.md).

## B3-R2 consumer experiment

The offline deskew study uses existing M2 source stamps and alignment-release events through causal snapshots. Midpoint, source-first and end references were compared. Complete history and the experimental B4-R2 NOMINAL indication do not certify relative accuracy. The study made no estimator or history interface change. Any integrated consumer needs a reviewed epoch, availability and failure policy. [B3-R2 results](../validation/b3_refinement/deskew/README.md).
