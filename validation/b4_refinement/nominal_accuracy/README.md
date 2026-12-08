# B4-R1 gyroscope integration and nominal odometry accuracy

## Conclusion

The existing M2 timestamp-aligned trapezoidal integrator, 2 s stationary calibration, and 100 Hz nominal IMU assumption remain the provisional bench configuration. The archived failures are reproducible. They are dominated by velocity steps falling inside gyro sampling brackets. Accurate acquisition timestamps locate the measured rates in time, but the time of a sub-sample rate transition remains unobserved. No production code or ROS interface changes are included.

The reviewed B4 baseline was `a189ba3540c239f16ee4634c8ea05828c043b328`. All 103 original offline tests passed before changes. B4 archives remain available alongside the B4-R1 reproductions.

## Archived failure and causal analysis

All five original nominal cases reproduced their archived position, heading, endpoint and nearest-epoch maximum relative yaw metrics with absolute tolerance 10⁻¹⁰ for the test comparison. The two-lane-change trajectory still fails the 50 mm and 1° pose limits (60.128 mm and 1.10091°). Its endpoint error was 140.202 mm. The separate nominal straight result governs the 10 m endpoint criterion.

| Two-lane-change diagnostic | Position RMSE (mm) | Heading RMSE (°) | Max near-100 ms yaw error (°) |
| --- | ---: | ---: | ---: |
| Exact heading and bias oracle, continuous wheels | <0.000001 | <0.000001 | <0.000001 |
| Noiseless sampled rates, exact bias, 100 Hz | 0.805 | 0.1601 | 0.4584 |
| Add acquisition jitter to noiseless sampled case | 56.581 | 0.9806 | 0.4773 |
| Add only white gyro noise to sampled case | 3.274 | 0.2020 | 0.4847 |
| Estimate bias in the noisy, zero-jitter comparison | 4.538 | 0.2277 | 0.4856 |
| Original configuration with exact bias oracle | 59.024 | 1.0721 | 0.5008 |
| Original full recording and estimator | 60.128 | 1.1009 | 0.5014 |

The jitter comparison uses correct jittered timestamps on abrupt right-continuous rates. It changes which side of a transition the nearby sample sees. The effect is a sampling-phase interaction, with small interval errors stepping the heading baseline during subsequent travel. The largest absolute two-lane-change increment error was **+0.4327°** over source times 11.379915–11.399384 s. That encoder interval ended almost 0.62 ms before the rate changed at 11.4 s, while the linear gyro interpolant already blended in a post-transition sample. The alignment had received the bracket before its deadline. The exact heading oracle, applied through the same encoder-driven replay, removes the trajectory discrepancy. No quadrature implementation defect was identified.

With all other nominal effects present, exact bias correction reduced heading RMSE by 0.0288° and position RMSE by 1.10 mm. It reduced terminal heading error from 1.5854° to 1.5195°. Encoder quantization raised position RMSE by 0.014 mm in the cumulative comparison, and the archived delivery jitter did not change those pose metrics. These are paired differences conditional on the chosen inputs. Individual RMSE values cannot be added. Initialization is included throughout. Truth oracles exist only in the validation runner.

The archived metric pairs encoder epochs closest to 100 ms with the original tolerance and continuity checks. Five intervals exceeded 0.5°. The two-lane-change worst pair was **99.478 ms**, with **+0.50139°** total error, **+0.00058°** bias contribution and **+0.50081°** from sampled rates and white noise. The figure-eight worst pair was **100.999 ms**, with **−0.52747°** total, **+0.00372°** bias and **−0.53119°** from sampled rates and noise. The transition occurred about 10.44 ms and 9.66 ms after the preceding gyro sample, respectively. Exact-duration supplementary history maxima were **0.50119°** and **0.52746°**. Interpolating independently sampled truth through the history class gave maximum yaw interpolation errors of **0.0540°** and **0.0409°**; the corresponding RMS errors were 0.00268° and 0.00165°. The exact-duration check does not replace the archived gate.

[Original reproduction](results/baseline.csv) · [Decomposition](results/decomposition.csv) · [Interval traces](results/intervals.csv) · [Relative failure details](results/relative_failures.csv) · [Exact-duration check](results/exact_history.csv) · [Motion and rate-transition figure](results/motion_and_error_sources.png)

## Calibration duration

Thirty independent seeds were replayed at each of 1/2/3/5 s in each startup group. The long-preamble group replays exactly the same post-startup samples for every window. The original group preserves the original 2.4 s stationary preamble and source jitter. Both groups retain the stationary bias policy, the same qualification gates and initialization intervals. Sample-mean bias variance below uses the first accepted bias across seeds.

| Window | Original accepted | Long preamble accepted | Long-preamble empirical bias variance (rad/s)² | White-noise σ²/N approximation | Long-preamble mean position RMSE (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 s | 30/30 | 30/30 | 1.15 × 10⁻⁶ | 1.0 × 10⁻⁶ | 10.05 |
| 2 s | 30/30 | 30/30 | 4.74 × 10⁻⁷ | 5.0 × 10⁻⁷ | 9.21 |
| 3 s | 0/30 | 30/30 | 3.23 × 10⁻⁷ | 3.3 × 10⁻⁷ | 8.79 |
| 5 s | 0/30 | 30/30 | 1.59 × 10⁻⁷ | 2.0 × 10⁻⁷ | 7.48 |

The longer window reduced constant-bias variance for white noise when a sufficient stationary window existed. With archived timing, 3 s and 5 s stayed in wheel fallback for all 820 intervals. Their small nominal pose errors reflect matched wheel geometry during fallback and provide no calibrated M2 result. The 1 s and 2 s original-timing means were 37.54 and 38.60 mm, respectively, over the full trajectory. The synthetic drift, vibration and insufficient-window checks are listed separately. In the 2 s stress replay, bias RMSE was 0.00950 rad/s with a 0.001 rad/s per second drift. The vibration-contaminated and 0.5 s stationary starts never qualified. Real temporal correlation, vibration and temperature can break the independent-noise relationship.

[Per-seed calibration results](results/calibration.csv)

## Numerical integration, smooth motion and sampling

Left and right rules hold the respective IMU sample over each clipped subsegment. All methods require the same right bracket and use the existing 20 ms bounded wait with a 25 ms IMU bracket-gap limit. This deliberately controls support and availability. A last-sample extrapolating implementation would require a separate comparison. Weight-squared sample variance is propagated within each interval. Overlapping brackets can correlate adjacent interval errors. the replay does not treat those intervals as independent for statistical inference.

Trapezoidal integration was exact to floating-point precision for linear yaw rate on nonuniform sample times. Smooth-sine error fell from **0.000036°** per interval at 100 Hz to **0.0000022°** at 400 Hz, versus about **0.0060°** and **0.00149°** with endpoint holds. Step results depend on phase. In one analytic phase case at 400 Hz the right hold beat trapezoidal integration (0.00303° vs 0.00432° interval RMSE); at 100 Hz it was worse (0.03547° vs 0.01144°). No higher-order rule was tested. It would require assumptions about unobserved rate changes and may need wider support and longer waits.

B4-R1 adds six smooth synthetic trajectories with continuous cosine speed ramps and sine-squared yaw-rate pulses. The nominal lane maneuvers use 0.50 m/s, four-second reversal pairs and approximately the same lateral displacement as the abrupt case. Yaw and translation references are independently integrated on a 0.25 ms grid, finer than the gyro and wheel sampling grids. The numerical convergence test checks 1 ms against 0.25 ms. These are provisional finite-acceleration profiles. The original abrupt fixtures retain their acceptance outcomes.

[Analytic quadrature comparisons](results/numerical.csv) · [Smooth trajectory results](results/smooth.csv) · [Phased acquisition results](results/sampling.csv) · [Comparison figure](results/calibration_sampling_and_integration.png)

The primary frequency sweep holds the encoder at 50 Hz and varies the acquisition phase over 0.08, 0.33, 0.63 and 0.88 of each IMU period with source-accurate timestamps. Each rate uses three assumptions: no noise with diagnostic exact bias, independent 0.01 rad/s per sample, and independent samples with σ = 0.01√(rate/100 Hz) rad/s to hold approximate continuous-time noise intensity. Independent noise draws are seeded and paired within each recording. The sweep is a small comparison at each rate and is not an estimate of the physical BMI160 bandwidth or best operating rate.

| Gyro Hz | Worst relative yaw, noiseless oracle (°) | Worst relative yaw, fixed per-sample noise (°) | Worst relative yaw, constant intensity (°) | Minimum aligned intervals / 820 |
| ---: | ---: | ---: | ---: | ---: |
| 50 | 0.776 | 0.789 | 0.783 | 703 |
| 100 | 0.388 | 0.426 | 0.426 | 820 |
| 200 | 0.194 | 0.211 | 0.219 | 819 |
| 400 | 0.203 | 0.206 | 0.210 | 820 |

The 50 Hz fixtures have less bracketing margin. At the slowest phase some intervals reach the 20 ms wait limit; available wheel-only fallbacks can dominate nominal error summaries. Higher rates reduced relative yaw peaks and wait in the evaluated phases. Mean position RMSE with constant intensity was 10.33 mm at 100 Hz, 15.99 mm at 200 Hz and 24.69 mm at 400 Hz. With fixed per-sample noise the corresponding values were 10.33, 11.46 and 11.56 mm. This finite sweep includes different noise draws and different calibration sample counts at each rate. It does not demonstrate an improvement in absolute drift from changing sample rate alone.

## Selection protocol and operational boundaries

The development subset uses seeds 2150–2153 with varied phase, startup, initial heading, bias and curve shape. The score combines position RMSE normalized by 50 mm, heading RMSE in degrees, relative yaw maximum normalized by 0.5°, rate RMSE normalized by 0.05 rad/s, synchronization P95 normalized by 20 ms and the fraction of intervals outside fully fused operation. Selection uses development data only. The frozen holdout uses seeds 2200–2204 and separate fixtures. The archive is a regression set. The disturbance comparison includes differential radius mismatch, one-wheel slip and drift, common slip, gyro fault, IMU interruption and wheel interruption. These cases preserve the prior validity behavior and do not add fault handling.

At 100 Hz, neither endpoint rule improved the archived worst relative yaw. In the two-lane-change regression, the left and right holds reached 0.964° and 0.980° against 0.501° with trapezoidal integration. The relative improvements seen at some synthetic phases do not justify changing the integrator. The 1 s trapezoidal candidate reduced position RMSE to 53.64 mm and yaw RMSE to 0.957° on the archived two-lane-change case, but the position criterion and figure-eight relative yaw still failed. The 3 s case ran on wheel fallback throughout the original startup recordings.

On the new held-out set, the 1 s trapezoidal alternative reached a worst 33.61 mm position RMSE and 0.3692° relative yaw. The 2 s left hold reached 28.50 mm and 0.8227°, failing the relative yaw limit. M2 with the retained configuration reached 28.53 mm and 0.3665°. All three maintained 100% post-calibration valid retention on these five recordings. In the disturbance regression the shorter window raised radius-mismatch position RMSE from 10.37 to 17.61 mm, while reducing differential-slip heading RMSE from 1.65° to 1.43°. The shared gyro-fault case still reached roughly 28.4° RMSE for all three methods. The wheel-interruption case retained 199 continuous poses for every compared configuration.

On the warmed 100 Hz workload, 1642 IMU samples were delivered per run. Processing P95 values were 0.448 ms for trapezoidal, 0.302 ms for left hold and 0.297 ms for right hold, with the same 6.73 ms synchronization P95 and no extra brackets. These are isolated processing observations. Single-run differences include host scheduling effects. In the matched-phase trapezoidal comparison, synchronization P95 fell from 10.03 ms at 50 Hz to 4.16 ms at 400 Hz. [Original and smooth trajectory comparisons](results/trajectory_comparisons.png).

[Configuration and scores](results/selection.json) · [Development and held-out cases](results/selection.csv) · [Disturbance and archive replays](results/disturbances.csv) · [Processing timings](results/timings.csv)

## Acceptance summary

| Check | Result |
| --- | --- |
| Original pose RMSE gates | **FAIL.** 60.13 mm and 1.101° on the paired lane change. |
| Original 10 m endpoint, velocity and response | **PASS.** Straight endpoint 12.88 mm. Worst speed and yaw-rate RMSE 0.00683 m/s and 0.02889 rad/s. Worst step response 21.24 ms. |
| Original near-100 ms relative translation | **PASS.** Worst trial RMSE 0.1642 mm and max 0.9131 mm. |
| Original near-100 ms relative yaw | RMSE **PASS**, worst trial 0.0783°. Maximum **FAIL**, 0.5275°. |
| Independent development and holdout | Selected 2 s trapezoidal M2 on development score 1.573. The held-out M2 maximums were 28.53 mm position RMSE, 0.401° heading RMSE and 0.3665° relative yaw. This set does not replace the archived failures. |
| Smooth synthetic subset | **PASS** for position and heading RMSE and relative error. Worst M2 position and heading RMSE were 9.99 mm and 0.229°. Worst relative yaw was 0.0645°. Smooth cases lack the discrete step events used for the original response metric. |
| Core processing | **PASS** on warmed ordered replay. Each matched rule at all four rates remained below the 2 ms P95 limit. Timing measures the same drain operation including trace capture. |
| ROS performance | Reviewed B4 bench **PASS** in the same runtime M2 implementation. Experimental paths remained offline; no new DDS latency or throughput claim. |
| Regressions | **PASS.** 109 offline tests, including all 103 existing tests and six B4-R1 cases. |
| Physical acceptance and B3-R2 readiness | **OPEN.** The original yaw gate remains failed, and camera/scan/IMU integration and physical sample timing require separate validation. |

## Decisions and pending work

| Decision | Disposition |
| --- | --- |
| D92 | Isolated sampled-rate phase, noise, estimated bias, wheel quantization and causal delivery. Recorded full encoder interval and gyro bracket traces for the two original failures. |
| D93 | Preserved the abrupt archived cases and compared six finite-acceleration reference motions separately. |
| D94 | Compared 1/2/3/5 s calibration, 30 seeds per startup condition and four hypothetical IMU rates. |
| D95 | Compared the supported left hold, right hold and trapezoidal integration. Retained trapezoidal integration. |
| D96 | All runtime M2 configuration and integration defaults remain at the reviewed B4 settings. |

Unverified items include the physical IMU noise spectrum, correlation and temperature drift, effective sample bandwidth, timestamp accuracy, actual wheel geometry and target-computer performance. Broader bias/fault adaptation is B4-R2 work. Comprehensive exact ray-time history validation and covariance are B4-R3 work. The archived relative-yaw gate still fails, so B3-R2 readiness remains open.

## Reproduction

Run from the repository root. Matplotlib is used only to render plots. Existing dependency installations are sufficient.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation"
export OPENBLAS_NUM_THREADS=1
python3 -B validation/b4_refinement/nominal_accuracy/investigate.py \
  --out /tmp/mct443s-b4-r1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/static/test_static.py \
  validation/b4_refinement/nominal_accuracy/test_refinement.py
```

The recorded environment is Ubuntu 24.04 WSL2, Python 3.12.3 and NumPy 1.26.4. Host-dependent processing timings are stored separately from deterministic comparison metrics. Only the original B4 ROS timing evidence applies here. No runtime alternative was installed, so B4-R1 did not repeat the DDS benchmark.
