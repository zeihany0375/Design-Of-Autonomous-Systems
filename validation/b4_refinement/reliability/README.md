# B4-R2 sensor reliability, bias robustness and covariance consistency

Retain M2 with the reviewed 2 s startup calibration, stationary bias policy and timestamp-aligned trapezoidal integration. The best use of the experimental indicators is diagnostic-only review. An indicator can report suspect rotation or unresolved disagreement while M2 still provides continuous odometry. No candidate establishes sufficiently reliable rotation for scan deskewing, and none is enabled in the ROS node.

The starting branch tip was `e02ee59b76a911a4a231d83d52dc2c9d2fe67f24`. Comparing it with `a189ba3540c239f16ee4634c8ea05828c043b328` showed no B4-R1 changes under `src`. All 109 baseline offline tests passed before the investigation. The prior archives are preserved.

## Baseline and held-out measurements

The unchanged B4 runner reproduced **28.387°** trajectory yaw RMSE, **0.979°** near-100 ms yaw RMSE and **2.189°** maximum near-100 ms yaw error for the archived gyro fault. In the archived 30% one-wheel slip case, yaw RMSE was **84.396°** with M1 and **0.194°** with M2. Both had **0.07317 m/s** forward velocity RMSE. Archived nominal paired lane changes and figure-eight still fail their respective pose and maximum relative-yaw gates. [Archive reproduction](results/archived.csv).

The development set uses five cases at seeds 3001–3005. The holdout uses 25 cases at seeds 3100–3124. It varies shape, speed, yaw rate, acquisition phase, bias sign, fault timing and fault combination. Original archives were used independently for diagnosis and regression. Each candidate receives identical timestamped sensor records. Synthetic labels enter scoring after replay. The trace records wheel interval loss and degraded states separately from error metrics on valid poses.

| Candidate | Experimental change |
| --- | --- |
| A · M2 | Reviewed encoder distance and calibrated gyroscope heading, with reviewed wheel fallback and continuity semantics. |
| B · Diagnostic | Exact A estimates with separately emitted offline metadata. |
| C · M4 | Reviewed relative-precision blend. Gyro weight is the average of the configured preference and wheel-yaw variance divided by total yaw variance, clipped by the original adaptive limit. |
| D · Weighted | Leave M2 at weight 1 during ambiguous residuals. An independently suspicious gyro signal can lower weight toward 0.15 at 4 s⁻¹. Recovery uses the same slew and requires the temporal gate to clear. |
| E · Fallback | Use wheel yaw when gyro temporal evidence is active. When a bracket is missing, use the reviewed B4 fallback. Encoder discontinuity still latches loss of continuous pose. |
| F · Guarded M5 | While disagreement persists, inflate both yaw measurement variances by four. For gyro-specific evidence apply an additional factor of twenty to gyro variance. Hold the bias gain row at zero outside a qualifying, nominal stationary window and apply Joseph covariance with the actual gain. M5 and M6 remain archived comparators. |

The weighted and immediate-fallback covariance uses `diag(1,1−α) U diag(1,1−α)` for wheel displacement and yaw, plus `α² Vgyro` and a fallback noise floor scaled by `(1−α)²`. This keeps wheel distance/yaw and pose/bias coupling. It is a conditional plug-in approximation for weights derived from noisy samples. It cannot capture all switching-induced uncertainty.

| Held-out case | M2 yaw RMSE | Weighted | Fallback | Guarded M5 |
| --- | ---: | ---: | ---: | ---: |
| Frozen gyro through reversal | 73.36° | 27.08° | 2.52° | 87.98° |
| Repeated gyro spikes | 5.51° | 5.04° | 4.11° | 5.34° |
| Right-wheel slip | 0.183° | 0.183° | 0.183° | 3.109° |
| Smooth 0.20 rad/s gyro step | 44.40° | 44.40° | 44.40° | 42.46° |
| Combined wheel and gyro fault | 50.41° | 50.41° | 50.41° | 51.29° |

Frozen gyro fallback leaves **7.036°** maximum near-100 ms yaw error, primarily at the onset and recovery boundaries. Spike fallback leaves **5.091°**. More aggressive switching would need independent source evidence. The smooth step and combined fault still produce large errors in D and E because disagreement is unattributed. Equal slip produced **153.29 mm** position RMSE with only **0.092°** yaw RMSE in the held-out curve. Gyro and wheel yaw agreement cannot qualify longitudinal motion. For invalid gyro 720/720 continuous poses remained available through wheel fallback. For encoder interruption only 200/370 continuous poses remained, and subsequent estimates could not restore the lost displacement. [Per-case results](results/held_out.csv) · [Fault and fusion plots](results/faults_and_fusion.png) · [Trajectory comparisons](results/trajectory_failures.png).

## Evidence and rotational status

Measurement validity and freshness retain the existing finite, dimension, physical range and timestamp checks. The replay uses identity IMU rotation and the B4 IMU validator. Required TF and covariance availability remain checked by the unchanged ROS adapter. A missing IMU bracket and an invalid IMU sample can both yield an unavailable gyro observation, and the replay also records validation rejection counts.

The rate residual is `ωw−ωg`. Its squared normalized score uses the wheel and integrated gyro variances divided by the square of the encoder interval, calibration bias variance, and an approximate timing floor of `(min(|dωg/dt|,35 rad/s²) × 3 ms)²`. The model assumes no known wheel–gyro white-noise correlation and does not model geometry bias, overlapping-bin dependence or arbitrary latency. The development score is false alarm fraction plus 0.35 times missed fault fraction averaged across cases. It selected threshold 6, 80 ms persistence and 160 ms recovery for the offline diagnostic. These are synthetic parameters.

Gyro temporal evidence is an adjacent raw-rate jump above 2.5 rad/s or repeated identical samples for more than 70 ms with a wheel/gyro rate discrepancy above 0.12 rad/s. Repetition during matching steady motion gives no freeze indication. Wheel-freeze evidence requires an exactly zero increment with gyro rotation above 0.14 rad/s. This remains ambiguous because external rotation can produce the same measurements. Specific-force vibration is sample spread above 0.18 m/s² within a bracket. It is supplemental evidence and does not identify a faulty rotation sensor. Stationary consistency is analyzed separately.

Per-interval output records rotation source, validity and time, yaw covariance, bias status, gyro and encoder indications, temporal flags, residual and weight. `SUSPECT` means a specific signal deserves caution or the estimate uses fallback. `AMBIGUOUS` means disagreement persists with no supported attribution. `UNAVAILABLE` means an interval result is absent or continuity was lost. `NOMINAL` means the measured checks did not raise a flag. It gives no statistical guarantee of accuracy. Confirmed invalid measurement handling comes from the input validator and continuity checks.

Confusion metrics use scheduled injection windows after 2.45 s. A mild fault can be labeled even when it creates negligible trajectory error. Severe rotational error is separately evaluated at an absolute interval-average yaw-rate error above 0.10 rad/s. Delay is measured from onset to the first flag inside the window and from fault end to the first clear epoch. A downstream missing-pose interval after wheel loss counts as an availability flag outside the injected fault window, as intended by the denominator. It is not a spurious claim of a particular failed sensor. [Confusion counts](results/indicators.csv) · [Delay observations](results/delays.csv) · [Fault definitions](results/faults.csv).

## Bias policy and covariance audit

The B4 stationary gate uses per-wheel speed, gyro residual relative to current bias, specific-force magnitude, a two-second window, gyro spread and acceleration spread. It initializes bias from the first qualifying mean and stores an uncertainty floor. In M2 the first fused interval copies this variance into the augmented covariance. The default stationary update moves the mean by at most **0.002 rad/s per second**, using the rolling accepted measurements. The associated bias covariance and pose–bias cross-terms are propagated by the motion Jacobian and bias random walk. They receive no measurement update when this rolling mean changes. Offline traces log the direct estimator’s evolving bias variance. The ROS direct-path diagnostic reports the calibration variance, which is the stored startup quantity, while odometry propagation uses the evolving augmented matrix.

Rolling recalibration overlaps previously integrated gyro measurements. Treating each mean as a new independent observation would double-count evidence. The experimental covariance candidate adds the applied bias correction squared to the bias process variance with no covariance contraction. This retains the current pose and cross-covariance, maintains positive semidefiniteness and does not treat the same measurements as independent. This is a sensitivity check, not a derived statistical bound. In the direct path, wheel fallback preserves augmented covariance and propagates wheel uncertainty without a current bias sensitivity. M5/M6 discard their filter instance during wheel fallback and reconstruct rate and bias uncertainty on recovery from the calibration prior and retained pose block. Their former pose–bias coupling is discarded. [Bias and covariance traces](results/bias_trace.csv).

| Stationary case | Reviewed policy | Qualified or gradual policy |
| --- | --- | --- |
| 0.025 rad/s external rotation with stationary encoders | 2.60 s false stationary, bias RMSE 0.00409 rad/s | Gradual rule retained 0.32 s false stationary and bias RMSE 0.00068 rad/s. The condition remains partly unobservable. |
| 0.060 rad/s external rotation | 2.60 s false stationary | Strict qualification rejected the false window. |
| 0.120 rad/s external rotation | Rejected | Rejected. |
| 0.025 rad/s gyro bias step during true rest | Bias RMSE 0.01944 rad/s and yaw RMSE 1.862° | Gradual bias RMSE 0.02246 rad/s and yaw RMSE 2.081°. |
| Medium vibration | True stationary recall 33.3% | Gradual recall 10.0%. |

Qualified and gradual variants tighten wheel speed to 0.012 m/s, gyro residual to 0.045 rad/s, acceleration magnitude residual to 0.20 m/s², horizontal force to 0.22 m/s², gyro spread to 0.022 rad/s and acceleration spread to 0.075 m/s². The window remains two seconds. Update fractions use `1−exp(−k Δt)` for k = 1, 4 or 20 s⁻¹, with the original rate cap. Tighter qualification improves some false-positive cases and rejects some useful true stops. Fixed bias avoids subsequent corruption from external rotation, yet it cannot track drift. Slow stationary-wheel rotation, genuine bias changes, tilt, intermittent motion and low-speed motion still require physical qualification. [Bias policy and stationary cases](results/bias.csv).

## Verification and reproduction

Run from the repository root with the existing NumPy and Matplotlib installations.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation:$PWD/validation/b4_refinement/nominal_accuracy"
export OPENBLAS_NUM_THREADS=1
python3 -B validation/b4_refinement/reliability/run_reliability.py --out /tmp/mct443s-b4-r2
python3 -B validation/b4_refinement/reliability/supplement.py /tmp/mct443s-b4-r2
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/static/test_static.py \
  validation/b4_refinement/nominal_accuracy/test_refinement.py \
  validation/b4_refinement/reliability/test_reliability.py
```

The offline replay includes the original 20 ms alignment wait, 50 ms IMU freshness and 100 ms wheel freshness. Performance timings use warmed identical workloads and a monotonic timer around alignment and core processing. Bench ROS latency, throughput and TF remain from the reviewed B4 results. B4-R2 changes no runtime code, DDS settings, message transport, or topic contract and adds no Raspberry Pi claim.

## Consistency and acceptance

Thirty independent seeds per condition were used for terminal pose NEES and bias and heading coverage. Terminal pose NEES uses three state dimensions. The two-sided 95% marginal interval is approximately [0.216, 9.348]. Coverage thresholds use ±1.96 marginal standard deviations. Kalman NIS is two-dimensional with an upper 95% threshold of 5.991. Time samples used to describe NIS are correlated and are not counted as independent trials.

| Terminal condition | Policy | Mean pose NEES | Bias coverage | Heading coverage |
| --- | --- | ---: | ---: | ---: |
| Nominal | M2 with diagnostics | 1.68 | 30/30 | 30/30 |
| Nominal | Gradual with covariance addition | 1.69 | 30/30 | 30/30 |
| Nominal | M5 | 1.62 | 30/30 | 30/30 |
| Nominal | Guarded M5 | 1.57 | 30/30 | 30/30 |
| Bias step | M2 with diagnostics | 18.52 | 0/30 | 0/30 |
| Bias step | Gradual with covariance addition | 23.82 | 0/30 | 0/30 |
| Bias step | M5 | 21.44 | 0/30 | 0/30 |
| Bias step | Guarded M5 | 21.42 | 0/30 | 0/30 |

Nominal M5 and guarded M5 each exceeded the pre-adjustment and accepted NIS threshold on 32 of 8124 intervals. In the bias-step study both had no threshold exceedances despite poor terminal coverage. A residual on a short interval can stay small as systematic heading error accumulates. The selected covariance addition changed mean step NEES from 23.84 to 23.82 for the same gradual bias trajectory. The comparison identifies overconfidence under systematic bias and a limitation of the direct-path uncertainty model. It does not validate a production covariance repair. All observed pose covariances in the replay and focused tests stayed finite and positive semidefinite. [Independent seed results](results/consistency.csv).

| Post-startup indicator | TP | FP | TN | FN |
| --- | ---: | ---: | ---: | ---: |
| Availability | 197 | 1003 | 8679 | 2491 |
| Persistent disagreement | 1379 | 60 | 9622 | 1309 |
| Gyro temporal evidence | 210 | 4 | 9678 | 2478 |
| Wheel temporal evidence | 24 | 0 | 9682 | 2664 |
| Force variation | 178 | 32 | 9650 | 2510 |
| Combined rotation status | 1579 | 1066 | 8616 | 1109 |

Combined recall was **58.7%**, with **59.7%** precision and **11.0%** false-alarm fraction against injected windows. Persistent disagreement recalled **51.3%** with **0.62%** false-alarm fraction, and does not attribute cause. The gyro-specific suspect indication overlapped a gyro fault for 196 sample intervals and appeared in 19 intervals outside gyro-fault windows, including recovery. There were 20 detected events with median delay **80 ms** and 16 observed recoveries with median delay **150 ms**. Missing recoveries include persistent loss of wheel continuity. The diagnostic marked 10,271 of 15,420 held-out intervals NOMINAL, including 131 intervals with severe yaw-rate error. These findings rule out using the flag as a deskew permission signal. [Indicator and covariance figure](results/detection_and_bias_covariance.png).

| Acceptance item | Status |
| --- | --- |
| Reproduce original numerical and disturbance cases | **PASS.** Original M1/M2 disturbance checkpoints and B4-R1 relative-yaw values reproduced. |
| Correct validity and mathematical regression | **PASS.** 118 offline tests, including the original 109 and nine B4-R2 cases. |
| Original nominal pose and maximum relative yaw | **FAIL.** The paired lane-change pose and archived near-100 ms maximum yaw limits remain exceeded. |
| Refined fault detection and fallback | **MIXED.** Specific dropout, freeze and spike evidence helped. Unattributed yaw steps, simultaneous errors and common slip remain unresolved. |
| Statistical coverage | **PASS for the synthetic nominal coverage comparison. FAIL after the injected bias step.** Coverage observations apply only to these models and trials. |
| Core cost | **PASS** for the matched warmed CPU replay. All measured P95 values below 2 ms. Reported timings cover alignment and estimator processing, including experimental indications. CSV trace assembly is outside that timer. |
| ROS 2 gates | Previous B4 results apply to the unchanged operational estimator. No B4-R2 ROS timing, TF or diagnostic transport changes. |
| Physical qualification and deskew readiness | **OPEN.** Requires physical sensor characterization and separate B4-R3 history evaluation. |

On the short repeated covariance-cost benchmark, median per-run P95 was 0.393 ms for unchanged M2, 0.489 ms with diagnostics, 0.544 ms with gradual bias and 0.550 ms with the covariance addition. The observed deltas were approximately 0.096 ms for diagnostics and 0.006 ms for the covariance addition relative to its matching gradual rule. These small timing differences do not isolate host scheduling effects. In a repeated-stop replay with a long 0.025 rad/s step the default and gradual variants still accumulated 35.08° and 47.23° yaw RMSE, respectively. [Covariance timing](results/covariance_timing.csv) · [Multiple recalibrations](results/repeated_recalibration.csv).

## Engineering decisions and follow-up

| Decision | Disposition |
| --- | --- |
| D97 | Compare availability, normalized disagreement, temporal evidence, specific force and stationary consistency. |
| D98 | Keep persistent disagreement unattributed. Common slip and same-direction sensor errors can escape it. |
| D99 | Compare paired weighting and fallback with both unchanged and diagnostic-only M2. Retain diagnostic-only for review. |
| D100 | Evaluate fixed, reviewed stationary, qualified, bounded gradual and reduced-state online bias. Keep reviewed operational policy. |
| D101 | Characterize bias, pose cross-covariance, filter reset and overlapping recalibration evidence. Keep the process variance alternative experimental. |
| D102 | Archive experimental rotation status and source/weight/variance/timestamp with separate continuity. Shared semantics and history gating await B4-R3. |
| D103 | Keep operational M2, trapezoidal integration, startup, aligner and interfaces unchanged. |

Physical qualification requires measured wheel geometry/slip, IMU axis and mount, acquisition jitter and scale, noise spectrum versus rates and temperature, mounting vibration and qualified rest windows. B4-R3 may evaluate interval reliability and correlation across history. It still needs independently measured motion and scan timing before B3-R2 can start. A fresh and continuous pose can remain unsuitable for motion compensation.
