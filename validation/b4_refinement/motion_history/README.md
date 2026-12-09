# B4-R3 exact-time motion history and deskew readiness

The existing M2 estimator, alignment, 2 s history, 40 ms interpolation gap, topics and TF conventions remain operationally unchanged. Three questions are distinct: whether source-time poses exist, whether those poses were available within a causal query budget, and whether the estimated motion is accurate enough. The published B4 acceptance failures remain open.

## Conventions and experiments

The starting commit is `fc5415b0da9abbd625a1388d3f47a83d2a444ae8`. Section 4 was accepted before implementation. The 118-test baseline and no-runtime-change check carry forward. The new code is an offline experiment and does not publish ROS diagnostics or correct a LiDAR scan.

`T(t)` maps the body at t into the odometry frame in metres and radians. `T(a)⁻¹T(b)` maps coordinates in body b into body a. To express a ray-time point in the selected reference body, use `T(ref)⁻¹T(ray)`. For a ray earlier than the reference, invert the forward `History.between(ray, ref)` result. The offline batch computes this direction directly and checks equivalence on supported intervals. Pose error is composed as `T_true⁻¹T_est`, with planar translation norm and wrapped yaw.

| Experiment | Method and evidence |
| --- | --- |
| R3-E01, history audit | Exact endpoints, out-of-range queries, duplicate and out-of-order timestamps, invalid entries, eviction, explicit reset, simulated clock-reset callbacks and encoder discontinuities. A 60 ms internal gap rejects an interval even when both stored endpoints individually exist. Tests also verify wraparound and relative transform composition. The unchanged B4 ROS clock test already exercised real callbacks in Jazzy. [Audit checks](results/continuity_checks.csv). |
| R3-E02, interpolation | Reviewed constant-twist `Ta Exp(f Log(Ta⁻¹Tb))` versus a line in global x/y with the same wrapped angle interpolation. Independent truth samples isolate interpolation error. Estimated M2 histories add accumulated estimator error. Those two RMSEs are not additive. Tested seven interior phases, endpoints and seeded phases. The 25/50/100 Hz reference grid varies interpolation spacing. A separate encoder-rate replay actually changes the input stream and includes 1 ms jitter. [Per-phase results](results/points.csv) · [Encoder-rate comparison](results/input_rates.csv). |
| R3-E03, exact relative motion | Compare 10/20/50/100/200 ms intervals at deterministic offset phases. Record requested, valid and invalid queries with median, P95, RMSE and max. Preserve the original nearest-epoch metric independently. [Exact relative metrics](results/relative.csv) · [Original metric reproduction](results/nearest_epoch_archive.csv). |
| R3-E04, synthetic ray times | 450 original-index rays over 50/80/100/120/150 ms, at scan-start, midpoint and end references. Use `time_increment=duration/449` under the first-to-last convention. The scan-start, midpoint and end summaries include partial rays but require complete support for acceptance. No surfaces are reconstructed. [Per-scan results](results/ray_queries.csv.gz). |
| R3-E05, faults and continuity | Short and long IMU gaps, isolated missing wheel message, prolonged wheel loss, replayed calibration, gyro fault, slip and delivery delay. Explicit reset and discontinuity cases use the original state machine. A fresh wheel interval cannot reconstruct lost displacement. [Interruption timelines](results/interruptions.csv). |
| R3-E06, relative covariance | Compare independent absolute endpoints, direct interval noise with independent increments, and a local model sharing wheel endpoints, bracketing gyro samples and one bias term. Thirty independent seeds per condition, one exact-duration relative trial per seed. [Per-seed covariance](results/covariance.csv). |
| R3-E07, suitability | Evaluate complete scan support, continuous valid state, valid fused state, and B4-R2 diagnostic qualification, plus 80 ms prehistory and retrospective comparisons. [Rule comparisons](results/suitability.csv). |
| R3-E08, acquisition timing | Independent truth only. Test ±1/2/5/10/20 ms shared offset, differential start, ray-time scale, midpoint affected by assumed scan duration and seeded jitter. [Timing sensitivity](results/timing_sensitivity.csv). |
| R3-E09, geometric displacement | Evaluate transformed synthetic points at 0.25–4 m including the 78.22 mm nominal horizontal LiDAR lever arm. Compare translation, directional component RMSE, maximum displacement and the geometric magnitude bound. [Estimated motion](results/point_displacement.csv) · [Timing-only motion](results/timing_points.csv). |

The split preserves the archived two-lane-change and figure-eight recordings. A bounded development replay uses the seed-4099 smooth single lane change. The other synthetic cases and separate Monte Carlo seeds vary shape, encoder phase, rate, initial heading, bias or disturbance. The alignment, interpolation and suitability parameters are fixed before their evaluation. No prior acceptance target is tuned. Synthetic smooth references reuse B4-R1’s independently integrated, convergence-tested 0.25 ms reference grid.

## Causal queries and suitability

A source timestamp marks the encoder interval end. Availability in replay is the actual event time at which the aligner releases the estimate, including a bounded wait for gyro support. Scan delivery is the final ray plus a synthetic 2 ms. The modeled consumer queries on delivery or waits at most 10/20/30/50 ms for the first usable end bracket. Wall-clock queueing, middleware transfer and downstream scheduling are outside this synthetic timing model. Retrospective scans use the first post-end state release and cannot be substituted into causal metrics. History eviction and loss of continuity apply at the modeled query time.

Rule A checks complete geometric support in the current history epoch. Rule B also checks continuous valid state. A and B agree here because invalid records are already excluded from an epoch. Rule C requires fused VALID states for every supporting bracket. Rule D additionally rejects B4-R2 SUSPECT, AMBIGUOUS or UNAVAILABLE rotation. The prehistory comparison adds 80 ms before scan start. The retrospective comparison uses the later available bracket rather than granting future information to causal rules. Rule E is **BLOCKED** because none of the experimental covariances is qualified across the evaluated operating conditions. A diagnostic NOMINAL status cannot establish accurate rotation. Accepted accuracy is assessed against 10 mm translation and 0.5° yaw maxima across the full ray schedule. Rejected or unsupported scans are reported separately from accurate estimates.

## Relative covariance

For `g(a,b)=(x,y,ψ)` in start-body coordinates and `c=cos(aψ), s=sin(aψ)`, the endpoint Jacobians are:

```text
Ja = [-c -s  y]    Jb = [ c  s  0]
     [ s -c -x]         [-s  c  0]
     [ 0  0 -1]         [ 0  0  1]
```

Finite differences verify both matrices. Applying them to the two independent endpoint blocks ignores `Ja Pab Jbᵀ + Jb Pabᵀ Jaᵀ`. The independent comparison is diagnostic only. Direct interval propagation linearizes each exact axle arc and transforms terminal covariance to base_link. Partial intervals scale the nominal noise sensitivities by the bracket fraction used. The local correlated approximation reuses opposite signed wheel quantization endpoint contributions and same-sign neighboring nominal trapezoid gyro endpoints. A common bias term persists throughout the scan. If two terms share a sample, their sensitivities are added before forming the covariance product. The model reconstructs local dependence under nominal sampling rather than retaining actual per-sample cross-state covariance. It approximates jittered gyro weights, cross-wheel geometry, unknown physical noise and non-white bias. No absolute covariance is claimed operationally.

Coverage uses the 2D χ² 95% ellipse for translation, ±1.96σ for yaw and three-dimensional NEES where the block is nonsingular. Every seed contributes one statistical trial per model. These statistics do not turn overlapping ray queries into independent samples. Reported maxima and P95s characterize this synthetic set only. They are not physical confidence bounds.

## Decisions D104–D111

| Decision | Disposition |
| --- | --- |
| D104 | Tested arbitrary exact times, endpoints and causal bracket availability. |
| D105 | Compared independent truth interpolation and estimated histories separately. |
| D106 | Compared five exact-duration SE(2) intervals with the unchanged nearest-epoch archive. |
| D107 | Compared endpoint, incremental and shared-noise covariance with explicit assumptions and finite-difference checks. |
| D108 | Scored complete support and suitability across all scanned ray indices. |
| D109 | Used reliability as supporting evidence, with separate missed-error and availability counts. |
| D110 | Evaluated scan latency, timing sensitivity and geometric displacement without reconstructing obstacle surfaces. |
| D111 | Retained operational M2 and deferred LiDAR correction. |

## Reproduction

Use the existing Python, NumPy and Matplotlib installations. Run from the repository root.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation:$PWD/validation/b4:$PWD/validation/b4_refinement/nominal_accuracy:$PWD/validation/b4_refinement/reliability"
export OPENBLAS_NUM_THREADS=1
python3 -B validation/b4_refinement/motion_history/run_study.py --out /tmp/mct443s-b4-r3
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/static/test_static.py \
  validation/b4_refinement/{nominal_accuracy/test_refinement,reliability/test_reliability,motion_history/test_history_study}.py
```

Read the two compressed per-scan tables with `gzip -dc` or any gzip-aware CSV reader. Every other table is plain CSV. The archived performance runs use monotonic wall time in the project WSL2 environment. There are no new ROS callback, DDS, Raspberry Pi or sensor acquisition latency claims.

## Numerical results and acceptance

| Requirement | Result |
| --- | --- |
| Mathematical history | **PASS.** Constant-twist interpolation matched independent straight, reverse, arc, repeated-rotation and near-zero-curvature reference cases within 10⁻¹¹ m/rad on supported intervals. Batch and scalar queries agree to numerical tolerance. All 18 continuity checks passed. |
| Archived pose targets | **FAIL, preserved.** Paired lane-change RMSE remains 60.13 mm and 1.101°. Endpoint error remains 140.20 mm. The straight 10 m endpoint and original velocity/response targets retain their prior passing status. |
| Archived near-100 ms motion | **FAIL, preserved.** Maximum yaw was 0.50139° on paired lane changes and 0.52747° on the figure-eight. All five archived nominal rows reproduced. |
| Supplementary exact 100 ms | **FAIL overall.** Archived paired lane-change maximum yaw was 0.4991°. Figure-eight was 0.5166° and the separate repeated-rotation case was 0.8851°. Across the four smooth cases, the worst max yaw was 0.0607° and max translation was 0.257 mm. These results leave the original nearest-epoch gate unchanged. |
| Faulted exact motion | **FAIL.** Gyro fault reached 2.202° max yaw. Differential and common slip reached 10.48 mm and 10.17 mm max translation, respectively. A prolonged wheel outage left 97/182 valid exact-100 ms queries. |
| Causal support | **Conditional synthetic result.** A 20 ms wait yielded complete support on 199/338 new nominal 100 ms scans. At 30 ms it yielded 328/338 and at 50 ms 338/338. A production deadline has not been approved. |
| Uncertainty qualification | **BLOCKED.** No candidate preserves informative coverage across nominal abrupt motion, systematic bias and slip. |
| Core processing and regressions | **PASS.** Worst replay core P95 0.446 ms, including offline reliability analysis. **130 offline tests passed** with all 118 existing tests preserved. Original B4 ROS latency, 50 Hz throughput and nominal ≥99% retention remain the applicable bench results. |
| Gazebo, physical, and deployment | **BLOCKED.** Driver timing, simulation bridge clock/acquisition semantics, full-system timing budget, physical uncertainty and target-computer cost are unverified. |

At 25 Hz with 1 ms acquisition jitter, 68/151 arbitrary-time queries were supported. The nominal 40 ms sample spacing leaves no margin for jitter against the current 40 ms bracket limit. At 50 and 100 Hz all 151 tested times were supported in the same curve experiment. The simulated rate sensitivity does not change input or history defaults.

### Complete 100 ms midpoint schedules

| Set | At delivery | 10 ms wait | 20 ms wait | 30 ms wait | 50 ms wait | Retrospective |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| New nominal | 1/338 | 41/338 | 199/338 | 328/338 | 338/338 | 338/338 |
| Archived nominal | 0/77 | 15/77 | 48/77 | 70/77 | 77/77 | 77/77 |
| Disturbed | 0/256 | 98/256 | 209/256 | 233/256 | 247/256 | 247/256 |

At 20 ms, geometric support admitted 209 disturbed scans including ten exceedances. Requiring fused history retained 147 including ten exceedances. Reliability-aware history retained 123 with no observed exceedances and rejected 76 supported scans that met the tolerance. The prehistory variant matched that result on this subset. A later, retrospective check differs from an operational decision. These few observed fault combinations do not qualify the rule. Archived R2 evidence showed severe errors can remain NOMINAL, and a common-slip case can exceed the exact translation target without a strong yaw discrepancy. Unsupported scans are excluded from error statistics and included in the availability denominator. [Causal schedule evidence](results/causal_scans.csv.gz).

The shared-noise covariance model covered **28/30** smooth yaw trials and **30/30** smooth translation trials, with mean NEES **2.69**. It covered **0/30** abrupt yaw trials and **0/30** bias-step yaw trials. Common-slip translation coverage was **0/30**. The independent endpoint model covered smooth yaw and translation **30/30** but produced mean NEES **0.020**, indicating excessive nominal width in this comparison. It still missed all common-slip translation trials. These contrasting outcomes motivate reporting empirical error by operating condition and leave rule E blocked.

A shared 10 ms clock offset canceled under constant body twist in the timing-only oracle. The same offset around the archived reversal produced **0.917°** max yaw error. A 10 ms differential shift at 0.65 m/s and 1 rad/s produced **6.50 mm** and **0.573°**. In the causal 20 ms, midpoint-referenced point experiment, observed maximum displacement at 4 m was **29.0 mm** for archived paired lane changes and **78.8 mm** for gyro fault. The B3 moving-scan study reported 116 mm surface displacement, 88 mm clearance error and three false CLEAR outcomes in 42 moving scans. Different measurements and conditions prevent treating the geometric comparison as classification performance. For lever-arm-inclusive radius r, the geometric bound is `translation_error + 2r sin(|yaw_error|/2)`. This is a deterministic relationship for specified errors. It is not a statistical or physical guarantee.

At 2 s and 101 entries, NumPy pose/twist/covariance payloads occupied about **19.4 kB**, excluding objects and indices. P95 was **0.068 ms** for one point query, **0.139 ms** for one relative query, **54.59 ms** for 450 individual relative queries, **0.246 ms** for a batched lookup with a prepared snapshot, and **0.551 ms** for one correlated covariance calculation. The batch figure excludes snapshot construction and the broader scan pipeline. The measured individual query path can consume a significant fraction of a 100 ms scan period. There is no approved full-scan deadline. [Performance by history duration](results/performance.csv) · [Interpolation and availability figures](results/interpolation_availability_and_covariance.png) · [Timing and displacement figures](results/timing_displacement_and_performance.png).

## Handover for a future, separately authorized B3-R2

- **Offline synthetic experiment:** Conditionally ready to compare motion-query strategies on declared schedules. Use a complete support check with a shared reference, then evaluate an experimental batched query on an immutable causal snapshot. Separate unsupported intervals, degraded estimates, warning-free estimates and accurate estimates.
- **Existing interface:** In-process `History.query(t)` returns a continuous local pose in a single epoch. `History.between(a,b)` for `a≤b` maps body b to body a. The opt-in development JSON interface exposes `start_s`, `end_s`, `valid` and `xy_yaw`. It exposes no relative covariance, no publication-availability history, and no scan permission signal. Epoch reset, missing continuity, the 2 s eviction window and 40 ms bracket cap apply.
- **Timing:** Provide original ray indices, source timestamps and increments in one clock. Capture pose-availability time independently from pose source time. Check the actual LD06 first/last-ray convention, ordering, increment and scan period, driver delivery latency, mount and clock offset. Use a bounded deadline agreed with integration owners.
- **Gazebo and physical bench:** Blocked by verified source/acquisition time conventions, unified clock, calibrated extrinsics and target measurement. **Operational deployment** additionally requires physical coverage, supported fault policy and acceptance limits. B4-R3 supplies no shared interface change and no authority to begin scan correction.
