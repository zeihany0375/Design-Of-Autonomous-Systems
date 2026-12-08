# B3-R2 offline synthetic LiDAR deskewing

**Keep the operational single-pose B3 path.** In matched synthetic scans, causal M2 correction reduced measured surface error and recovered the three archived motion-induced false CLEAR cases. Sampling misses, faulted motion, and timing uncertainty still prevent a general classification guarantee. Midpoint-referenced batch correction with a 30 ms modeled wait was the most useful comparison in this offline set. It is an experimental configuration for review.

Starting tip `26fb77c7a693ca8a2e522da09a62dba48eb6134f` on `feature/perception-estimation`. The review checked B3 extraction and confirmation, B4 M2 alignment and history, B4-R3 query support and B4-R2 reliability. The URDF LiDAR mount is (0.07822, 0, 0.1003) m with zero roll, pitch and yaw. All 130 baseline tests passed. Operational M2 and the prior archives are preserved. The only shared-source change extracts prepared-ray processing from B3's existing `inspect` routine. The existing ROS adapter invokes the same single-pose path with the same defaults.

## Checkpoints and experiment map

| Checkpoint | Measured result | Evidence |
| --- | --- | --- |
| B3-R2-A · R2-E01 | Mathematical checks passed for stationary, straight, turning and constant arcs across three references. Independent world intersections agree with oracle correction to 10⁻¹² m in focused tests. | [Tests](test_deskew.py) · [Ray geometry](results/moving_ray_origins.png) |
| B3-R2-B · detector integration | All 216 stationary comparisons were equivalent. Corrected geometry reaches the original B3 evidence and confirmation logic. | [Equivalence table](results/stationary.csv) · [Grouping diagnostic](results/grouping.csv) |
| B3-R2-C · R2-E02–E09 | Archived reproduction, motion and geometry sweep, temporal confirmation, causal wait and fallback, disturbances and timing/extrinsic sensitivity complete. The zero-false-CLEAR criterion failed. | [Archived cases](results/archived.csv) · [Classifications](results/classification.csv.gz) · [Confusion](results/confusion.csv) |
| B3-R2-D · performance and handover | Jazzy package build and existing B3/B3-R1 Cyclone DDS communication smoke tests passed. Complete offline corrected pipeline P95 was 1.55 ms for the warmed workload. | [Component timings](results/performance.csv) |

## Geometry, sampling and coverage

Use body x forward, y left, z up. Let `T_WB(t)` map body t to odometry/world and `T_BL` map LiDAR coordinates to the body. For original ray index i, acquisition time is `t₀ + i × time_increment`. The nominal synthetic scans use 450 rays, 0.8° original spacing and a 100 ms first-to-last interval, with duration sweeps of 50, 80, 100, 120 and 150 ms. The archived B3 schedule instead uses 100 ms divided by 450 per ray and is reproduced verbatim. `scan_time` does not establish per-ray time. Reversed acquisition timestamps are rejected. Negative angle increments can be valid with increasing acquisition timestamps.

Correction applies `T_WB(ref)⁻¹ T_WB(tᵢ) T_BL` to the original sensor origin and direction. Translation applies to the origin. Rotation applies to both. The measured endpoint at original range r remains `originᵢ + r directionᵢ`. Range bounds, invalid samples, angle increment and original acquisition indices are preserved. No synthetic points are added, and corrected geometry stays Cartesian. A `LaserScan` with one origin cannot represent these rays.

The shared detector entry point retains the footprint [−0.12, 0.15] m in x and ±0.115 m in y, two 0.04 m corridor margins, 4 m forward horizon, original range-dependent cluster gaps and strong/weak support. It compares corrected spatial gaps between adjacent original indices using the original measured ranges and angle spacing for gap thresholds. The before-correction comparison changes only the input point coordinates for the grouping decision. The downstream footprint, clearance and coverage still use corrected geometry. Seam and repeated-endpoint support counting is inherited. Invalid ranges interrupt adjacency.

For free-space evidence, the slab intersection computes each corrected ray's original-range entry and exit in each B3 corridor band, using that ray's own origin and direction. A hit grants free space only up to the original endpoint excluded with `nextafter`. Near-range blind entry, out-of-range, missing or unknown no-return rays do not grant coverage. Footprint overlap uses measured returns, as in B3. Per-band observed fractions and contiguous unknown gaps retain the original index resolution and thresholds. Partial-scan padding is conservative on the nominal reference-angle grid and gives the unacquired sectors no free evidence. The moving-origin comparison is a discrete extension of the original band rule. Its gaps are indexed by acquisition angle, so it does not certify equivalent continuous coverage between rays with different origins. [Origin and direction figure](results/moving_ray_origins.png).

The archive and primary synthetic ray caster explicitly define positive infinity as a known no-hit to max range. The study therefore includes a labeled `inf` fixture run to compare false CLEAR and CLEAR availability. The identical main scans also run with the **operational default `unknown`**. In that mode, the held-out midpoint runs have zero CLEAR releases for all methods in this set. S1 outputs 117 correct BLOCKED, four false BLOCKED and 59 UNKNOWN. S2/S3/S4 output 123 correct BLOCKED, zero false BLOCKED and 57 UNKNOWN. The physical driver's no-return convention remains blocked.

## Methods, truth and matched results

S1 uses B3 single-pose geometry. The original archive uses first-ray truth. The new reference sweep scores the same raw geometry at each selected reference for matched comparison. F1 explicitly returns the original first-ray-referenced product. S2 uses exact world motion as an offline oracle. S3 uses causal M2 history. S4 adds nominal fused history and experimental B4-R2 warning checks, with no covariance-based permission rule. Sources and truth are separated. The new tests cast circles and oriented boxes independently for every ray and compute continuous clearance using physical shape intersection at reference time. Sampled clearance uses only independently measured in-corridor points at that time.

The archived casting formula integrates around its reference body origin with zero lateral velocity. For rotating archive cases, the M2 comparison expresses its estimated motion at the axle by conjugating the relative pose with the fixed axle offset. This matches the historical kinematic convention without using truth in S3. New simulations use the actual axle-to-base displacement throughout. Archived B3 outputs and all compared fields reproduced exactly.

| Archived first-ray result | S1 | S2 exact | S3 causal M2 |
| --- | ---: | ---: | ---: |
| False CLEAR / 42 scans | 3 | 0 | 0 |
| Maximum measured surface error | 116.249 mm | <10⁻⁸ mm | 10.965 mm |
| Maximum continuous clearance error where estimated and truth clearances exist | 88.358 mm | 16.948 mm | 14.891 mm |

The three failures were the intrusion scene at (0 m/s, −1 rad/s), (0 m/s, −0.5 rad/s) and (0.65 m/s, −0.5 rad/s). The corrected runs recover two, two and three relevant returns, respectively. The weak two-return cases rely on the original repeated-evidence confirmation in this archive. The third can satisfy the strong threshold. Smaller maximum clearance error for S3 than S2 here reflects sample placement and estimation error, while S2 remains the geometric oracle.

The development set exercises stationary motion, one low-speed arc and smooth S motion. The held set adds different speeds, yaw rates, translations, reversals and smooth paired lane paths, with separate scenes and biased noisy M2 recordings. Scan phases vary which portion of the motion observes the forward corridor. Obstacles span the footprint vicinity through the 4 m horizon and include narrow, boundary, occluded, outside and open cases. Disturbance recordings add gyro steps, drift, freezes, delay and missing samples, differential/common slip, missing wheels, coarse quantization, radius mismatch and combined faults. Recorded fault labels are absent from the correction engine. The contingency rules and thresholds were fixed before comparison.

| Midpoint, 30 ms wait, fixture infinity known-free | Requested | Correct BLOCKED | False CLEAR | Correct CLEAR | False BLOCKED | Withheld |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Held S1 | 180 | 117 | 23 | 36 | 4 | 0 |
| Held S2/S3/S4, each | 180 | 123 | 17 | 40 | 0 | 0 |
| Disturbed S1 | 198 | 131 | 23 | 34 | 10 | 0 |
| Disturbed S2 | 198 | 132 | 22 | 44 | 0 | 0 |
| Disturbed S3 | 198 | 110 | 18 | 36 | 0 | 34 |
| Disturbed S4 | 198 | 62 | 10 | 20 | 0 | 106 |

At midpoint, held S1 mean per-scan surface RMSE was 12.82 mm for cases with returns versus 0.11 mm with S3. Maximum surface error fell from 109.04 to 2.46 mm. In the disturbed set S3 reached 29.64 mm maximum surface error among emitted corrections. A stationary scan with a synthetic 0.28 rad/s gyro step shows direct harm: S1 has zero surface error and S3 produces up to 6.46 mm. S4 rejects this example. During the main disturbed run 25 rule-D-accepted midpoint intervals still exceeded at least one reviewed B4 relative-motion target. Rate agreement does not prove reliable yaw or translation. B4's original 0.5275° archived maximum relative yaw failure remains open.

At the scan-end reference, S2/S3/S4 each recovered 13 held false CLEAR cases but introduced one new one in an edge case. Exact correction itself cannot invent a return inside the reference corridor. At the scan-start reference, S3 recovered four but reached 31.39 mm maximum reported continuous clearance error, above the 30 mm clean comparison target. The corresponding midpoint maximum was 5.95 mm. Median held reference geometry age with the 30 ms budget was 117.98 ms for start, 67.98 ms for midpoint and 17.98 ms for end, before measured computation. Start and end truth move with the robot. Midpoint is the retained offline comparison because it combines measured recovery, absence of new false CLEAR in this held reference subset, and intermediate scene age. [Geometry, availability and performance figure](results/geometry_availability_and_performance.png) · [Counterexamples](results/counterexamples.csv).

## Causal timing, fallback and temporal confirmation

M2 history keeps at most 2 s, caps interpolation gaps at 40 ms and respects invalid epochs and lost translation. A scan's final ray plus 2 ms gives provisional delivery. Causal replay waits only up to its budget and uses actual alignment-release times. Arrival, requested reference, source-state stamp, reference age and total time from scan start are recorded. Full support includes interior brackets. Compute timings are measured separately, so the synthetic release tables do not claim middleware or physical end-to-end latency.

Held midpoint complete support for 0/10/20/30/50 ms was **7/74/119/180/180 of 180**. Disturbed support was **0/58/110/164/182 of 198**. Rule D qualified only 92 of the 164 disturbed scans supported at 30 ms. Additional modeled scan delivery delays, scan lengths and missing-history cases are in the delivery table. Apparent availability can rise as the scan arrives later while the represented scene grows older.

At midpoint and 30 ms for 198 disturbed requests, F1 corrected 92 and produced 106 uncorrected fallback results, with 18 false CLEAR and 14 false BLOCKED overall. F2 explicitly withheld 106, with 10 false CLEAR among 92 corrections. F3 emitted 106 UNKNOWN instead of withholding, retaining the same correction outcomes. Fallback trades availability for exposure to distorted raw geometry. Withholding or UNKNOWN also removes useful classifications. Policy is pending planning/control review.

Independent confirmation machines are advanced once per source observation. A strong scene first emitted BLOCKED on scan 2, and the weak scene showed uncertain clearance on scan 2 before BLOCKED on scan 3. CLEAR returned on scan 9 after three usable clear scans, and stale observations yielded UNKNOWN. The intermittent delayed scan was ignored after a newer observation. F1 and F3 use simulated explicit outcomes. Nothing changes the deployed state machine. [Causal queries](results/availability.csv.gz) · [Delivery sensitivity](results/delivery_sensitivity.csv) · [Fallback policies](results/policies.csv.gz) · [Temporal series](results/temporal.csv).

## Timing, acceptance and handover

The timing-only oracle sweeps shared clock, differential start, scale/increment and duration errors at ±1/2/5/10/20 ms, plus seeded jitter. Nonmonotonic inferred acquisition sequences are rejected. A shared 20 ms offset produced up to 7.94 mm measured-point error near an abrupt turn. A ±20 mm mount translation produced 20 mm error in the smooth oracle case. A +2° mount-yaw case reached 50.35 mm. Illustrative timing and extrinsic magnitudes are sensitivity inputs. They are not measured LD06 tolerances. [Timing and mount figure](results/timing_and_mount_sensitivity.png) · [Per-case sensitivity](results/sensitivity.csv).

The warmed 450-ray workload measured **1.08 ms** P95 for raw B3, **1.55 ms** for the full corrected pipeline, **0.295 ms** for prepared batch queries and **53.05 ms** for 450 individual relative queries. The full result includes snapshot construction, interval and reliability checks, transformed origins and rays, B3 coverage and confirmation. It excludes waiting, middleware, visualization and physical acquisition. The scan pipeline passed the provisional 10 ms offline objective on this WSL2 host. No corrected ROS stream, sustained ROS benchmark or Raspberry Pi claim is included.

| Gate | Disposition |
| --- | --- |
| Mathematical correctness and stationary equivalence | **PASS.** Original geometry and evidence remain equivalent for the 216 stationary comparisons and the 42 archived raw cases. |
| Offline regressions and communication | **PASS.** 149 offline tests, including the 130 baseline tests. Isolated Jazzy package build and prior B3/B3-R1 smoke checks passed at about 10 Hz using Cyclone DDS with independent domain 91. |
| Exact and M2 surface correction | **PASS on the defined archive.** The broader result is conditional on supported accurate motion. |
| Zero false CLEAR and universal 30 mm clearance | **FAIL.** Sparse sampling and reference-time effects remain. Some first-reference cases exceed 30 mm. |
| Archived B4 relative-motion accuracy | **FAIL, preserved.** Disturbed warning-free motion also exceeded the thresholds. |
| History and covariance as operational correction permission | **BLOCKED.** Qualified relative covariance is unavailable. |
| Gazebo, physical bench and deployment | **BLOCKED.** Verify driver first/last-ray timestamp conventions, angle and time ordering, clock alignment and resets, actual no-return policy, scan age and latency, extrinsics, state availability transport, calibrated sensor uncertainty, target-computer timing and planner fallback behavior. |

**Handover.** The offline prototype uses an immutable causal history snapshot and applies the motion from each original ray time into a common selected body reference. Integration requires a reviewed time/epoch and publication-availability contract across processes, a complete deadline with measured bridge and processing delays, and an explicit policy for stale, missing or unreliable correction. No corrected `LaserScan` repacking or new transport is proposed. A future Gazebo experiment requires verified bridge time semantics first. Physical operation requires its own measured acceptance results.

## Decisions D112–D121

| Decisions | Disposition |
| --- | --- |
| D112–D114 | Offline only. Shared B3 evidence logic preserves original indices, range parameter, moving origins and SE(2) directions. |
| D115–D117 | Compare start, midpoint and end. Exact motion only supplies the synthetic oracle and truth. Estimated correction uses causal M2 batch queries. |
| D118–D119 | Compare qualified, fallback, withheld and UNKNOWN results with the requested denominator. Evaluate geometry, clearance, classification and availability jointly. |
| D120–D121 | Measure the complete offline pipeline. Retain production single-pose B3 and existing M2 until separate integration and physical validation. |

## Reproduction

From the repository root with existing Python, NumPy and Matplotlib:

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation:$PWD/validation/b3_refinement/deskew:$PWD/validation/b4_refinement/motion_history:$PWD/validation/b4_refinement/nominal_accuracy:$PWD/validation/b4_refinement/reliability"
export OPENBLAS_NUM_THREADS=1
python3 -B validation/b3_refinement/deskew/run_deskew.py --out /tmp/mct443s-b3-r2
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/{static/test_static,deskew/test_deskew}.py \
  validation/b4_refinement/{nominal_accuracy/test_refinement,reliability/test_reliability,motion_history/test_history_study}.py
```

For the existing ROS smoke tests, build the navigation package in an isolated Jazzy workspace, source its install and use the verified Cyclone DDS settings `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=91` and `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`. Run both `python3 -B validation/b3/ros_run.py /tmp/mct443s-b3-r2-smoke --smoke` and `python3 -B validation/b3_refinement/static/ros_smoke.py`. Domain 91 is for independent testing. Machine-dependent timing is stored separately. Read the larger tables using a gzip-aware CSV reader.
