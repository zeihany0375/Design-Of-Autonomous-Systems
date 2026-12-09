# B3-R1 static obstacle robustness

B3-R1 starts at `b85fab4e42d81c0a14eaf936474d92a1d9d0613b`. The archived B3 static matrix reproduced exactly before and after the supplementary output change. Its denominator includes the original physical blocking cases, even when neither corridor-relevant nor whole-object samples exist. The production 4 m front-face horizon, 40 mm margins, grouping, support, confirmation and coverage settings are unchanged. Synthetic scans use the documented infinity no-return convention. The production default remains unknown.

## Decisions and methods

| Decision | Evidence and scope |
| --- | --- |
| D45 | Measure range-dependent ray separation. Report geometric resolution as a diagnostic. Keep physical and sampled denominators separate and test the availability implications of qualification. |
| D46 | Compare finite segments clipped against the footprint and corridor rectangles. Require consecutive indices, same cluster, finite returns, bounded length and range step, and a third adjacent sample with a consistent local tangent. A full unique angular seam may connect. A duplicate endpoint does not create a distinct ray. |
| D47 | Compare exact measured points, an isotropic bounding square, and axis-dependent deterministic bounds around measured points. Treat possible-only intersections as UNKNOWN when the exact detector would otherwise clear. Keep direct strong evidence and nominal clearance. |
| D48 | Preserve a separate nearest unconfirmed measured surface alongside confirmed clearance. This diagnostic is implemented. The segment and uncertainty-based classifications remain offline experiments. |
| D49 | Defer deskewing until B4 produces a validated time-aligned pose estimate. Static uncertainty does not account for motion during a scan. |

### Sampling and observation adequacy

For adjacent rays at equal range \(r\) and angular step \(\Delta\theta\), spacing is \(2r\sin(|\Delta\theta|/2)\). A front-facing rectangle of width \(w\) subtends approximately \(2\arctan(w/(2r))\). Dividing by the angular step estimates how many rays pass through it. Curvature, obliquity, partial intrusion, occlusion and grid alignment all change that estimate. The band diagnostic uses the farthest corner range of each corridor band at nominal geometry. Its comparison with a declared width describes geometric resolution. It does not estimate detection probability or certify free space.

At nominal 0.8° the final band spacing is about **57 mm**. For the centered front-facing rectangles, five tested alignments at 4 m had a minimum evaluated persistent width of **50 mm** and minimum immediate width of **200 mm**. The 50 mm result describes those alignments. Requiring a 50 mm width to exceed the final-band spacing would suppress all 74 otherwise correct archived CLEAR results. A 75 mm rule would preserve all 74. No qualification gate is enabled in production.

| Step | Correct BLOCKED / 1,245 physical blockers | Whole blocker unsampled | Samples only outside corridor |
| ---: | ---: | ---: | ---: |
| 0.4° | 1112 | 28 | 105 |
| 0.6° | 1069 | 49 | 127 |
| 0.8° | 1025 | 87 | 133 |
| 1.0° | 994 | 116 | 135 |
| 1.2° | 972 | 140 | 133 |

The sweep uses five grid phases, eight widths (10–200 mm), eight requested distances (0.1–4.0 m), and centered rectangles, circles, oblique rectangles and partial intrusions. Some requested intrusion positions fall beyond the exact 4 m boundary and are correctly kept out of the physical-blocking denominator. At 4 m, the sampled persistent rectangle minimum was 30, 40, 50, 75 and 75 mm for the five angular steps. The alternatives are hypothetical sampling grids. [Sampling curves and heatmaps](results/sampling_and_failures.png) · [Per-case sampling](results/sampling.csv) · [Envelope minima](results/envelope_summary.csv)

### Supported segments

The clipper computes the interval of the finite segment parameter inside the rectangle and takes the endpoint with minimum x. Segment-only evidence stays weak and uses the existing confirmation count. Measured intersections keep their measured clearance. Interpolated intersections are identified as such in the experiment. Neither interpolation nor synthetic geometry adds a laser ray.

The selected development setting was a **50 mm** maximum segment with **25 mm** maximum neighboring range jump and tangent cosine at least **0.85**. No segment setting recovered an archived false CLEAR case. Of the 37, **eight** blockers generated no surface return, while **29** generated returns only outside the corridor. A chord joining exterior returns can fail to reach a curved tangency, and a chord across a concavity or adjacent objects can cross empty space. The wider settings and these negative configurations were audited separately. There is no basis to enable segment inference or segment uncertainty in production. [All archived misses by variant](results/archived_false_clear.csv) · [Segment grid on the 37 misses](results/segment_archive_grid.csv) · [Curved, occluded, concave and separate-object cases](results/segment_diagnostics.csv) · [Measured and inferred geometry examples](results/measured_evidence.png)

### Deterministic uncertainty

For planar measured position \(P=t+r u(\theta)\), the first-order change is \(\delta P\approx\delta t+u\,\delta r+r u_\perp\,\delta\theta\). Thus angular error becomes more important at distance and displaces a forward sample mainly laterally. The direction-dependent implementation includes radial sensitivity, tangent sensitivity, per-axis translation and a second-order rotation remainder with a range-angle interaction bound. The isotropic comparison uses a square enclosing a circular displacement bound. These are engineering assumptions. Beam direction uncertainty and angular grid spacing are independent quantities.

Signed measurement perturbations cover the requested 0–30 mm range, 0–20 mm lateral translation, and 0–2° yaw grid, plus a selected combined case and a separate 0.1° beam-uncertainty probe. Geometry generation stays fixed. The displacement checks confirmed the bounds enclosed all **unperturbed measured samples** under the injected perturbations. Ideal surface locations could lie outside the bound because the held-out scan also includes seeded range noise. Those misses are counted separately. The model provides no calibrated confidence level.

The frozen selected directional model uses **5 mm range**, **5 mm translation**, **0.25° mounting yaw** and **0.10° beam direction** bounds. On the separate signed-perturbation sweep, baseline, isotropic and directional models all returned 104 true BLOCKED cases of 140, and eight false BLOCKED due to perturbed measured points. False CLEAR counts were 36, 28 and 28. Of 112 physically clear cases, 104, 91 and 99 stayed CLEAR. This illustrates why the narrower directional model is more useful than the isotropic comparison on these scenes. The selected response remains an experiment. Neither model negates a direct strong obstruction.

For an eligible sampled point, minimum feasible x minus the front boundary, clipped at zero, is a lower **sampled-surface** clearance bound. It can include a nearer possible point. It does not represent a measured range or guarantee the nearest continuous or unsampled surface. The essential measured clearance stays unchanged. [Perturbation details](results/perturbations.csv) · [Calibration and classification](results/classification_and_calibration.png) · [Clearance bounds](results/uncertainty_and_clearance.png) · [Boundary decisions and timing](results/boundary_and_timing.png)

## Matched classification and accuracy

The development subset comprises nine deterministic scenes (six physical blockers). Ranking prioritizes false BLOCKED, false CLEAR, blocking count, correct CLEAR and UNKNOWN. The held-out subset uses nine different scenes and noise seeds, rotations, alignments and obstacle combinations. The candidates were frozen before the held-out comparison. One-factor perturbations are separately reported on the held-out geometry. The original 423-scene archive remains separate.

| Archive method | Physical / sampled blocking | True BLOCKED | False CLEAR | False BLOCKED | UNKNOWN | Correct CLEAR / 75 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Baseline | 337 / 300 | 300 | 37 | 1 | 11 | 74 |
| Segments | 337 / 300 | 300 | 37 | 1 | 11 | 74 |
| Directional uncertainty | 337 / 300 | 300 | 8 | 1 | 56 | 58 |
| Combined | 337 / 300 | 300 | 8 | 1 | 56 | 58 |

Uncertainty changed 29 original false CLEAR results to UNKNOWN and changed 16 correct CLEAR results to UNKNOWN. **Zero** archived misses became BLOCKED. Physical blocking recall remained 89.0%, and clear availability changed from 98.7% to 77.3%. No candidate introduced a new false CLEAR on matched nominal inputs. All methods returned 6/6 development blockers and 3/3 clear scenes. Held-out all returned 4/5 blockers, including every sampled case. The missed blocker was unsampled. Baseline and segments cleared 4/4 held-out clear scenes, while uncertainty and combined cleared 3/4. The confirmed clearance RMS/max stayed **4.88/31.87 mm** on the archive. Strong evidence remains immediate, and weak confirmation within two usable scans contributes at most one 100 ms interval in the archive comparison. [Full matrices](results/confusion.csv) · [Per-case evidence](results/comparison.csv) · [Split and accuracy totals](results/summary.csv)

## Implemented supplementary output

The development adapter reports `uncertain_obstacle_present`, `uncertain_clearance_valid`, `nearest_uncertain_clearance_m`, `uncertain_surface`, and `uncertain_evidence_source`. These refer to the nearest relevant unconfirmed **measured point** from the current valid scan. Confirmed clearance retains its original meaning. With both present, either can be nearer. Promotion to confirmed removes that observation from the uncertain field. Contact or footprint overlap reports zero uncertain clearance. An unavailable distance is internal NaN and JSON null. Stale guards, timestamp rejection, missing TF, invalid scans, clock reset and held BLOCKED without fresh geometry supply no old distance. Debug markers show the nearest unconfirmed point in amber and the selected confirmed surface in white.

The audit confirmed that a repeated inclusive endpoint contributes one distinct ray to strength. A cluster's spatial strength includes adjacent supporting points outside the corridor, even if only one point directly intersects. Weak association is robot-relative and does not track motion. UNKNOWN clears the pending clear count, and scans without matching weak evidence break weak confirmation. A blocked latch remains until clear release, invalid input reset or expiry. Duplicate and reordered scans do not count twice. The corrected reporting gap was loss of a nearer weak observation from the previous confirmed-only output. The essential production interface remains pending approval and has no changed fields.

The installed-node cross-process check matched 11/11 scans with debug off and on near 10 Hz. It observed **1.451 m confirmed** and **0.378 m uncertain** together, then **0.378 m confirmed** with no uncertain distance on the next consistent scan. Source stamps, frame IDs, strict JSON, stale invalidation, missing TF, marker reception and debug-independent output passed. [ROS smoke record](results/ros_smoke.json)

## Verification and recommendation

| Check | Status |
| --- | --- |
| Offline baseline and regression | **PASS**. 71 prior tests passed before changes. All 81 tests passed with ten added tests. The archived confusion matrix matched exactly. |
| Jazzy build and communication | **PASS**. The focused B3-R1 output test and existing B1, B2 and B3 cross-process smoke checks passed on isolated Cyclone DDS. |
| Processing budget | **PASS**. All profiles stayed below 10 ms core P95 on identical warmed WSL2 workloads. Baseline, segments, uncertainty and combined measured 0.98, 1.55, 1.54 and 1.51 ms respectively. Independent run variation means these increments do not add. Mean, median, P95, maximum and P95 increments are recorded separately. |
| Zero false CLEAR and full geometry envelope | **FAIL**. Sampling gaps remain, and the archived 31.87 mm boundary error remains above 30 mm. Clean sampled basic cases retain the original accuracy. |
| Physical uncertainty and deployment | **BLOCKED** pending measured range and angle uncertainty, mount calibration, real blind regions, verified driver semantics and integration. |

**Retain B3 classification defaults and the supplementary nearest-uncertain measurement.** Keep resolution qualification and directional bounds available as offline diagnostics. Their reduction in false CLEAR comes at the cost of lower CLEAR availability, with no recovered BLOCKED outcomes on the archive or held-out cases. Segment interpolation added computation with no observed recall gain. Evaluate deskewing only after B4 provides ROS-time-aligned state, credible pose uncertainty, and verified scan acquisition timing. No B4 work starts here.

## Reproduction from repository root

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation"
export OPENBLAS_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py \
  validation/b2_refinement/lighting/test_lighting.py \
  validation/b2_refinement/performance/test_performance.py \
  validation/b3_refinement/static/test_static.py
python3 -B validation/b3_refinement/static/run.py

source /opt/ros/jazzy/setup.bash
colcon build --packages-select mct443s_navigation
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 -B validation/b3_refinement/static/ros_smoke.py \
  --out validation/b3_refinement/static/results/ros_smoke.json
python3 -B validation/b3/ros_run.py /tmp/b3-r1-bench --smoke
python3 -B src/mct443s_navigation/test/ros_smoke.py
python3 -B validation/b2/ros_smoke.py
```

Domain 91 is for independent testing. Use `--out /tmp/b3-r1-static` on the offline runner to regenerate separately. The [selected configuration](results/configuration.json) records the synthetic settings and host versions, and the [timing table](results/timing.csv) keeps nondeterministic timings separate from geometry evidence. WSL2 performance does not establish Raspberry Pi timing.
