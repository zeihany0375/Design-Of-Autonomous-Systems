# B2-R1 lookahead and camera visibility

## Experiment design

The detector and nominal settings are from commit `06f5149c7daeeb9c7c9b076449da6d586dd314ee`. The experiments call the existing detector directly with a copied configuration. They use the original 30 mm boundary and center limits and the 3° heading limit. Camera motion, illumination changes, and state estimation are outside the optimization. No ROS transport was needed.

- **E01.** Sweep 0.90–1.60 m by 0.05 m. Use six clean images and 63 adjacent-lane poses at nine robot offsets from −0.20 m to +0.20 m by 0.05 m, crossed with lane headings of 0°, ±5°, ±10°, and ±15° in the robot frame. Positive robot offset shifts the lane stripes right. The experiment renders 10 m straight strips centered at the robot's longitudinal station and clips the polygons in optical coordinates before projecting them. The original B1/B2 fixtures remain available for comparison.
- **E02.** Keep pixels and truth fixed. Add a signed error to the supplied optical origin height or downward pitch, or scale both focal lengths by a signed percentage with principal point unchanged. Sweep the required magnitudes at 1.10, 1.55, and 1.60 m. Probe smaller errors at 1.10 and 1.55 m to see which nominal detections are retained. Perturbations are applied one at a time. Counts include every expected lane at every pose.
- **E03.** Render new images and supply matching intrinsics and extrinsics. Change one of optical height, horizontal field of view, or downward pitch while preserving the 640 × 480 image and the other nominal camera settings. Include two variants combining 70° FOV with 100 mm or 120 mm optical height to test whether better lateral coverage and more vertical sampling work together. Recheck each candidate optimum at ±2 mm height, ±0.25° pitch, and ±2% focal length errors. Provenance and every rig parameter appear in [configuration.json](results/configuration.json).

### What “visible” means

The physical lane exists wherever the independent tape geometry defines its boundaries. At each forward coordinate, the visibility model tests whether both edges of each tape stripe lie inside the image. For a straight stripe at fixed lateral offset in the track frame, the optical coordinates vary linearly with forward distance. Multiplying the pixel inequalities by positive optical depth gives linear constraints. Intersecting them yields an exact forward interval for the flat, ideal pinhole model. The **useful interval** additionally clips to the detector's ROI and 0.18–1.80 m forward range. A lane counts as **observable at the lookahead** when that position is in the useful interval of both stripes. This geometric count omits rasterization, occlusion, threshold quality, and fit support. The visibility values for edited B2 images describe the underlying tape envelope, so an occluded region or tape gap may remove pixel evidence inside it.

The detector can report a lane slightly outside that interval using its unchanged 0.06 m extrapolation allowance, so its count can exceed exact-at-lookahead visibility. Conversely, a visible stripe may be too short, narrow or low-contrast for a valid fit. The per-case records store physical truth, image and useful intervals, fitted intervals and residuals, pair overlap and extrapolation, and observed errors. A closest-center match within all three limits earns one correct detection. A duplicate or estimate outside the limits counts as a false positive and leaves the truth lane missed. Blank error fields indicate no comparable estimate. Post-run diagnostics classify misses using visibility, binary mask contrast, and nearby contour/fit evidence. The classification is diagnostic evidence. Contour and fit causes can overlap.

## Reproduction

From the repository root, use Python with NumPy, OpenCV, Matplotlib and pytest.

```bash
export PYTHONPATH="$PWD/src/mct443s_navigation"
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py
OPENBLAS_NUM_THREADS=1 python3 -B validation/b2_refinement/lookahead/run.py
```

Use `--out /tmp/lookahead-results` to regenerate separately. Gzip files are tabular CSVs readable with `gzip -dc` or Python's `gzip.open(..., "rt")`. Timing is kept in a separate per-case CSV and reflects the execution host. Configuration parameters and geometric records are independent of the benchmark clock.

## Evidence

- [Nominal sweep](results/nominal_sweep.png) and [availability heatmaps](results/availability.png) show visible, reported and correct results across distance and pose.
- [Image overlays and ground support](results/visible_support.jpg) show the same lane-center pose under the three compared configurations. Grey lines represent tape locations, blue image visibility, green useful visibility, orange fitted support and black vertical marks the selected lookaheads.
- [Calibration curves](results/calibration.png) show correct counts separately from clean numerical errors. Gaps in error curves indicate missing measurements.
- [Camera comparison](results/camera_comparison.png) compares height, field of view, and pitch. [Camera metrics](results/camera_metrics.csv) quantify the midpoint/zero-yaw center-stripe near blind distance, earliest visible outer stripe and projected tape width at 1.60 m. The width is a pinhole scale calculation even if that point falls outside the image or ROI.
- [E01 per case](results/E01.csv.gz), [E02 per case](results/E02.csv.gz), [E03 per case](results/E03.csv.gz), [nominal summary](results/nominal_summary.csv), [camera summary](results/camera_summary.csv), and [final comparison including challenging and negative fixtures](results/comparison.csv.gz).

## Findings and recommendation

| Configuration | Lookahead | Correct transition lanes / 126 | Both lanes / 63 poses | Correct fixed B2 lanes / 22 | Total false positives | Invalid frames / 84 | Matched core P95 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Nominal camera, production setting | 1.10 m | 90 | 27 | 19 | 0 | 4 | 3.77 ms |
| Nominal camera, extended sweep optimum | 1.55 m | 108 | 45 | 20 | 0 | 5 | 3.79 ms |
| Hypothetical 70° FOV, 120 mm optical height, nominal pitch | 1.55 m | 124 | 61 | 19 | 0 | 6 | 4.06 ms |

The fixed B2 comparison includes negative and challenging fixtures. All three correctly rejected empty floor, the lone stripe, and dark clutter without tape. All three missed the low-light lane. The extended nominal lookahead recovered the far lane from either centered position, but missed the short track-end scene. The best hypothetical design still missed the shadow and track-end scenes. The B2 lighting and occlusion fixtures use image-space edits, so their masks need not represent exactly the same physical shadow or occluder across camera variants.

### E01 — Nominal camera

At zero heading, **1.20 m** was the first tested distance where both lanes passed at all nine lateral positions, including both lane centers. Across all seven headings, **1.55 m** was the shortest tested distance achieving the maximum coverage. The next point at 1.60 m tied it. At 1.55 m, 14 transition lanes were outside the relevant full-image tape support and four others lacked contour or fit support. The 1.55 m run retained all seven clean lanes. Clean maximum boundary and center errors increased from 5.90 and 2.95 mm to 7.24 and 3.62 mm. Maximum clean heading error was 0.086° at both distances. The largest transition boundary, center and heading errors among reported lanes were 11.04 mm, 6.13 mm and 0.109° at 1.55 m.

The farther pose intersection narrows the apparent angular separation of the lanes, letting more stripes fit in the image. At larger heading deviations the entire track shifts toward a camera edge. At ±15° the nominal 1.55 m run recovered 13 of 18 lanes for each sign. No lookahead in the nominal sweep recovered both lanes at all required poses.

### E02 — Calibration sensitivity

| Signed one-factor perturbation | Correct lanes at 1.10 m / 133 | Correct lanes at 1.55 m / 133 |
| --- | ---: | ---: |
| None | 97 | 115 |
| Height −2 / +2 mm | 97 / 93 | 116 / 111 |
| Pitch −0.10 / +0.10° | 93 / 97 | 111 / 105 |
| Pitch −0.25 / +0.25° | 74 / 55 | 41 / 29 |
| Focal length −1 / +1% | 89 / 85 | 89 / 55 |
| Focal length −2 / +2% | 45 / 31 | 2 / 0 |

At 1.55 m, the largest tested symmetric perturbations preserving all seven clean lanes were **±2 mm height, ±0.10° pitch and ±0.25% focal length**, applied independently. The 1.10 m setting preserved all seven at ±1% focal length. These are measured points on the test grid. They are neither interpolated tolerances nor guarantees for combined errors. Across the full transition grid, even +0.5 mm height, −0.025° pitch, or −0.25% focal length each lost two previously passing lanes at 1.55 m. The grid therefore establishes no symmetric bounds at those smallest tested magnitudes that preserve every nominal transition detection. A conservative estimate for that stronger requirement would need smaller errors plus tests of combined perturbations and repeatability.

Distant floor rays run nearly parallel to the floor. Pitch and focal errors change the vertical ray component, and dividing by that small component magnifies error in the floor intersection. Calibration can also shift the apparent start or end of the fitted interval across the lookahead. This explains why a case may disappear even when the estimates on nearby poses remain accurate. At positive 0.10° pitch, 1.55 m returned 11 out-of-target estimates, while the same perturbation at 1.10 m returned none.

### E03 — Camera trade-offs

- **Field of view.** Widening from 60° to 70° alone raised peak transition coverage from 108 to 114 lanes. At 80° it fell to 112, and at 90° to 102 despite greater analytical visibility. At 1.60 m the nominal projected tape is about 7.43 px wide in the midpoint pose, versus 6.12 px at 70° and 4.29 px at 90°. A wider lens leaves fewer pixels per stripe at fixed resolution. ROI and fit support can limit detection even where image geometry admits both stripes.
- **Height.** The 100, 120 and 150 mm single-factor variants reached 112 transition lanes. The 150 mm variant was strongest under the six selected perturbations, with 675 of 798 lanes meeting the targets across those trials. Raising the optical origin also pushed the center-stripe near blind region from about 0.168 m to 0.268 m at 150 mm. The blind region is measured from the base origin, before the production minimum range is imposed.
- **Pitch.** The 10° and 15° variants peaked at 107 and 104 transition lanes. At 25° and 30°, no tested 0.90–1.60 m lookahead produced a supported lane under the unchanged ROI and fit criteria. A steeper downward view brings the first visible nearby ground closer and can exclude distant tape from the top of the useful image region.
- **Combined variants.** 70° with 100 mm height yielded 122 transition lanes. With 120 mm height it reached 124 and resolved both lanes in 61 of 63 poses. Both remaining misses were outside full-image tape support at the selected lookahead. Its 626 of 798 correct under the selected perturbations exceeded the nominal camera's 299 but fell short of the 150 mm height-only variant. The ranking prioritizes nominal lane availability, then clean accuracy eligibility, false positives, selected perturbation performance, and shorter lookahead. Timing and feasibility are compared separately.

**Provisional recommendation for review.** Use **1.55 m as the nominal-camera candidate for controlled follow-up**. It improves adjacent-lane availability with essentially unchanged core time, and its extra calibration sensitivity and reduced track-end availability argue for keeping **1.10 m in production** until the camera is calibrated and the operating envelope is agreed. The 70°/120 mm result is a hypothetical comparison case for modeling. Synthetic results do not establish a need for a purchase or mechanical redesign.

Mechanical and simulation owners should confirm optical height, pitch, FOV, usable resolution, lens distortion, and field visibility with actual track and mount geometry. Planning and control should agree how much heading deviation requires both lanes, how to handle an unavailable far lane and track end, and what lookahead can be used at the target speed. The 0.40 m tape measurement convention still requires confirmation. Lighting research stays outside this refinement.

## Verification status

| Check | Result |
| --- | --- |
| Existing offline tests and added tests | **PASS.** All 29 existing tests and three added checks passed. The added checks cover deterministic transition rendering, an analytic frustum intersection, and B2 nominal count/error reproduction to 1 µm or 1 µdeg for the rounded reference fields. |
| Nominal clean targets | **PASS.** All seven lanes met the existing limits at every E01 distance. |
| Full two-lane availability | **FAIL.** No tested geometry covered every transition pose. The low-light fixture remains a miss. |
| Physical configuration and controller suitability | **BLOCKED** pending measured camera data and team review. ROS communication is outside this offline refinement and was not retested. |
| Processing | **PASS** for the 30 Hz core budget in this WSL2 run. The 1,035-call sweep averaged 2.81 ms, with a 3.72 ms P95 and a 6.11 ms maximum. These timings do not establish Raspberry Pi throughput. [Timing details](results/timing.txt) |

The production detector, its defaults, the original B2 evidence, and the URDF are outside this refinement. No recommended change has been applied.
