# B2-R2 lighting robustness

## Controlled setup

The production detector starts from B2 commit `06f5149c7daeeb9c7c9b076449da6d586dd314ee`. B2-R1 results at `0104b0c987126b2d6521486a45e4fcfccbf71a65` remain the reference for camera visibility. B2-R2 uses 640 × 480 pixels, 60° horizontal FOV, the existing camera translation, 0.32412 rad pitch, 0.060242 m optical height, 1.10 m lookahead, and 0.40 m lane width with 0.019 m tape. The ROI, 0.18–1.80 m projection range, disabled morphology, physical quality gates, and 0.06 m extrapolation limit are shared across all trials. Geometry limits remain 30 mm per boundary and center and 3° for heading. A small mask entry point lets the experiments call the same contour, sampling, projection, fit, and pairing code as the normal detector.

| Decision | Method and rationale |
| --- | --- |
| D15 | Keep fixed inverse threshold 100 as the reference. A pixel at or below the threshold becomes foreground. Under uniform dimming the archived floor reaches 78, so the entire ROI becomes foreground and the mask loses the tape/floor distinction. Test 40, 60, 80, 100, 120, and 140. |
| D16 | Compare Otsu and adaptive mean/Gaussian masks with the same fixed downstream stages. Otsu chooses the global histogram split that maximizes between-class variance. A shadow, bright strip or floor gradient can compete with tape, especially when tape occupies few pixels. Adaptive masks compare each pixel with a local mean or Gaussian-weighted mean minus a constant. Windows of 15, 31, 51, and 71 px and constants of 3, 5, 10, and 15 cover small local corrections and wider windows. A window needs floor on either side to resolve a broad stripe. Larger windows see more illumination variation. Small constants admit more noise and seams. |
| D17 | Test a conditional gate that always starts with fixed 100. Evaluate an alternative only when at least 65% of the ROI is foreground, the 90th intensity percentile is at most 100, and the 90th minus 1st percentile is at least 12 gray levels. The last test keeps a flat dim image from triggering merely because its mask is saturated. The gate selects one mask before fitting, using no lane count, validity result, filename or ground truth. A selected mask still has to pass all geometry tests. |
| D18 | Keep one geometry pipeline. An attractive mask can still fragment a stripe, merge it with a shadow edge, produce a stripe wider than the physical gate, or leave inadequate paired support around the lookahead. The evaluation scores the final geometry and availability. |
| D19 | Favor the lowest false positive rate, then normal-scene retention, availability and accuracy. Timing and simplicity determine whether a measured gain is practical. Preserve the production configuration until review. |

## Images and scoring

The archive is the 21 unchanged B2 images. The development and held-out sets each contain 48 images and 46 physical lanes, including nine negative frames per split. Lighting changes preserve the inherited physical truth. Brightness gains from 0.15 to 1.25 use clipping. Contrast gains from 0.01 to 1.20 compress or expand intensity about a split-specific pivot. Additional images use opposing horizontal gradients, a vertical gradient, localized brightness, hard and softened elliptical shadows, seeded noise with selected impulses, synthetic tile seams, clutter, floor texture and elongated marks. Combinations include dim plus noise, uneven plus clutter, and shadow plus occlusion. Negative cases have zero lane truth. The experimental splits use different source poses or photometric parameters, spatial offsets and seeds, and contain no byte-identical frames across the split. They share a renderer and some underlying geometry, so this is a photometric holdout.

The development grid ranks by negative false positives, total false positives, normal/bright detection, then total correct lanes and peak center error. The selected settings are frozen before scoring the held-out set and archive. Geometry outside tolerance and duplicate matches count as false positives, with the unmatched physical lane counted as missed. Accuracy columns summarize correct estimates separately. Availability divides correct estimates by all physical lanes. Independent B2-R1 frustum calculations give geometric observability for both tape boundaries at the lookahead. This count is an ideal tape envelope. It does not model a shadow or pixel occlusion; detection can also use the permitted short extrapolation. Diagnostics distinguish visibility limits, incorrect accepted geometry, low mask support or occlusion, contour/fit rejection, and pairing/support issues. They describe evidence of failure and do not identify a unique cause in every scene.

## Reproduction

From the repository root, use NumPy, OpenCV, Matplotlib and pytest.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation"
export OPENBLAS_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py \
  validation/b2_refinement/lighting/test_lighting.py
python3 -B validation/b2_refinement/lighting/run.py
```

Use `--out /tmp/b2-lighting` for a separate results directory. The runner uses one OpenCV thread. Each selected method warms up on the full 117-image collection, then runs four timed passes without diagnostic evidence or overlays. The segmentation metric includes grayscale preparation and the conditional gate where used. The fallback-only timing measures the alternative mask calculation after the gate. Timing results are separate from deterministic metrics. ROS 2 transport is outside this offline refinement.

## Evidence

- [Original example images](results/examples), [ROI histograms](results/histograms.png), [mask and fallback comparisons](results/masks.jpg), [lane overlays and misses](results/overlays.jpg)
- [Held-out brightness, contrast, shadows, uneven illumination and false positives](results/held_out_performance.png)
- [Parameter sensitivity and split comparison](results/parameter_sensitivity.png), [geometry error and timing](results/accuracy_and_timing.png)
- [Development grid](results/development_grid.csv), [per-case results](results/per_case.csv), [method totals](results/summary.csv), [contour widths and counts](results/shape_diagnostics.csv), [timing](results/timing.csv), [configuration](results/configuration.json)

## Results

| Method | Development correct / 46 | Held-out correct / 46 | Archive correct / 22 | Archive dim / uneven | Core P95 (ms) |
| --- | ---: | ---: | ---: | --- | ---: |
| Fixed 100 | 22 | 24 | 19 | Miss / pass | 5.73 |
| Fixed 40 | 35 | 34 | 20 | Pass / pass | 5.11 |
| Otsu | 35 | 34 | 19 | Pass / miss | 5.98 |
| Adaptive mean, 31 px and C=15 | 36 | 36 | 19 | Pass / pass | 64.14 |
| Adaptive Gaussian, 51 px and C=10 | 36 | 36 | 19 | Pass / pass | 77.02 |
| Fixed 100 with gated Otsu | 32 | 34 | 20 | Pass / pass | 6.40 |

All six methods preserved the seven archived clean lanes and rejected the three archived negatives and nine held-out negatives. No selected method returned an out-of-tolerance, duplicate, or unexpected lane in these sets. All 43 development settings also produced zero false positives in this test set. This is a measured result on the supplied synthetic negatives. Dark markings that closely mimic parallel tape remain a risk.

**Fixed 40** increased held-out availability from 24 to 34 of 46 lanes (52.2% to 73.9%). It detected 18/21 brightness, 1/7 contrast, 4/4 uneven, 3/3 shadow, 3/4 noise, 2/4 clutter, and 3/3 combined lanes. Fixed 100 detected 12/21, 4/7, 1/4, 1/3, 4/4, 2/4, and 0/3 respectively. Fixed 40 loses three contrast and one noise detections relative to the baseline in those categories. At gain 0.15, floor intensity is still at or below 40 and all three lanes are missed. At gain 0.25 and 0.33 it recovers all three at each gain. Its maximum correct held-out errors were 5.90 mm boundary, 2.95 mm center, and 0.344° heading. It invalidated 20/48 frames, including all nine negatives, versus 28/48 at fixed 100. Development correct counts at thresholds 40, 60, 80, 100, 120, and 140 were 35, 28, 23, 22, 19, and 19.

**Otsu** selected 6 on the archived dim image, leaving about 1.3% foreground. On the uneven archive it selected 168 and labeled about 47.7% foreground. It succeeded on all ideal contrast-only held-out images, including tiny intensity differences on flat, noise-free floors, and missed all three held-out shadow lanes. Those low-contrast results do not establish a real-camera contrast limit. Otsu also produced a peak core time of 82.28 ms, despite meeting the P95 budget.

**Adaptive mean and Gaussian** covered all 21 held-out brightness lanes and 5/7 contrast lanes but lost the archived shadow lane and failed the timing budget. The selected settings were the best-ranked development settings in each family. Correct counts over the development grid ranged from 31–36 for mean and 23–36 for Gaussian. In held-out high noise, mean produced 15,022 contours and Gaussian 11,466, versus 341 at fixed 100. Their surviving stripe fits included narrow fragments below 2 mm, and neither formed a valid lane in that frame. The shadow example produced four adaptive contours versus two fixed contours. Tile seams produced adaptive evidence but no accepted lane. On the clean adjacent-lane image the fitted median widths remained comparable across methods (about 19–27 mm), with the measured width affected by rasterization and perspective. [Shape diagnostics](results/shape_diagnostics.csv)

**Conditional Otsu** was the simplest among the three fallback variants tied at 32 correct development lanes. It triggered in 7/48 held-out frames, including six dim brightness frames and one dim-noise frame. It triggered in 1/21 archive frames and zero normal or bright held-out brightness frames. It recovered the lowest brightness cases while preserving the archived uneven lane. It found 34/46 held-out lanes, the same total as fixed 40 with a different set of misses. The specific saturation gate leaves many uneven and shadow failures on the fixed path. Fallback-only P95 was 0.67 ms. Its combined activation rate was 12.8% over the benchmark collection.

| Method | Segmentation P95 (ms) | Core mean (ms) | Median (ms) | P95 (ms) | Maximum (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Fixed 100 | 0.50 | 3.33 | 3.34 | 5.73 | 8.56 |
| Fixed 40 | 0.43 | 2.68 | 2.78 | 5.11 | 8.42 |
| Otsu | 0.95 | 4.39 | 3.52 | 5.98 | 82.28 |
| Adaptive mean | 1.11 | 7.98 | 3.50 | 64.14 | 104.21 |
| Adaptive Gaussian | 4.50 | 12.94 | 6.03 | 77.02 | 166.56 |
| Conditional Otsu | 2.25 | 3.32 | 3.16 | 6.40 | 9.01 |

The timing table uses identical WSL2 input sets and execution settings for each method. The large difference between adaptive segmentation and total core times is consistent with the many candidate contours created in noisy masks. It does not imply equivalent timing on Raspberry Pi.

## Recommendation and acceptance

**Recommend fixed 40 for controlled physical review.** It meets the defined synthetic acceptance checks, ties conditional Otsu in held-out and archive availability, and uses a single threshold with the tightest measured timing tail. Conditional Otsu ranks second because it extends dim-scene coverage but adds selection logic and yields no net availability gain. Always-on Otsu loses the archived uneven scene. The adaptive pair offers the highest held-out count but is ineligible on core timing and loses the archived shadow. Fixed 100 remains the official reference and production setting.

| Check | Status |
| --- | --- |
| Regression and experiment tests | **PASS.** All 32 prior tests and seven added tests passed. Fixed 100 matched the production detector on all 117 images. The archived B2 nominal comparison remains in the regression suite. |
| Recommended setting, synthetic acceptance | **PASS.** All seven archived clean lanes, dim and uneven recovery, negative rejection, increased held-out availability, and core P95 below 33.3 ms. |
| Adaptive P95 and full robustness | **FAIL.** Both selected adaptive methods exceeded 33.3 ms. No selected method covered all held-out scenes. |
| Physical validation and deployment | **BLOCKED** pending exposure-controlled camera recordings and team review. Confirm performance on the intended floor and tape, verify contrast and non-lane marks in the physical ROI, and time on the target computer. |

This refinement does not resolve both-lane visibility from either lane center. The production threshold remains 100, the lookahead remains 1.10 m, and the camera geometry and archived evidence are unchanged.
