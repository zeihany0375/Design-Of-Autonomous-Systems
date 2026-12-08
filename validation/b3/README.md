# B3 obstacle detection validation

B3 starts at `714a785da84868aa21f55e61ef798c1ee582781b`. It adds a ROS-independent detector, timestamped ROS adapter, deterministic fixtures, optional markers, and a reproducible Cyclone DDS bench. The [design and integration handover](../../docs/obstacle-detection.md) describes D25–D44, equations, parameters, observed footprint bounds and the pending production interface. Final obstacle-envelope acceptance remains open.

## Experiment results

| Experiment | Measured findings |
| --- | --- |
| E01 geometry | All sampled clean blocking basic fixtures were BLOCKED, including overlap, partial intrusion and shifted/yawed mounting. The centered and multiple scenes gave 0.900 m and 0.560 m clearance. Tangency was physically blocking but had 0 relevant rays. Estimated surface coordinates with the exact static transform agreed with the independent ray cast within 0.001 mm. In the two-object occlusion fixture, the far object generated five rays in isolation and zero behind the nearer object. |
| E02 size and distance | 232/240 physically blocking front-facing rectangle cases reported BLOCKED after confirmation. All eight misses were 20 mm rectangles with zero sampled hits at 2–4 m. Across five offsets, 20 mm was recovered through 1.5 m, 50 mm through 4 m after confirmation, and 200 mm through 4 m immediately with at least three rays. This envelope covers centered, clean rectangles and tested alignments only. |
| E03 margins and boundary | Margins 0/20/40/60 mm recovered 14/10/12/16 of the 20 physically intersecting cases in each separately positioned sweep. Misses were unsampled intrusions or point tangencies. Centroid-only relevance would miss 52 detected intrusions. The diagonal horizon-corner fixture overlaps the cluster bounding box but has zero measured corridor points and is physically clear. |
| E04 clustering | On seven development scenes, all options confirmed the six blocking cases, with no false CLEAR or false BLOCKED. Fixed 0.02–0.10 m yielded 112/18/7/2/2 excess fragments, versus one fragment for range base 0.03 m and scale 2.0. No merge occurred in the labeled development or held-out clusters. The selected configuration was frozen before the seven held-out scenes. It recovered all five blocking scenes, correctly cleared two, and retained one excess fragment. |
| E05 noise and coverage | All 60 seeded 0–30 mm noise cases kept the correct state in the four tested scenes, although noisy clearance error reached 53.1 mm. Unknown infinity, NaNs, negative infinity, unrecognized max-range values and missing forward sectors prevented CLEAR. A documented max-range no-return opt-in restored CLEAR where the rest of the scan supported it. The side occluder outside the corridor still reduced coverage and produced UNKNOWN. |
| E06 temporal | Strong evidence blocked on its first scan. Two consistent weak scans added one interval, about 100 ms. Three clear scans released BLOCKED after two intervals, about 200 ms. Isolated weak spikes did not immediately block, while repeated spikes could pass confirmation. Timestamp duplicates and reordering did not advance confirmation. Old, future and reset sequences were evaluated separately. |
| E07 calibration and motion | Perturbing only supplied calibration moved samples by up to 142 mm in this test, and 21 of 92 physical-block cases reported CLEAR, including baseline tangencies. The moving-scan cast compared rays at their actual acquisition poses with a first-ray single-pose estimate. It produced three false CLEAR cases out of 42 and up to 116 mm surface displacement or 88 mm clearance error. These results justify evaluating deskewing with validated B4 estimates. |
| E08 communication | Six 31 s runs on WSL2 received and processed all 1,863 scans at approximately 10 Hz. All emitted geometry agreed with the same sequential offline reference. All six pauses emitted source-stamped UNKNOWN and resumed to CLEAR after fresh adequate observations. |

For a centered front-facing rectangle, the approximate angular width is \(2\arctan(w/(2r))\), where \(r\) runs from the sensor to its near surface. Dividing by the angular step estimates support. This estimate omits grid phase, edge shape and occlusion. The size sweep keeps physical width separate from actually intersecting rays. The nominal 40 mm margin remains provisional. Wider margins improve some edge cases and consume more lateral space in a 0.40 m lane. These tests do not establish a physical safety margin.

The cluster grid ranks fewer false CLEAR first, then blocking recall, false BLOCKED, merges and fragment excess. Three strong points balanced immediate coverage and resistance to paired spurious hits. In the support sweep, one through five strong points yielded 47, 41, 37, 31 and 31 immediate detections out of 48. All five choices recovered 47 after repeating the same scan. One or two points could immediately block on the corresponding isolated or adjacent noise pattern. The selected policy delivered UNKNOWN on first sight of those weak patterns. Two confirmations recover persistent weak obstacles sooner than three. One confirmation would immediately accept a transient spike. Three scans for clear release avoid releasing on a short gap at the cost of about 200 ms at 10 Hz. One- and two-scan release respond more quickly, while a five-scan release adds 400 ms. At 0.65 m/s, confirmation and release travel distances are about 65 and 130 mm. These components exclude sensing, transport and control.

Coverage sweeps compared 0.80, 0.95 and 1.00 minimum band coverage and gaps of 0°, 0.81° and 2°. An 0.80 setting with a permitted one-ray gap reported CLEAR with a missing central ray. The strict provisional defaults keep those cases UNKNOWN. All modes can miss a physical obstacle between rays. The runtime uses the unknown no-return convention until verified. `inf` is used solely for the synthetic bench.

## State and clearance accounting

Rows cover basic scenes, the size/alignment and boundary sweeps, held-out clustering scenes, and selected invalid/occluded inputs. Truth UNKNOWN denotes intentionally unobservable input. Truth BLOCKED includes physically present obstacles even where no beam sampled the intruding part. UNKNOWN does not count as correct blocking detection.

| Truth \ output | CLEAR | BLOCKED | UNKNOWN |
| --- | ---: | ---: | ---: |
| CLEAR | 74 | 1 | 0 |
| BLOCKED | 37 | 300 | 0 |
| UNKNOWN | 0 | 0 | 11 |

Blocking recall was 300/337 (89.0%), confirmed-state precision was 300/301 (99.7%), and clear availability was 74/75 (98.7%). All 37 false CLEAR cases in this static matrix had zero sampled relevant returns. The false BLOCKED case is a repeated isolated synthetic spike. The motion and calibration stress results are reported separately. A temporal UNKNOWN can be the appropriate initial state for a sampled weak return. The full temporal CSV includes sequence indices, times, state and distance validity for every evaluated confirmation pair, including skipped duplicate records.

The basic cases with reported clearance had mean absolute/RMS/maximum error of **1.58/3.73/9.93 mm** against continuous truth. Numerical error against the actual sampled point was below 0.001 mm. The boundary sweep had mean absolute/RMS/maximum continuous error of **7.81/11.13/31.87 mm**. Its maximum exceeds the 30 mm target because an off-axis ray may sample a surface farther than the continuous nearest point. Held-out maximum reported-clearance error was 14.92 mm against continuous truth, including seeded 5 mm noise. Error aggregates exclude unavailable distances, which remain visible as misses in classification counts. The per-case tables separately record centroid errors, sampled clearance, physical clearance, support and occlusion indications.

## Bench results

Host was WSL2 x86-64 with ROS 2 Jazzy and Cyclone DDS. The source clock was ROS system time, with stamps assigned immediately before each synthetic scan is published. The ROS source latency excludes real scan acquisition. The callback and processing measurements use a monotonic clock. The independently matched monotonic publish-to-receive proxy is used to check for clock disagreement. There were zero observations with greater than 2 ms disagreement in the measured streams. The six runs use separate scan, detector and geometry processes, plus a separate marker receiver when enabled. Each run has 2 s warm-up, 31 s measured, a 650 ms target pause and a recovery period.

| Mode | Scans in / out | CLEAR / BLOCKED / UNKNOWN | Valid clearance | Worst run core P95 | Worst run callback P95 | Worst run ROS latency P95 / max |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| Debug off | 931 / 931 | 303 / 471 / 157 | 465 | 1.93 ms | 2.87 ms | 4.38 / 4.99 ms |
| Debug on | 932 / 932 | 303 / 471 / 158 | 465 | 1.98 ms | 4.01 ms | 5.55 / 14.80 ms |

Invalid distance includes all UNKNOWN and CLEAR outputs as well as held BLOCKED without a fresh distance. No measured scans were rejected for timestamps, and all 932 measured debug outputs arrived. The maximum in-flight bound was one published scan without a received result. It includes transport and callback and does not measure internal DDS queues. Peak source age at entry was 3.09 ms and per-second latency had no progressive growth. The 520-call offline core run and the grid timing table include mean, median, P95 and maxima or raw timing samples. Core P95 was approximately 0.9 ms offline. Source latency and callback timing exclude confirmation across multiple scans. Results are host-specific and do not establish Raspberry Pi or sensor-to-control timing.

## Verification and recommendation

| Check | Result |
| --- | --- |
| Pre-change and final offline regression | **PASS**. 43 tests before B3 and 71 after B3, including 28 new geometry, range, coverage, seam and temporal tests. Deterministic geometry CSVs reproduced byte-for-byte in a second run. |
| Jazzy build, B3 smoke, B1/B2 communications | **PASS**. Three navigation executables were discovered. B3 smoke verified source TF, geometry, markers, stale state and recovery. B1 and B2 communication assertions passed. The known B1 mock shutdown race recurred during B2 teardown. |
| Clean observable basic geometry, temporal confirmation and sustained benchmark | **PASS** within the stated bounds. |
| Zero false CLEAR and continuous 30 mm accuracy across the full sweep | **FAIL**. Unsampled edge and narrow obstacles, calibration sensitivity and motion distortion limit the envelope. One boundary case exceeded 30 mm absolute continuous clearance error. |
| Physical operating envelope and final sensor-to-control acceptance | **BLOCKED** pending measurement of LD06 response, full footprint, blind regions, mounting, actual transport timing and planner requirements. |

Retain range grouping with 0.03 m base, scale 2.0, 0.18 m cap, strong support of three, two weak confirmations and three clear scans. Use the documented provisional corridor and strict observed-ray coverage. Physical no-return policy, full motion compensation, lane-aware occupancy and control deadlines remain integration decisions. B4 has not started.

## Figures and reproduction

- [Polar and base-frame plots](results/scan_geometry.png) show sampled clusters, projected unknown rays, geometry and physical support.
- [Size envelope, lateral edge sensitivity and clearance error](results/envelope_and_edges.png) retain misses and distinguish centroid, bounding-box and point relevance.
- [Clustering, noise, confusion and coverage](results/robustness.png)
- [Temporal confirmation, calibration and motion](results/timing_and_distortion.png)
- [ROS throughput and freshness](results/ros_performance.png), [per-run timings](results/ros_runs.csv), and [short smoke runs](results/ros_smoke.csv)
- [Configuration and host versions](results/configuration.json), [holdout and development](results/clustering.csv), [parameter timings](results/clustering_timing.csv), and [occluded versus sampled surface truth](results/visibility_truth.csv)

From the repository root:

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation"
export OPENBLAS_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py \
  validation/b2_refinement/lighting/test_lighting.py \
  validation/b2_refinement/performance/test_performance.py
python3 -B validation/b3/run.py

source /opt/ros/jazzy/setup.bash
colcon build --packages-select mct443s_navigation
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 -B validation/b3/ros_run.py /tmp/b3-smoke --smoke
python3 -B validation/b3/ros_run.py /tmp/b3-sustained
cp /tmp/b3-sustained/{ros_runs,ros_windows}.csv validation/b3/results/
cp /tmp/b3-smoke/ros_runs.csv validation/b3/results/ros_smoke.csv
python3 -B validation/b3/figures.py
python3 src/mct443s_navigation/test/ros_smoke.py
python3 validation/b2/ros_smoke.py
```

Interactive inspection uses the B1 mock in a separate shell with the same isolated domain and sourced environment.

```bash
ros2 run mct443s_navigation b1_sensor_mock --ros-args -p lidar_scene:=ahead
ros2 run mct443s_navigation obstacle_detection --ros-args \
  -p scan_topic:=/b1_mock/scan -p base_frame:=b1_mock/base_link \
  -p "no_return:='inf'" -p publish_development:=true \
  -p include_clusters:=true -p publish_debug:=true
ros2 topic echo /b3_dev/obstacle_info
```

Raw bench logs remain in the specified temporary directory. The analyzer can recreate CSVs from them with `--analyze-only`. Figures require Matplotlib. To inspect markers, use an RViz MarkerArray display on `/b3_dev/debug_markers` with fixed frame `b1_mock/base_link`. Production parameters can be overridden through ROS parameters after commissioning. Domain 91 is only for independent testing.
