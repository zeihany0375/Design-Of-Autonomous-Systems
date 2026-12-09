# B2-R3 ROS 2 lane latency and throughput

## Benchmark scope

The benchmark starts from `508f3f6370749ec07bbc8991a86fc77b55555999`. It retains threshold 100, lookahead 1.10 m, calibrated B1 camera geometry, the B2 ROI and geometry gates, and the 0.25 s stale-input policy. Threshold 40 is an explicit profile override. Geometry uses the existing development JSON transport. The benchmark leaves the production interface proposal and default queue depths intact.

| Decision | Rationale and implementation |
| --- | --- |
| D20 | Profile the existing callback before changing performance behavior. Trace hooks only collect records when the offline benchmark supplies a callback. |
| D21 | Latency measures how long one observation takes to reach the consumer. Throughput measures how many observations per second arrive. A pipeline can sustain an input frequency even when some individual observations take longer than one frame period. |
| D22 | Compare debug with an active image receiver, without a receiver, and disabled. Split contour evidence collection, overlay rendering, debug conversion, and debug publish duration so the debug costs are visible. |
| D23 | Match outputs to actual camera stamps, count misses and stale rejects, and inspect age over time. The stopwatch pause and subsequent resumed frames check whether stale geometry is invalidated and fresh geometry is accepted. |
| D24 | Verify exact source IDs and frame IDs against published data, check ordered geometry against independent analytic truth, and compare each output with the uninstrumented offline detector for the same inputs. |

## Workload and processes

The benchmark launches a camera publisher, the current lane node, and a geometry-only subscriber in separate processes. Debug profile A adds a fourth process that receives debug images without rendering them to a GUI. The camera role reuses B1's camera message construction and static optical transform. It publishes prebuilt 640 × 480 BGR images and matching CameraInfo with identical stamps. Six successive equal-time slots replay centered single lane, two lanes, low light, uneven light, dark clutter with tape, and seeded noise. There is no rolling sensor exposure, camera driver, Gazebo bridge, controller, or RViz processing in this bench.

Each run warms up for 3 s after the camera discovers both input subscriptions. It then measures a 31 s monotonic-clock window. The camera pauses for a nominal 650 ms after the window and resumes with centered tape for 1 s. The 30 Hz debug-active, debug-idle, debug-off and threshold-40 profiles repeat three times in interleaved order. The 10 and 20 Hz profiles and a trace-disabled 30 Hz control each run once. These frequencies are timer settings. Actual rates are calculated from the observed spans between published or received stamps on the monotonic clock.

The same independent Cyclone DDS domain 91 and SUBNET discovery apply to all nodes. Sensor, geometry and debug topics are the existing mock/development topics and a benchmark-only debug topic. Running this bench alongside production or a second test on the same domain will invalidate the isolation. No global middleware configuration is changed.

## Timing and accounting

- The camera assigns ROS system time immediately before publishing each synthetic pair. The source stamp represents the synthetic acquisition/publication event. It is not a hardware capture timestamp. The geometry subscriber takes its ROS time on callback entry before JSON decoding. Source-to-geometry latency is computed entirely in ROS system time.
- Hooks immediately before synchronization log Python callback entry for image and CameraInfo. The interval from the first input arriving to detector callback entry includes waiting for its partner and synchronous dispatch. Measuring from the later callback separately estimates dispatch. These events do not expose kernel or DDS packet timestamps.
- Conversion and message checks, source-time TF lookup, calibration preparation, lane processing, geometry serialization and publish, overlay rendering, debug conversion, and debug publish calls use the monotonic clock. An in-memory append per event avoids per-frame disk I/O. Publish-call duration includes local middleware work. Arrival-minus-publish intervals also include message delivery and executor scheduling. Those components cannot be independently decomposed with this trace.
- A **monotonic proxy** measures image publish-call entry to subscriber callback entry on this one host. It excludes the short gap between the ROS stamp and image publish entry. The source-age proxy at processing start uses the same monotonic anchor. These proxies are computed separately from ROS latency. Nearby frame intervals on the two clocks are compared to flag host-clock discontinuities. No ROS timestamp is subtracted from a monotonic timestamp.
- Measured output counts are unique camera source stamps, including valid and invalid geometry. Stale watchdog notifications reuse the last source stamp and are tracked separately. The exact-pair start count, core completion count, missing image/CameraInfo callbacks, unmatched pairs, and stale-input rejects are tracked independently. The trace-disabled control has no internal counts.
- The pending-pair estimate counts complete input pairs delivered to the Python callbacks before detector entry. The number published but not yet begun is an upper bound that includes messages still in transport and any lost messages. Neither is a measurement of the middleware's internal queue depth.
- Approximate CPU percentage uses whole-process CPU seconds divided by session wall time, with discovery, startup and pause included. Percentages are relative to one CPU. Serialization, transport and process startup are not inferred from percentages alone.

## Reproduction

Run from the repository root on a host with Jazzy and `rmw_cyclonedds_cpp` available. Make domain 91 available for this bench.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py \
  validation/b2_refinement/lighting/test_lighting.py \
  validation/b2_refinement/performance/test_performance.py

source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 -B validation/b2_refinement/performance/run.py --out /tmp/lane-performance
python3 -B validation/b2_refinement/performance/analyze.py --raw /tmp/lane-performance

colcon build --packages-select mct443s_navigation
source install/local_setup.bash
python3 src/mct443s_navigation/test/ros_smoke.py
python3 validation/b2/ros_smoke.py
```

The full run takes about nine minutes. `--only debug_active` runs one profile. The raw process logs stay under the specified temporary output directory. The analysis script accepts `--out` to keep regenerated results separate. For regression smoke tests, use the installed workspace build. The performance launcher imports the checkout so it measures the instrumented code under review. For production integration, agree middleware and domain settings with the rest of the team.

## Evidence

- [Per-run rates, retention, clock checks, pause recovery, and latency distributions](results/runs.csv)
- [Stage statistics](results/stages.csv), [stage statistics per run](results/stages_by_run.csv), and [timing by scene](results/scene_timing.csv)
- [Per-second freshness](results/time_windows.csv), [geometry accuracy](results/geometry.csv), and [offline contour workload on the same inputs](results/workload.csv)
- [Pipeline breakdown](results/pipeline_breakdown.png), [latency and throughput](results/latency_and_throughput.png), and [freshness](results/freshness.png)
- [Clock comparison and pause checks](results/clock_and_pause.png)

## Results

The host was WSL2 x86-64 on an Intel Core i7-14650HX with 24 logical CPUs visible. The workspace uses ROS 2 Jazzy. Python, OpenCV, NumPy, and thread settings are in [environment.txt](results/environment.txt). Measurements come from independent bench processes. They do not establish Raspberry Pi performance.

| Profile | 31 s runs | Published / geometry received | Valid / invalid | Actual input → output rate (Hz) | Core P95 (ms) | Callback P95 (ms) | ROS latency mean / median / P95 / max (ms) |
| --- | ---: | ---: | ---: | --- | ---: | ---: | --- |
| 30 Hz, debug active | 3 | 2724 / 2724 | 2270 / 454 | 28.98–30.00 → 28.98–30.00 | 9.14 | 13.50 | 9.53 / 10.08 / 14.72 / 17.56 |
| 30 Hz, debug idle | 3 | 2704 / 2704 | 2238 / 466 | 29.02–29.09 → 29.02–29.09 | 9.78 | 13.66 | 10.59 / 10.27 / 15.08 / 24.62 |
| 30 Hz, debug off | 3 | 2731 / 2731 | 2295 / 436 | 29.04–30.00 → 29.04–30.00 | 10.30 | 11.86 | 10.17 / 10.08 / 15.34 / 21.39 |
| 30 Hz, threshold 40 and debug off | 3 | 2703 / 2703 | 2703 / 0 | 29.05–29.07 → 29.05–29.07 | 6.67 | 8.86 | 10.99 / 11.58 / 14.22 / 26.36 |
| 10 Hz, debug off | 1 | 301 / 301 | 249 / 52 | 10.00 → 10.00 | 11.64 | 13.29 | 11.42 / 10.99 / 17.05 / 18.43 |
| 20 Hz, debug off | 1 | 601 / 601 | 498 / 103 | 19.37 → 19.37 | 10.24 | 11.87 | 10.89 / 10.63 / 15.71 / 18.08 |
| 30 Hz, trace disabled | 1 | 900 / 900 | 744 / 156 | 29.05 → 29.05 | — | — | 10.86 / 10.36 / 15.74 / 18.74 |

Latency statistics are pooled by profile. Invalid geometry from a processed low-light image counts as a timely output. One invalid timestamp rejection counts as an output but did not reach the core or emit a debug image. The debug-active raw mean includes host clock anomalies. Its monotonic proxy mean was 10.25 ms and P95 was 14.69 ms. Restricting ROS latency to samples agreeing with the monotonic proxy to within 2 ms gives 10.28 ms mean and 14.72 ms P95. All raw samples remain included in the main table and per-run records.

### E01 — Pipeline timing

In the baseline 30 Hz debug-off runs, core detection was the largest measured operation. Image publication and delivery to the Python callback were the next sizable contribution. TF and waiting for CameraInfo were small in this workload.

| Stage, debug off at 30 Hz | Median (ms) | P95 (ms) |
| --- | ---: | ---: |
| Image publish call | 1.40 | 1.77 |
| Image publish entry to image callback | 2.57 | 4.43 |
| CameraInfo publish entry proxy to info callback | 1.42 | 3.26 |
| First input callback to synchronized detector entry | 0.31 | 0.64 |
| Later input callback to detector entry | 0.02 | 0.03 |
| Image conversion and input validation | 0.37 | 1.02 |
| Source-time TF lookup | 0.12 | 0.21 |
| Camera calibration preparation | 0.74 | 0.99 |
| Core detection | 4.49 | 10.30 |
| Geometry serialization and publish call | 0.24 | 0.35 |
| Geometry publish entry to subscriber callback | 0.71 | 1.00 |

The publish-call intervals overlap their corresponding delivery intervals, and percentiles from different stages do not add to end-to-end P95. The trace-disabled control delivered a 15.74 ms P95, compared with 15.34 ms across the traced debug-off runs. This one control run does not resolve sub-millisecond trace overhead, but it shows no large increase from tracing.

The earlier B2 smoke test measured a 46.80 ms P95. Repeating that smoke test in this investigation measured 44.01 ms. The smoke subscriber handles image, calibration, geometry and debug callbacks together, whereas the sustained benchmark keeps the geometry observer separate from the debug observer. The fixture mix and sampling window also differ. The sustained benchmark shows that a dedicated geometry subscriber can receive results with a lower P95. It does not isolate the earlier delay to one cause.

### E02 — Debug

Debug-active callback P95 was 13.50 ms, debug idle was 13.66 ms, and debug off was 11.86 ms. Overlay P95 was 0.98 ms with an active receiver and 1.22 ms without one. Conversion to an image message added 1.35 and 1.45 ms P95, respectively. Debug publish-call P95 was 1.70 ms subscribed versus 0.85 ms idle. With debug active, the separate debug subscriber received all 2,723 rendered frames, about 29.28 Hz across the configured 93 measured seconds, at a 19.22 ms monotonic publish-entry-to-debug P95.

The node publishes geometry before it renders the overlay. Debug increased callback work and detector CPU usage (about 41–43% of one CPU with debug versus 33–37% without it), while geometry latency ranges overlapped. Every admitted frame agreed with the debug-independent offline geometry and validity to within 1e-12 in numeric fields. The benchmark gives no reason to change queue sizes or add subscriber-aware rendering to production. Use the existing debug switch during routine control trials to avoid rendering and debug traffic when they are unnecessary.

### E03 and E04 — Retention, freshness and pause recovery

All 12,664 published measured stamps produced one geometry result. The traced runs had no missing image or CameraInfo callbacks and no unmatched pairs. Every normal 30 Hz profile exceeded the proposed 95% processed-frame retention target. The lowest retention was 897/898 (99.89%) in one debug-active run. Host wall-clock corrections contributed to actual camera rates slightly below the timer settings in several runs. Output kept pace with the actual input.

Across traced runs, both pending estimates peaked at one frame. Peak estimated age at detector entry was 8.40 ms. The per-second curves vary by scene without progressive growth. No sustained overload appeared under the specified workload, so no stress-driven queue policy change was evaluated.

Fourteen of 15 deliberate pauses emitted a stale message with the last measured source stamp. On those runs it arrived at 256–291 ms ROS source age. In the remaining pause, monotonic time advanced 1,017 ms between camera frames while ROS time advanced only 33 ms. That run did not exercise a 250 ms ROS-time pause. Another run observed a newly published frame with a ROS timestamp about 1,049 ms ahead of the subscriber clock after a wall-clock step. The detector rejected it as specified. The monotonic proxy for delivery was 5.69 ms. The report preserves the raw negative ROS-latency value and the corresponding invalid output. All runs returned fresh valid geometry after resuming, in 5.77–13.37 ms from the first resumed publish entry. Normal ROS-time freshness passed. The wall-clock-reset case is a host timing limitation to monitor during integration.

### E05 — Threshold workload

The threshold-40 runs used the same camera scenes, lookahead, disabled debug and all original geometry gates. On the dim scene, threshold 100 marked 100% of the ROI and produced one large rejected contour, while threshold 40 marked 1.32% and produced two fitted stripes. Scene-specific core P95 fell from 11.32–11.65 ms to 4.66–4.91 ms in the dim slot, and a lane was recovered. The clean two-lane scene kept the same three fitted stripes and all other scenes kept their lane counts. Across the mixed stream the threshold-40 callback P95 was lower, while aggregate ROS latency P95 changed from 15.34 to 14.22 ms. This does not establish an end-to-end causal timing gain under different host scheduling.

All reported lanes met the original 0.03 m boundary and center and 3° heading criteria, with no false positives. Maximum errors were 5.90 mm boundary, 2.95 mm center, and 0.086° heading. The admitted frames preserved geometry with debug on or off. Threshold 40 remains an experimental override pending physical lighting review.

## Verification and recommendation

| Check | Result |
| --- | --- |
| Offline regression and focused benchmark tests | **PASS.** 43 tests, including the previous 39. Added checks cover stamp joins, stale notification accounting, timing and backlog calculations, and geometry comparison. |
| Jazzy navigation build and installed B1/B2 smoke | **PASS.** Both cross-process functional tests passed. The B1 mock showed its previously documented shutdown race during the B2 smoke teardown. |
| Sustained rate, retention, core timing and E2E P95 | **PASS** on the independent WSL2 workload. Output kept pace with input, retention exceeded 95%, and bench P95 remained below 33.3 ms for traced core and end-to-end. The B2 smoke observer still exceeded 33.3 ms at P95. |
| Source semantics and normal-clock pause recovery | **PASS.** Stamps and frames were checked against the publishers. One raw pause check did not trigger during a host-clock discontinuity. One future-stamped frame was rejected. |
| Raspberry Pi, camera bridge and sensor-to-control latency | **BLOCKED** pending target hardware, bridge, and controller integration. End-to-end latency to the geometry subscriber does not include controller or actuator work. |

**Retain the existing production pipeline, threshold 100 and 1.10 m lookahead.** Use debug off during ordinary control timing checks and enable it for inspection. No queue, middleware, calibration-caching or threading change is justified by these measurements. Coordinate the sensor-to-control deadline, clock synchronization, actual bridge workload and target hardware timing with simulation and control before adopting any configuration change.
