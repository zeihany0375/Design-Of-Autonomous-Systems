# B5-R1 clock synchronization and concurrent runtime stability

B5-R1 investigates runtime and timing on the independent Jazzy/WSL2 bench. The host-only probe reproduced the clock divergence without any B5 or DDS workload. The investigation also found observer-side output loss under the complete camera workload. The evidence identifies a direct clock contribution to stale inputs and a separate measurement bottleneck. It leaves the underlying WSL clock behavior and the earlier kernel networking lock unresolved.

## Baseline and scope

The starting branch was `feature/perception-estimation` at `41f6004c14f0c2679553722ddcd8e289f943a0d6`. The operational baseline is `e58e2eed6cc6e0791ad4b0e4acffcb75cdaf8434`. B2, B3, M2, their operational ROS adapters and thresholds, the original B5 harness, and archived B5 results are unchanged. The B5-R1 workers reuse the reviewed adapters and fixtures. The complete 162-test pre-change regression passed.

The original S07 raw records for off1, on_retry, off2 and smoke were found in `~/b5_results_backup_20261208_185116`. Recovered S07 and reset records were available under `/tmp/b5-final`, and recovered short-scenario records under `/tmp/b5-recovered`. The interrupted original RViz and debug runs retain only logs. The original `/tmp/b5-corrected` directory and its otherwise unarchived per-message data were unavailable. All historical PASS and FAIL results remain in the [B5 report](../../b5/README.md) and [acceptance matrix](../../b5/ACCEPTANCE.md).

| Decision | Implementation |
| --- | --- |
| D130 | Use the reviewed sensor settings and adapters without changing perception parameters, M2 rules or calibration, history and freshness limits. |
| D131 | Measure paired host and ROS clocks before changing the harness. Observe the source clock against the same monotonic anchor during each workload. |
| D132 | Time the replay schedule, generation, publish calls, observer receipt and result callbacks separately. Record overlaps and use both scheduled and published denominators. |
| D133 | Start with host and transport probes. Add sensors and adapters incrementally, with independent lane and obstacle controls. |
| D134 | Compare the original pacing policy and bounded steady replay in system time with a single namespaced simulation clock. |
| D135 | Drain pending replay events around clock actions. Observe automatic reset, test B4's existing reset service separately, and evaluate fresh-process recovery with stationary calibration. |
| D136 | Gate sustained and graphical work on short headless results. Preserve failed trials with their original counts and exit status. |
| D137 | Provide separate robot-relative and odometry-relative views using actual subsystem publications. |
| D138 | Bound process and network checks, retain partial evidence, and carry unresolved host and integration conditions into review. |

## E01 host and clocks

Ubuntu 24.04.4 LTS, WSL2 kernel 6.18.33.2, Python 3.12.3, ROS 2 Jazzy, Cyclone DDS 0.10.5 and RMW 2.2.4. The start probe found 24 logical CPUs, approximately 6.0 GiB available memory, unused 2 GiB swap, and responsive interface, IPv4 and route inspection. No persistent D-state process was observed at preflight. Local raw host evidence retains interface and route details. Network commands have separate bounded waits and report a child that remains blocked after a kill request.

The 60 s host-only trace sampled Python realtime, ROS system time, Python monotonic and performance-counter time, Linux raw monotonic and boottime. The sampling bracket spans those reads and its midpoint supplies the monotonic reference. Each series is compared after subtracting its initial offset. At the end, Python and ROS system time were **2,025.5 ms ahead** of monotonic elapsed time. The largest positive Python system step was **1,057.8 ms** between samples. Raw monotonic elapsed time differed by **1,732.1 ms** at the end. Performance counter and boottime stayed much closer to monotonic. They share the host timebase and their samples are correlated. The comparison establishes changing elapsed-time relationships on this host. The responsible layer of the host clock stack remains unresolved. [Clock statistics](results/clocks.csv) · [Host probe](results/host_clock.png)

In the B5 recovered S07 records, reanalysis found steps of approximately **849, 924 and 873 ms** and absolute P95 divergence of about **1.57, 1.71 and 1.73 s** in off1/on/off2. The original off1 observer's absolute P95 offset change was about **0.023 ms**. The archived B5 records lack bracket widths and the exact monotonic anchor. The historical replay-publish proxy uses the first wheel publication as a timing reference and cannot reconstruct generation or callback entry. [B5 archive reanalysis](results/b5_archive_reanalysis.csv)

## E02 and E05 replay and clock modes

The instrumented R0 control preserves the B5 scheduling policy of generating up to one overdue event per stream per tick. R2 uses a steady timer and skips an acquisition if it is already more than 80 ms beyond the scheduled publication-ready time. Every skip is counted against scheduled availability and retains the intended source epoch and event index. Events inside the deadline keep their acquisition stamp. Motion and optical data remain in separate workers. The existing 100 ms rolling-scan completion delay remains in both modes. No evidence justified retaining large precomputed camera datasets. The transport-only probe preconstructs a representative payload to isolate message delivery.

The traces record scheduled acquisition, modeled ready time, generation entry/return, publish entry/return, observer arrival, result publication entry/return and result observation. In system time the source clock is the actual ROS system clock. A source age equals monotonic acquisition-to-arrival age plus the anchor residual for that particular sample. In simulated time the residual includes asynchronous clock delivery and quantization. Delivery from publication return can be negative if a subscriber runs before the writer returns. Input delivery, adapter processing and output-observer intervals use different endpoints and overlap. Their individual percentiles cannot be summed.

Mode A retains wall-clock ROS time and a single sample of the realtime-to-monotonic relationship at each trial's start. It is the appropriate mode for evaluating real-time deadlines when the host clocks are verified. Mode B uses a single `/b5_demo/clock` authority with a 5 ms steady timer, consistent `use_sim_time` and a 10 ms delivery staging delay so adapters can receive a relevant clock tick before the sensor message. Sensor acquisition stamps and rates keep their simulated timeline. The replay waits for nonzero ROS time. An expected graph readiness observation checks that the source endpoints and their observers are discovered before acquisition where recorded. Simulated freshness and monotonic execution are reported separately. [Replay timing figure](results/camera_timing.png) · [Clock trial metadata](results/runs.csv)

On the matched R0 trial, B2 source-age P95 was **1,016.37 ms** while monotonic acquisition-to-observer P95 was **19.95 ms**. The host observer recorded a **1,006.6 ms** offset change. Camera scheduling-lateness and generation P95 were 2.70 and 3.16 ms, and camera input delivery P95 was 3.17 ms. Those observations explain the large age residual through clock divergence on that trial. In system R2 the host clocks stayed aligned during that particular window, lane source P95 was **22.69 ms**, and 10 scheduled camera acquisitions were missed. The result therefore shows an isolated successful age measurement and separate scheduling misses. Clock discontinuities remain a separate limitation. Sim R2 limited logical lane P95 to **34.01 ms** (monotonic 36.43 ms), while the estimator lost pose continuity after an interrupted stream and emitted 481 of 750 possible odometry states. [Per-trial measurements](results/measurements.csv)

## E03 transport and E04 workload progression

With preconstructed nominal payloads and no adapters, localhost delivered every scheduled JointState, IMU, LaserScan, Image and CameraInfo message in the short window. The image was 921,600 bytes before metadata. The camera delivery P95 proxy was **2.69 ms** localhost, **3.35 ms** subnet and **8.96 ms** explicit loopback. Subnet lost 3 of 400 IMU messages in the full-payload trial. Explicit loopback skipped 2 of 120 camera events and delivered all 118 published images. All profiles completed the small motion-payload test. The results support built-in `LOCALHOST` discovery on this host, domain 91 and Cyclone DDS. Cross-host transport remains unverified. [Transport measurements](results/measurements.csv)

The W1–W7 runs incrementally enabled motion, estimation, scan replay, B3, camera replay, then B2 and debug. W3–W5 delivered 746–748 VALID states from 750 scheduled wheel epochs. The first full W6 run received 725 odometry states, 724 VALID (96.53%). The estimator actually published 747 states. The W7 debug graph received 735 of 747 published odometry states. In matched system R2, M2 generated all 750 state results but the combined observer received only 731. These counts establish a result observation gap distinct from state production. In sim R2, 481 odometry states were available both at publication and observation, so the observer gap cannot explain that run's continuity failure. The first W2 trial had a trace serialization error during shutdown. The partial counts are preserved with unavailable adapter validity, and a single focused retry verified the correction. [Workload figure](results/workloads.png) · [Resource and exit records](results/resources.csv)

## Hardware and integration scope

The [B5 hardware inventory](../../b5/HANDOVER.md#configuration-inventory-and-camera-characterization) remains authoritative. The official Raspberry Pi Camera Module V2 uses Sony IMX219, 8 MP and nominal manufacturer 62.2° horizontal FOV. The provisional physical processing mode is 640 × 480 at 30 FPS. B5-R1 retains synthetic 640 × 480 at 30 Hz, 60° horizontal FOV and the reviewed calibration and extrinsics. Physical mode calibration, focus, mounting, exposure, driver timing and lighting remain open. Gazebo bridge, cross-host DDS, physical sensor and Raspberry Pi timing require separate qualification.
## Focused observer correction and numerical equivalence

The result observer originally processed camera images, CameraInfo and primary outputs on the same executor. A follow-up moved the two camera input subscriptions into one separate process, keeping the same input observer and adapter subscription counts. In the short system-time split run, all 450 camera, 150 scan and 750 odometry results were published and observed. All 750 states were VALID. B2 source P95 was **20.64 ms** and B4 **5.35 ms**. This resolves the observer loss in that run and qualifies the split configuration for a host clock preflight. The causes of individual misses in the earlier trials remain partly unresolved.

The split simulated-time run observed all 450 camera outputs, 150 scan results and all 520 published odometry results. All 520 state messages were initialization/fallback outputs with no VALID M2 state among the measured epochs. The estimator later reported lost pose continuity. The isolated W2 retry also lost continuity around 14.16 s without camera or LiDAR. The full workload introduced observer loss, and the isolated motion workload reproduced degradation without optical contention. No specific cause of the missed controlled-clock motion intervals has been isolated. Simulated time remains suitable for the demonstrated reset and matched-input logic, with the recorded availability limitations.

The nine-second stationary S01 and moving S02 comparisons used localhost and controlled time. Each compared 270 lane outputs, 90 obstacle outputs and 325 post-calibration odometry outputs across independent and concurrent runs. No corresponding output stamp was missing in these comparisons. All B2 geometry, validity and observation flags, B3 state and clearance fields, and B4 reviewed pose, twist and pose covariance checks agreed at the retained tolerances. B3 instantaneous state also agreed. B4 operating state matched. In stationary S01, **52 twist covariance** comparisons differed at 10⁻⁹, with a maximum element difference of **1.30 × 10⁻⁹**. The source of the covariance difference remains unresolved. The moving S02 supplemental fields agreed. [Matched comparisons](results/equivalence.csv)

## E06 controlled reset

A stationary S01 control established healthy output before the reset cases. The replay stops releasing older acquisitions 0.25 s before the scheduled action, skips deferred old-epoch work, and allows 0.25 s for a jump and TF restoration before releasing new acquisitions. The test uses ±20 s jumps so the sampled old and new stamp intervals are disjoint. The one-second pause holds ROS time, then lets it advance again. The pause's intentional publication gap preserves the acquisition epoch. The explicit case also calls the existing B4 reset service and holds new acquisitions until its acknowledgement. The graph keeps the prescribed pose stationary for the two-second calibration on both sides of the jump.

| Policy | First invalid or history unavailable | Fresh lane / processed scan (elapsed s) | First VALID odometry (elapsed s) | Outcome |
| --- | --- | --- | --- | --- |
| Pause/resume at 5/6 s | 6.013 / 6.014 s | 6.292 / 6.415 | No VALID odometry after resume | **FAIL** full automatic recovery. The acquisition gap triggered the reviewed continuity safeguard. |
| Guarded automatic backward jump at 5.002 s | 5.084 / 5.084 s | 5.290 / 5.415 | 7.275 | **PASS** on stationary S01. Existing callbacks cleared history and recalibrated after the guarded jump. |
| Guarded automatic forward jump at 5.002 s | 5.005 / 5.006 s | 5.290 / 5.415 | 7.275 | **PASS** on stationary S01. Forward behavior includes source-age expiry rather than assuming all adapters have a forward-jump callback. |
| Backward jump plus explicit B4 reset | 5.063 / 5.063 s | 5.308 / 5.418 | 7.274 | **PASS**, service acknowledged at 5.138 s. |
| Coordinated fresh-process epoch | Initialization at 0.036 s | 0.098 / 0.134 | 2.016 | **PASS** after fresh startup and stationary calibration. Separate run with no inherited processes. |

No usable old-epoch lane, scan or odometry output was observed after release in the jump cases. Invalidating messages may retain the old timestamp. B4 resets the local origin or withholds pose until the reviewed continuity policy allows output. The initial reset probes broadcast identical static extrinsics from both replay workers. The harness now assigns one static TF owner, while B4 remains the sole dynamic odom-to-base authority. These results qualify the guarded synthetic sequence. Integrated drivers, in-flight bridge queues and arbitrary resets remain unverified. [Reset events](results/reset.csv) · [Runtime handover](HANDOVER.md)

## E07 sustained qualification and E08 visualization

The corrected system-time split profile met the short headless criteria. The 15 s measured window retained all input and result stamps.

| Short system-time split result | Rate | Retention | Core P95 | Callback P95 | ROS source P95 |
| --- | --- | --- | --- | --- | --- |
| B2 lane | 30 Hz | 100% of camera acquisitions | 4.43 ms | 6.64 ms | 20.64 ms |
| B3 obstacle | 10 Hz | 100% of scans | 2.11 ms | 3.15 ms | 106.20 ms, including 100 ms modeled scan completion |
| B4 M2 | 50 Hz | 100% VALID | 0.53 ms | 1.38 ms | 5.35 ms |

The original gates remain B2 ≥95% retention and 33.3 ms core and source P95, B3 10 ms core P95, and B4 2/5/30 ms core/callback/source P95, approximately 50 Hz and ≥99% valid retention. UNKNOWN was the expected B3 result for the nominal S07 scene with unverified no-return semantics.

The 15 s host postflight had 0.049 ms absolute P95 divergence and responsive network checks. The additional **60 s system-time qualification** again failed. Realtime finished **1,981.91 ms ahead** of monotonic, including a **1,016.06 ms** step. That result blocks the three system-time sustained runs despite the passing short profile. The simulation split trial also missed the logical validity gate. Its workers exited cleanly, and its post-run sample saw one transient D-state `bash` with wait channel recorded as `0`. Bounded preflight and the host samples that followed found no persistent blocked task or recurring networking lock. The transient observation does not connect it to the original `rtnl_lock`/`rtnl_dumpit` incident.

**BLOCKED** for E07, matched sustained debug overhead, and live RViz verification. The incremental W7 debug profile provides short-run evidence only. The two [robot-relative](rviz/base.rviz) and [odometry-relative](rviz/odom.rviz) presets are ready for the appropriate TF conditions. The robot-relative preset uses the actual B2 overlay and B3 markers without an odometry transform dependency. The odometry preset separates the estimated and reference paths and needs the B4 dynamic transform. The archived [B5 actual-output visualizations](../../b5/README.md#process-graph-and-visualization) remain available. [Output windows](results/output_windows.csv) · [Host checks](results/host.csv)

The repeated localhost probe found the complete expected graph 101 ms after monitor startup and about 2.92 s before acquisition. It retained every image/CameraInfo pair and lost 2 of 400 IMU samples, so reliable independent transport was demonstrated for the first short run, with a small loss on repeat. In the matched no-jump simulation run the clock publisher's 5.12 ms P95 cadence and real-time factor 1.000 describe clock publication. The worker report keeps ROS freshness, elapsed execution and block/skipped-event counts separately. [Connection and clock metadata](results/runs.csv)

The single-static-owner backward rerun retained guarded recovery. It cleared history at 5.215 s, observed fresh lane and scan results at 5.375 and 5.414 s, and returned VALID odometry at 7.694 s. No accepted old-epoch result was observed after release. [Reset timeline](results/reset.csv)

## Acceptance and B6 recommendation

| Result | Status |
| --- | --- |
| Regression, reviewed settings, isolated Jazzy build | **PASS**. 162 existing and 17 focused tests passed. New tests cover clock math, saved source epochs, deadline accounting, guarded resets, process supervision and frozen configuration. Short cross-process communication checks passed. |
| Timing attribution and observer separation | **PARTIAL**. Independent clock steps explain the severe source-age residual, and the split observer removed measured output loss in the qualifying short system-time run. The underlying WSL clock behavior and remaining simulated-time motion interruptions are unresolved. |
| DDS | **PASS** for the initial short localhost payload delivery and short graph startup. **FAIL** for lossless repeatability across all short profiles. Cross-host reliability remains unverified. |
| Equivalence | **PASS** for all previously reviewed fields on the stationary and moving checks. **FAIL** the additional S01 twist covariance comparison at the 10⁻⁹ tolerance. |
| Clock reset | **PASS** for guarded automatic jumps, explicit-reset and fresh-process recovery on stationary fixtures. **FAIL** for automatic restoration of full odometry after the pause-induced acquisition gap. |
| Sustained headless, matched debug overhead, and RViz | **BLOCKED** on this host under the short-run and clock qualification gates. |

**B6 recommendation B — proceed conditionally on an alternative verified host.** Repeat the 60 s host clock qualification and full S07 series with separate optical/result observers. Before relying on integrated timing, repeat steady simulation motion and pause/clock-reset checks with Member A's actual bridge and agreed TF authority. B5-R1 ends at the runtime handover. [B6 runtime supplement](HANDOVER.md)

Full B5-R1 worker traces, host records and logs were retained locally in the ignored `validation/raw/b5-r1/runtime-stability.tar.gz`. The committed directory contains sampled observations, summary tables and reproducible figures.

## Reproduction

Run from the repository root on Jazzy with the checked-out fixture and test dependencies. Use a fresh output directory. The probes and workloads share domain 91 and should run serially. Commands use process-local DDS settings. Preserve any incomplete raw directory.

```bash
source /opt/ros/jazzy/setup.bash
r1="$(mktemp -d /tmp/mct443s-b5-r1.XXXXXX)"
study=validation/b5_refinement/runtime_stability
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$PWD:$PWD/src/mct443s_navigation:$PWD/validation/b3_refinement/deskew:$PWD/validation/b4_refinement/motion_history:$PWD/validation/b4_refinement/nominal_accuracy:$PWD/validation/b4_refinement/reliability"
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export MPLCONFIGDIR="$r1/matplotlib"

timeout -k 5s 95s /usr/bin/python3 -B "$study/preflight.py" "$r1/preflight"
timeout -s INT -k 10s 150s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/transport" --group transport
timeout -s INT -k 10s 360s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/incremental" --group incremental --mode sim --transport localhost
timeout -s INT -k 10s 120s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/clock" --group clock --transport localhost
timeout -s INT -k 10s 170s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/reset" --group reset --transport localhost
timeout -s INT -k 10s 190s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/equivalence" --group equivalence --mode sim --transport localhost
timeout -s INT -k 9s 43s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/corrections/system-split" --mode system --transport localhost --split-observer
timeout -s INT -k 9s 43s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/corrections/sim-split" --mode sim --transport localhost --split-observer
timeout -s INT -k 8s 30s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/corrections/local-discovery" --transport localhost --profile payload --length 8 --payload
timeout -s INT -k 8s 38s /usr/bin/python3 -B "$study/workload_runner.py" "$r1/reset/backward-single-tf" --transport localhost --mode sim --scenario S01 --length 14 --reset backward
timeout -k 5s 35s /usr/bin/python3 -B "$study/preflight.py" "$r1/postflight" --seconds 15
timeout -k 5s 95s /usr/bin/python3 -B "$study/preflight.py" "$r1/qualification" --seconds 60

/usr/bin/python3 -B "$study/timing_analysis.py" "$r1" "$r1/export"
# Add --archive LABEL DIRECTORY for an available original or recovered B5 benchmark archive.
/usr/bin/python3 -B "$study/plots.py" "$r1" "$r1/export"
```

On a verified headless profile, `--group sustained` runs fresh 65 s acquisitions with four seconds of warm-up and at least 60 measured seconds. It stops after two consecutive nonqualifying trials and requires three qualifying debug-off runs before the matched debug-on run. Simulation-time and system-time evidence have different acceptance meanings. Run the startup and TF checks before attempting short `--scenario S04 --length 12 --viewer base` and then `--viewer odom` trials with the verified transport and clock mode. Use a slightly longer outer timeout for full sustained runs, such as `timeout -s INT -k 10s 355s`.

```bash
colcon --log-base "$r1/build-log" build --base-paths src/mct443s_navigation \
  --build-base "$r1/build" --install-base "$r1/install" --packages-select mct443s_navigation
timeout -k 5s 100s /usr/bin/python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/{static/test_static,deskew/test_deskew}.py \
  validation/b4_refinement/{nominal_accuracy/test_refinement,reliability/test_reliability,motion_history/test_history_study}.py \
  validation/b5/test_b5.py "$study/test_runtime_stability.py"
```

The exact report revision is the published [feature branch](https://github.com/zeihany0375/Design-Of-Autonomous-Systems/tree/feature/perception-estimation) at delivery. Use `git log -1 --format=%H -- validation/b5_refinement/runtime_stability` in the synchronized checkout.
