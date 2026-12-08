# B5 concurrent perception and state-estimation validation

B5 runs the reviewed lane detector, obstacle detector and M2 estimator as independent ROS 2 processes against one prescribed synthetic scenario. The archived concurrent runs verify that all three can operate together. Synthetic geometry, timing and numerical results support integration review. The camera selection is confirmed, and physical calibration and integrated acceptance remain open.

## Baseline and recovery

- Branch `feature/perception-estimation` began at `e58e2eed6cc6e0791ad4b0e4acffcb75cdaf8434`. Changes are scoped to B5 validation and its documentation. B2, B3 and B4 source, URDF, planning, control and simulation are identical to the starting tree. The complete 149-test baseline passed after recovery.
- The working B5 tree matched `b5_backup_20261208_185110` before edits. The separate experimental backup `b5_results_backup_20261208_185116` retained raw records for S07 `off1`, `on_retry`, `off2`, plus a smoke run. The checked-in [original evidence](results/) retains those completed trials and the earlier S01–S06 summaries and figures. Preserve the backups for raw, per-message reanalysis.
- The original `on` attempt and interrupted `rviz` attempt contain logs without completed worker/metric records and are invalid as benchmarks. The original `/tmp/b5-corrected/rviz/` directory was absent after restart. The backup RViz log shows OpenGL initialization and a `std::system_error` during shutdown. Optical replay recorded DDS UDP send failures while RViz was running. The reported WSL `rtnl_lock`/`rtnl_dumpit` incident lacks a matching stack trace in the accessible prior-boot journal. The retained evidence does not establish the cause of the kernel lock.
- Bounded interface, route and DNS checks passed after restart, and Jazzy/Cyclone DDS carried all five inputs in short end-to-end trials. The first post-restart S07 subnet trial timed out with DDS send failures across workers while no RViz process was running. A later interface check showed a changed host IPv4 address. The address change and send failures establish transport instability. Their causal ordering and the link to the earlier kernel lock remain unverified.
- The recovery host used Ubuntu 24.04.4, the WSL2 kernel 6.18.33.2, ROS 2 Jazzy, Cyclone DDS 0.10.5, RMW 2.2.4 and RViz 14.1.22.
- The launcher uses one monotonic deadline per trial and sends SIGINT to all live processes before bounded forced termination. A trial requires an empty destination and a deadline or worker failure leaves raw evidence without a completion record. The outer commands add an independent timeout.

## Approved decisions and checkpoints

| Decision | Implementation and rationale |
| --- | --- |
| D122 | Freeze B2, B3 and M2 defaults. Reuse the actual ROS adapters and compare the generated configuration against the reviewed source. |
| D123 | Generate camera, LiDAR, wheel and IMU measurements from one independently prescribed world and reference trajectory. |
| D124 | Run the three subsystem adapters, two replay workers and output monitor in separate processes on domain 91. Use prefixed development topics and frames. |
| D125 | Render lane and LiDAR evidence from the reviewed debug publications. Visualize odometry and independent reference data with RViz and offline figures. |
| D126 | Ship a bounded process launcher, scenario suite, manifest generator and figure exporter with exact commands. |
| D127 | Preserve historical failures and distinguish transport loss, output validity, numerical mismatch and blocked verification. |
| D128 | Inventory actual development interfaces and prepare a review checklist for Member A, planning and control, and physical characterization. |
| D129 | Reserve Gazebo integration, shared-interface adoption and system acceptance for later stages. |

| Checkpoint | Status |
| --- | --- |
| B5-A consolidation | PASS for baseline tests, configuration and evidence inventory. |
| B5-B synchronized fixtures | PASS for shared motion, sensor schedules and stationarity/straight/two-lane cases. |
| B5-C visualization | PASS for offline figures and publication-based views. See live RViz verification below. |
| B5-D concurrent verification | PASS for concurrent operation. Timing, validity and interruption outcomes are reported individually below. |
| B5-E integration handover | PASS for handover delivery. Gazebo, shared contracts and physical acceptance require their respective reviews. |

## Frozen configuration and replay

The [manifest](config/hardware_and_baseline.json) and [handover](HANDOVER.md) record exact defaults and provenance. B2 retains fixed inverse threshold 100, disabled morphological opening and closing, contour projection and lane pairing, 0.40 m centre-to-centre lane width and 1.10 m lookahead. B3 retains single-pose scan processing, measured-point corridor intersection, range-dependent clustering, strict coverage, temporal confirmation, and UNKNOWN for unverified no-return. M2 retains encoder translation with calibrated, trapezoid-integrated gyro heading, stationary bias update, exact arc integration, axle-to-base transformation, covariance and validity rules.

Two replay processes instantiate the same deterministic world, epoch and seed. An independent level axle path defines wheel angles and base pose. Camera tape is projected through the synthetic optical transform. The LiDAR fixture casts rolling rays against circular cross sections of the same world. IMU output includes three-axis angular rate and specific force, gravity, lever arm, bias and seeded noise. Orientation is unavailable. The acceleration and lane-shift functions have smooth onset and release. S04 obstacles are fixture assumptions, with circular diameter 0.16 m. S02 stops at 10 m. The rendered tape uses a local longitudinal segment around the robot and does not model a physical end-of-tape boundary. S04 motion is prescribed directly and never consumes obstacle or lane predictions.

Camera/CameraInfo acquisition stamps match exactly. The 30, 10, 50 and 100 Hz acquisition schedules share a source epoch and use integer nanoseconds. They retain different asynchronous acquisition phases. The default replay uses ROS system time for source stamps and monotonic time for pacing, callback timing and receive timing. Rolling scan publication is delayed by 100 ms to represent scan completion. The timestamp remains the first ray. Monitor arrival includes transport and executor scheduling. RViz rendering time is a separate quantity.

| Scenario | Purpose and observation |
| --- | --- |
| S01 | Stationary startup with a centered lane and a frontal obstacle. Observe gyro calibration, first odometry and TF. Repeat each adapter independently for matched numerical checks. |
| S02 | Smooth acceleration to 0.50 m/s, straight single-lane travel and deceleration. Compare reported displacement against a 10 m reference. |
| S03 | Stationary base offset −0.075 m and heading +0.08 rad. Lookahead is ahead of the offset crossing, so the tape-centre intercept at 1.10 m is slightly right and the lane heading is negative in the body frame. |
| S04 | Two lanes with obstacle centers at (4, 0) m and (8, 0.4) m. Right-to-left-to-right prescribed motion. Expect partial lane visibility and occasional two-candidate output. |
| S05 | Strong and weak evidence, temporal confirmation and release. The separate `--known-free` fixture gives synthetic positive infinity an explicit free-ray meaning. |
| S06 | Separate camera, scan, IMU and encoder gaps, a combined camera/scan gap, and a camera TF gap. Monitor interruptions by arrival time so notifications carrying prior stamps remain visible. |
| S07 | 65 s paced straight workload. Exclude four warm-up seconds, leaving 61 measured seconds. |

## Process graph and visualization

The main graph has one replay process for camera and scan, one for wheel and IMU, one per frozen adapter and a monitor. Input and output types, units, stale semantics and QoS are in the [development interface inventory](HANDOVER.md#implemented-development-interfaces). The adapter argument wiring subscribes to sensor topics and TF only. Reference path publication is confined to the monitor and uses independent fixture positions. It creates no TF. The estimated odom-to-base transform comes only from B4. Sensor TF comes from replay.

RViz uses `b5_demo/odom` as its fixed frame, a footprint instead of a mesh model, LaserScan, published lane debug image, published obstacle markers, TF, estimated odometry and estimated/reference paths. The [shared world figure](results/shared_world.png) uses actual lane and obstacle core calls on rendered fixtures. The [S04 replay](results/replay_S04.png) and [S06 replay](results/replay_S06.png) use captured ROS lane, obstacle, odometry and diagnostic outputs. Reference traces are independently generated. Paths and qualitative figures are supplemental to the CSV evidence.

## Concurrent and numerical results

All five input streams reached the three adapters and monitor in the recovered short suite. S01 transitioned from initialization to calibrated VALID at about 2.04 s. S02's original estimated endpoint was 9.99955 m against 10.00000 m. S03's recovered median center offset and heading were about −14.7 mm and −0.081 rad with both observed flags set. In the archived S04, 800/840 frames had at least one valid lane and 28 saw two candidates. B3 reported 85 BLOCKED and 195 UNKNOWN, and all 1,399 emitted odometry stamps were retained by the observer in the recovered S04. A synthetic footprint-to-obstacle calculation along the prescribed trajectory gave 0.205 m minimum separation for each S04 obstacle. This clearance describes the fixture geometry.

The original S01 isolated-versus-concurrent comparison matched 180/180 lane outputs, 60/60 obstacle outputs and 175/175 post-calibration odometry outputs. The recovered comparison matched 178/178 overlapping lane outputs with two missing concurrent camera stamps and 175/175 post-calibration odometry outputs. For B3, 57/60 agreed. At 5.7, 5.8 and 5.9 s, the independent run marked the scan timestamp invalid and returned UNKNOWN while the joint run returned BLOCKED from the strong return. The comparisons join by relative acquisition stamp, compare B2/B3 values at absolute tolerance 10⁻⁹ and B4 pose/twist at 10⁻⁶ with pose covariance at 10⁻⁹. B4 uses epochs from 2.5 s onward. This stationary comparison checks matched geometry and pose. Equivalence across moving transitions or changed temporal validity remains open. [Original S01 comparison](results/equivalence.csv) · [Recovered S01 comparison](results/recovered/equivalence.csv)

In S06, the camera and scan watchdogs reused the last source stamp and marked the results invalid or UNKNOWN, approximately 299 ms and 345 ms after acquisition. The IMU gap degraded the estimator to wheel fallback and VALID resumed at about 7.23 s. The encoder gap produced stale-encoder INVALID at about 8.12 s. No fresh full odometry was emitted once translation continuity was lost, even after the encoder stream resumed. Reset is required under the reviewed continuity policy. The missing camera TF invalidated 21 outputs. Valid lane geometry resumed after TF returned. The combined optical gap did not make wheel/IMU inputs disappear. [Interruption reasons and timing](results/recovered/interruption_events.csv)

The S01 clock variant uses one namespaced ROS clock to step backward four seconds at six seconds of steady replay. It republishes static TF at 6.15 s. B3 published UNKNOWN explicitly for the clock reset at 6.09 s and returned to BLOCKED at 6.11 s. B4 cleared its valid history and re-entered INITIALIZING at 6.09 s, then reported lost continuity at about 6.16 s and did not recover nominal operation in the recorded run. Camera freshness had already degraded and no clean lane reset/recovery was observed. **FAIL** for full graph reset recovery. The recorded clock and arrival samples describe this one DDS transport workload. [Clock reset observations](results/recovered/clock_reset.csv)

## Sustained performance

The original subnet archive includes two debug-off trials and one debug-on trial, each with 61 measured seconds. Inputs were scheduled at nominal camera 30 Hz, scan 10 Hz, wheels 50 Hz and IMU 100 Hz. Rates, actual inter-publication spacing, time windows, receipt counts, validity, match retention, core/callback duration, sync wait and in-flight bounds are retained in the CSVs. ROS source latency is arrival stamp minus source stamp on the common ROS clock. The monotonic publish-return-to-arrival interval captures delivery and observer scheduling. This proxy can overlap the DDS publish call. Rolling-scan source age includes the artificial 100 ms scan completion delay. CPU seconds include warm-up and the drain period. Process RSS is a per-process peak, so a sum of peaks is an upper envelope and includes shared pages.

| Original profile | Lane / scan / odom output Hz | B2 core / source P95 (ms) | B3 core P95 (ms) | B4 core / callback / source P95 (ms) | B4 valid retention |
| --- | --- | --- | --- | --- | --- |
| Debug off 1 | 30 / 10 / 50 | 4.02 / 31.00 | 2.05 | 0.56 / 1.39 / 5.21 | 100.00% |
| Debug on | 30 / 10 / 39.75 | 3.60 / 2,039.32 | 3.33 | 1.08 / 1.68 / 6.34 | 79.18% |
| Debug off 2 | 30 / 10 / 50 | 4.36 / 40.04 | 2.00 | 0.56 / 1.35 / 6.14 | 100.00% |

B2 passed the original 95% retention and 33.3 ms core gates. Source P95 passed in one debug-off trial and failed in the other and in debug-on. B3 passed the 10 ms core comparison gate. The nominal S07 scan consistently reported UNKNOWN with unverified no-return semantics. B4 passed its 2/5/30 ms timing, 50 Hz and ≥99% valid retention goals in both original debug-off trials. Debug-on timing values are conditional on delivered states, with throughput and valid retention failing. Lane validity fell from 1,830 to 1,569, and B4 reported 625 fewer output stamps. Among matching stamps, 261 lane and 16 obstacle payloads changed. Of 2,425 matched motion outputs, 2,173 differed on the compared fields, with peak numeric difference 0.01492 across the position, yaw and twist values in their native units. These trials expose a repeatable workload and a change in observed results under debug load. The traces do not isolate rendering, executor scheduling, DDS or host effects. Debug-off workers consumed about 121–126 aggregate CPU seconds; debug-on consumed 143 seconds. Peak worker RSS values ranged approximately 126–168 MiB. [Original measurements](results/measurements.csv) · [Debug comparison](results/debug_equivalence.csv) · [Resources](results/resources.csv)

The recovered localhost runs completed all three 61 s acquisition windows. The source clocks diverged from the monotonic anchor by more than 2 ms for 1,458/1,810/1,352 matched camera outputs in the off/on/off sequence. The corresponding publish-return-to-receipt P95 remained 7.62/9.57/12.43 ms. The synthetic source-age P95 rose to 9.12/2.30/1.81 s and the reviewed freshness and continuity safeguards limited available output. Odometry counts were 343/0/0, with valid retention 11.25%/0%/0%. Two runs had zero valid lane results and the other had 428. **FAIL** for recovered sustained validity, throughput and B2 source-age limits. Treat these as observed host/transport stress results. They do not replace the completed pre-restart measurements or isolate debug overhead. [Recovered measurements](results/recovered/measurements.csv) · [Actual publication spacing](results/recovered/publication_spacing.csv) · [Per-second output windows](results/recovered/output_windows.csv)

## Interactive retry and supplemental fixtures

The S07 RViz process initialized OpenGL 4.5, stayed active through the workers and exited normally on SIGINT. The monitor recorded 1,628 lane updates (302 valid), 607 obstacle results and zero fresh odometry outputs in the measured window. Lane retention was 93.62%. B2 source-age P95 was 5.98 s and B2 core P95 was 6.24 ms on the processed samples. RViz used 186.22 CPU seconds with peak RSS 258 MiB. Missing odom-to-base transforms caused queue-full warnings in the scan display. The viewer did not reproduce the reported kernel lock. Headless runs also lost odometry, and the conditions preclude attributing the validity loss or latency deltas to RViz alone. [Viewer shutdown and resources](results/recovered/rviz_status.json) · [Matched debug-only and RViz comparison](results/recovered/rviz_equivalence.csv)

A separate S04 window capture confirms live B2 lane overlay rendering. The scene could not draw the full odom-fixed view during the captured interval. The trial delivered no odometry and RViz needed forced termination after its SIGINT grace period. **BLOCKED** for complete interactive verification and a clean estimate of rendering overhead on this host. Offline plots and retained headless ROS trace provide the three-subsystem demonstration evidence. [S04 window capture](results/recovered/rviz_S04.png) · [S04 viewer shutdown](results/recovered/s04_rviz_status.json)

The alternate S05 instantaneous fixture confirmed a strong blockage at 1.0 s. It reported an uncertain nearer hit around 0.69 m at 3.0 s, then returned CLEAR on the third clear scan. At 4.0 s one weak scan was UNKNOWN with uncertain clearance. The next weak scan confirmed BLOCKED, and the clear-release sequence ended at 6.2 s. The timestamp became invalid before the live scan-coverage fault at 8 s. The matching offline B3 check verified UNKNOWN with all rays unavailable even under the synthetic known-free convention. [Instantaneous B3 output](results/recovered/instantaneous_obstacle.csv)

The optional S06 stress variant separately injects dim light, partial occlusion, a missing boundary, omitted/mismatched CameraInfo, a gyro-bias pulse and wheel errors while holding the reference trajectory fixed. The ROS run produced no valid lanes in the dim, occlusion or missing-boundary windows and no paired output during the omitted/mismatched CameraInfo windows. Host timing problems prevented a clean post-fault recovery measurement and a live numerical attribution for the later gyro and wheel disturbances. Those cases remain traceable to the independently controlled B2 and B4 results. The fixture uses deterministic nominal acquisition phases. Realized delivery jitter is measured from publisher/monitor timestamps. [Supplemental stress intervals](results/recovered/stress_intervals.csv) · [Historical acceptance](ACCEPTANCE.md)

## Acceptance and B6 readiness

| Item | Status |
| --- | --- |
| Regressions and scope | **PASS.** 149 baseline tests and 13 B5 tests. The isolated Jazzy package build passed. B2, B3, M2 operational source and parameters stayed at the reviewed baseline. |
| Shared trajectory, isolated TF and ground truth | **PASS.** The recovered short trials have synchronized inputs and measured concurrent outputs. The observer's common-stamp odometry/TF pairs agree. The reference path is visual/evaluation data only. |
| Source validity and configured sensor gaps | **PASS** for the main camera/scan, IMU and encoder gap policies and missing TF. **FAIL** for full automatic reset recovery in the isolated clock-jump run. |
| Independent vs concurrent numerical equivalence | **PASS** for the archived S01 comparison. **FAIL** for complete recovered matching due to two missing lane stamps and three B3 timestamp-dependent differences. |
| Sustained performance and debug comparison | **PASS** for concurrent operation and completed original debug-off B4 gates. **FAIL** for repeatable B2 source timing, debug-on M2 retention and recovered freshness/throughput. |
| Visualization | **PASS** for the archived actual-output offline views and live lane overlay. **BLOCKED** for a healthy full interactive scene and comparable rendering-overhead measurement. |
| Physical calibration and integration | **PASS** for camera identity. **BLOCKED** for physical calibration, target performance and final deployment. B6 can enter team review using the handover, with clock recovery, timing and known algorithm failures open. |

Member A needs to approve the bridge mapping, TF and clock ownership, camera mode and CameraInfo timing, LiDAR semantics, encoder/IMU conventions and reset behavior. Planning and control need a shared decision on downstream response to stale or unknown geometry, lost odometry, candidate selection, time budgets and message contracts. The confirmed IMX219 identity resolves the selection question. Intrinsics, distortion, effective FOV, principal point, the physical mount, focus, exposure, gain, driver configuration, acquisition frequency and delay, and lighting robustness still require measurement. [Camera checklist and integration handover](HANDOVER.md) · [Historical numerical acceptance](ACCEPTANCE.md)

## Reproduction and demonstration

Run from the repository root with the Jazzy environment, Python 3.12, NumPy, OpenCV and pytest. Matplotlib is needed for figure export. RViz needs a working display and OpenGL. The fixture imports the navigation package from the checked-out source. An isolated package build is useful for verifying the usual installed nodes.

```bash
source /opt/ros/jazzy/setup.bash
b5_root="$(mktemp -d /tmp/mct443s-b5.XXXXXX)"
colcon --log-base "$b5_root/log" build --base-paths src/mct443s_navigation \
  --build-base "$b5_root/build" --install-base "$b5_root/install" \
  --packages-select mct443s_navigation
source "$b5_root/install/local_setup.bash"
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$PWD:$PWD/src/mct443s_navigation:$PWD/validation/b3_refinement/deskew:$PWD/validation/b4_refinement/motion_history:$PWD/validation/b4_refinement/nominal_accuracy:$PWD/validation/b4_refinement/reliability"
export OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

/usr/bin/python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/{lookahead/test_experiment,lighting/test_lighting,performance/test_performance}.py \
  validation/b3_refinement/{static/test_static,deskew/test_deskew}.py \
  validation/b4_refinement/{nominal_accuracy/test_refinement,reliability/test_reliability,motion_history/test_history_study}.py
/usr/bin/python3 -B -m pytest -q -p no:cacheprovider validation/b5/test_b5.py
```

For the recovered sustained benchmark use the process-local profile below in the dedicated shell. It keeps Cyclone DDS and domain 91 while restricting the experiment to localhost and capping UDP datagram size. In the original bench, the default subnet transport was used. The first loopback attempt with default datagram sizes discovered all endpoints but delivered no images or scans to the observer. The smaller-datagram profile passed the next cross-process smoke test. No global DDS configuration is involved.

```bash
# Optional reconstruction of the recovered short-scenario transport.
# Run on a healthy subnet before setting the loopback profile.
timeout -s INT -k 12s 220s /usr/bin/python3 -B validation/b5/suite.py "$b5_root/scenarios" "$b5_root/bench" --scenarios-only

export CYCLONEDDS_URI='<CycloneDDS><Domain Id="91"><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast><MaxMessageSize>1200B</MaxMessageSize><FragmentSize>1024B</FragmentSize></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'

timeout -s INT -k 12s 470s /usr/bin/python3 -B validation/b5/suite.py "$b5_root/scenarios" "$b5_root/bench"
timeout -s INT -k 12s 50s /usr/bin/python3 -B validation/b5/run_validation.py "$b5_root/clock-reset" --scenario S01 --clock-reset
timeout -s INT -k 12s 50s /usr/bin/python3 -B validation/b5/run_validation.py "$b5_root/stress" --scenario S06 --stress
timeout -s INT -k 12s 40s /usr/bin/python3 -B validation/b5/run_validation.py "$b5_root/s05-instant" --scenario S05 --instantaneous-scan --known-free
# Run live visualization after the headless suite, on a healthy graphical session.
timeout -s INT -k 12s 100s /usr/bin/python3 -B validation/b5/run_validation.py "$b5_root/bench/rviz" --scenario S07 --rviz --truth
timeout -s INT -k 12s 62s /usr/bin/python3 -B validation/b5/run_validation.py "$b5_root/s04-rviz" --scenario S04 --rviz --truth

/usr/bin/python3 -B validation/b5/report_results.py "$b5_root/export" "$b5_root/bench" "$b5_root/scenarios" --recovery "$b5_root"
/usr/bin/python3 -B validation/b5/visualize.py "$b5_root/export" \
  --run "$b5_root/scenarios/S04" --run "$b5_root/scenarios/S06" --bench "$b5_root/bench"
```

Reserve one domain-91 trial at a time. To stop one early press Ctrl+C. The launcher cleans up workers and RViz. Use a fresh directory for a retry and retain the interrupted one for diagnosis. The suite can reuse completed matching results from prior runs. Metrics files may be exported separately from the raw trial records.

1. Open `shared_world.png` and point out the common course, the two circular obstacles and four source schedules. Select S01 to show calibration, a centered lane and an observed obstruction.
2. Run S04 with `--rviz --truth` and show the camera overlay, LiDAR scan/markers, estimated footprint and the two paths. If a lane candidate is unavailable, check `lane_info` and the original frame rather than inferring a lane from the reference path.
3. Run S06 to show stale lane and scan messages, IMU degradation and encoder continuity loss. Inspect the [diagnostic replay](results/replay_S06.png) for state changes and the raw monitor record for source and arrival times. Fresh camera and scan after resume do not imply restored odometry after translation loss.
4. Compare the S07 timing tables with and without debug. Discuss retained historical gates using the [acceptance matrix](ACCEPTANCE.md). The B3 deskew results use archived offline motion history experiments. The RViz scan display represents the raw scan and current operational processing.
5. Review the [handover](HANDOVER.md) with Member A and planning/control. Confirm the physical camera model and distinguish its nominal FOV from the future calibrated acquisition mode.

The published Git revision is the head of the [B5 development branch](https://github.com/zeihany0375/Design-Of-Autonomous-Systems/tree/feature/perception-estimation) at delivery. Run `git log -1 --format=%H -- validation/b5` to identify the report revision in a checkout.
