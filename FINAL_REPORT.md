# MCT443s | Final simulation acceptance

**Both courses completed under baseline, nominal and revised stress noise.** The four original baseline and nominal runs used live Gazebo physics, reference contact, the original feedback controllers, M2 and seed 443 with k = 0. The revised stress runs use the selected coefficient described below. Each crossed the physical 10 m mark and stopped. Use the default baseline for the demonstration. The original severe stress settings and simultaneous viewer load were investigated.

[Run commands](run_simulation.txt) · [TA explanation and equations](docs/TA.md) · [Teammate handover](docs/HANDOVER.md) · [Local recordings archive](evidence/recordings/MCT443s-motion.tar.gz)

## Autonomous results · S7 and S8

| Run | Truth / M2 finish x (m) | Truth / M2 path (m) | Lane RMS / max (mm) | M2 position RMS (m) | Valid M2 reports during motion |
|---|---:|---:|---:|---:|---:|
| [Task 1 baseline](evidence/task1-baseline.json) | 10.020 / 9.993 | 10.019 / 9.990 | 1.14 / 1.46 | 0.018 | 1141/1141 |
| [Task 1 nominal](evidence/task1-nominal.json) | 10.026 / 9.992 | 10.026 / 9.996 | 1.13 / 2.16 | 0.195 | 1141/1141 |
| [Task 2 baseline](evidence/task2-baseline.json) | 10.016 / 9.992 | 10.179 / 10.149 | 2.81 / 9.66 | 0.031 | 957/957 |
| [Task 2 nominal](evidence/task2-nominal.json) | 10.021 / 9.992 | 10.194 / 10.166 | 6.39 / 31.68 | 0.137 | 959/959 |

Finish x is progress from spawn. The controller stops within 8 mm of the estimated target. Paths sum adjacent positions at recorded odometry epochs. The final 0.5 s showed zero measured drift in every run. No wheel queue overflow or M2 discontinuity occurred in these four runs. One IMU input was rejected over the nominal Task 1 session. All published odometry stamps were bracketed by recorded IMU inputs.

**Task 1.** True heading RMS / peak was 0.00038 / 0.00103 rad baseline and 0.00169 / 0.00663 rad nominal. M2 heading RMS relative to truth was 0.00168 and 0.03344 rad. The camera returned valid lane geometry on 1504/1729 and 1504/1730 moving reports. Near the end the car continued on the last camera-observed line with M2. Small physical lane error coexists with substantial nominal odometry drift. [Lateral plot](evidence/task1-trajectory.png) · [Baseline CSV](evidence/task1-baseline.csv) · [Nominal CSV](evidence/task1-nominal.csv)

**Task 2.** Both runs confirmed left then right by camera. LiDAR triggers measured 0.99 / 0.99 m baseline and 0.98 / 0.99 m nominal. Minimum calculated body-to-box gaps were 0.186 / 0.187 m and 0.214 / 0.194 m. At the boxes, true y was +0.207 / −0.208 m and +0.232 / −0.213 m. The lane metric covers x < 2.6 m, 4 ≤ x < 6.6 m and x ≥ 8 m to exclude intentional transitions. Gaps use the oriented navigation footprint and 0.20 m boxes at the sampled truth poses. They approximate geometric clearance. Camera geometry was valid on 750/1451 and 758/1454 moving reports. The controller uses bounded odometric tracking through occlusion and checks the target lane before accepting arrival. [Lateral plot](evidence/task2-trajectory.png) · [Baseline CSV](evidence/task2-baseline.csv) · [Nominal CSV](evidence/task2-nominal.csv)

In nominal Task 2 one feedback cycle waited for odometry. A zero command and a return to 0.22 m/s shared the observer clock reading 31.800 s. Gazebo speed remained about 0.220 m/s within ±60 ms. The precise controller freshness check that failed was not logged. No other recorded course issued an intermediate zero command.

## Environment and measurement checks · S0–S3, S5 and S9

Ubuntu 24.04.5 WSL2, Python 3.12.3, ROS 2 Jazzy, Gazebo Sim 8.15.0, ros_gz 1.0.24, colcon-core 0.21.3, rqt_graph 1.5.6 and RViz 14.1.23. The [clean build](evidence/build.txt) resolved the three intended packages here. [Final rebuild](evidence/rebuild.txt) and [170 automated tests](evidence/tests-final.txt) passed. Separate processes verified DDS communication. The setup script keeps localhost Fast DDS, domain 91, LARGE_DATA, one OpenBLAS thread and four llvmpipe threads. Concurrent validation processes used separate ROS domains and Gazebo partitions, affecting wall throughput.

The inherited capture showed 1,000 Hz wheel feedback and 744.2 Hz odometry. The [8.15.0 implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/joint_state_publisher/JointStatePublisher.cc#L98-L152) reads update_rate and compares simulated elapsed time in PostUpdate. The converted SDF contained 50. Before changes, 118 baseline acquisitions measured 50 Hz. The older bag cannot establish the exact cause of the prior 1,000 Hz result. An ineffective rate limit would expose the 1 ms physics step. The new [sampler](src/mct443s_simulation/mct443s_simulation/sensor_noise.py) accepts one original acquisition per 20 ms slot before quantization and preserves multi-turn positions. Tests exercise 1,000 and 50 Hz inputs, gaps, duplicates and reset.

M2 owns /odom and the axle transform. Effective encoder counts set ticks on both tasks, including YAML overrides. Tests covered 0, 600 and 1200. The nominal parameter was read back as 600. M2 weight was 1 while fused. The saved trajectory columns include estimated velocity and covariance diagonals. The report checks finite state and positive-semidefinite planar pose covariance.

| Live recording | Wheels | IMU | Mono camera | LiDAR | Odometry | Wheel wall Hz |
|---|---:|---:|---:|---:|---:|---:|
| Task 1 baseline | 3099 / 50 | 6200 / 100 | 1878 / 30.30 | 620 / 10 | 3098 / 50 | 13.19 |
| Task 1 nominal | 3084 / 50 | 6171 / 100 | 1870 / 30.30 | 618 / 10 | 3083 / 50 | 14.71 |
| Task 2 baseline | 2628 / 50 | 5259 / 100 | 1580 / 30.06 | 526 / 10 | 2627 / 50 | 14.62 |
| Task 2 nominal | 2631 / 50 | 5264 / 100 | 1594 / 30.30 | 527 / 10 | 2630 / 50 | 12.50 |
| [Stationary original stress](evidence/stationary-stress.json) | 523 / 50 | 1049 / 100 | 318 / 30.31 | 104 / 10 | 522 / 50 | 12.14 |

Cells show delivered count / acquisition Hz computed as (n−1) divided by timestamp span. The camera observer counts all incoming frames, saving one per second by default. All 6,922 received course frames matched calibration stamps. The stress observer recorded 317 calibration pairs. Some frames were missed, including a 461 ms observer gap in Task 2 baseline. Best-effort DDS and host load affect delivery. Individual JSONs report wall Hz and gaps. Stock [baseline](evidence/baseline.json), [nominal](evidence/nominal.json) and [original stress](evidence/stress.json) smoke probes passed their ownership, metadata, noise and pairing checks.

**RGB and restart.** The [isolated reset test](evidence/reset.json) received 94 RGB frames and 121 camera-info messages over four simulated seconds. All 94 paired. RGB uses 921,600 bytes versus 307,200 for mono. Rendering and transport load are plausible contributors. The test does not isolate a single bottleneck. A time-only reset restarted the clock and camera but neither raw nor operational wheel and IMU streams returned over nine simulated seconds. This localizes the outage upstream of ROS measurement filtering. Restart all processes to clear time, state and random generators. A live [rollback test](evidence/rollback.log) during lane tracking caused the launcher to shut the course down with a reset warning. A [fresh process](evidence/relaunch.log) then calibrated, resumed lane following and exited cleanly.

**Original stress calibration diagnosis.** All 209 stationary diagnostics had fresh wheel and IMU inputs. All were INITIALIZING. Of 1049 IMU readings, 88 exceeded the gyro residual gate and 13 exceeded the gravity gate. The longest contiguous pass was about 0.59 s against the required 2 s. A 50 Hz fallback odometry stream cannot authorize motion. In [matched replay](evidence/stress-comparison.json), removing just the injected 0.05 rad/s initial yaw bias changed 522 initializing updates to 228 initializing and 294 valid, with the first valid pose at 4.58 s from the first wheel sample. A [live comparison](evidence/stress-zero-bias.json) using the [diagnostic override](src/mct443s_simulation/config/stress_zero_bias.yaml) produced 117 valid reports out of 209 including startup, a 3.23 s contiguous pass and zero rejected inputs. The original settings are retained in `stress_original.yaml`. The revised profile was subsequently tested below. Every estimator safety threshold was retained.

**Revised stress and final coefficient, live acceptance.** The revised profile uses 0.012 rad/s gyro white sigma, 0.022 rad/s initial yaw bias, 1.5 × 10⁻⁶ rad²/s³ gyro walk intensity, 0.035 m/s² acceleration sigma, 0.012 m LiDAR sigma, 0.2% LiDAR dropout and 4 image intensity levels. Each noisy quantity exceeds nominal. In a [64-seed stationary synthetic sweep](evidence/stress-calibration-seeds.json), the original profile calibrated once within ten seconds and the new profile calibrated on all 64 seeds in two seconds under ideal stationary inputs. The existing estimator and all thresholds were retained. Both live courses completed with seed 443 using the revised profile and final default k.

| Live final stress run | True finish x (m) | M2 valid diagnostics during motion | Lane RMS (mm) | M2 position RMS (m) |
|---|---:|---:|---:|---:|
| [Task 1](evidence/task1-stress-final.json) | 10.027 | 1141/1141 | 1.30 | 0.220 |
| [Task 2](evidence/task2-stress-final.json) | 10.039 | 965/965 | 8.24 | 0.259 |

Both finished with zero measured drift and no encoder queue overflow. Task 2 detected boxes at 0.99 and 0.98 m, confirmed each target lane and retained minimum calculated body-to-box gaps of 0.223 and 0.173 m. The controller briefly held motion after the first box and resumed with the required feedback. The [Task 1 log](evidence/task1-stress-final.log) records a Gazebo server shutdown escalation after course completion. The launcher cleanup was extended to terminate surviving processes in its own session even after the launch leader exits. The [Task 2 log](evidence/task2-stress-final.log) records a clean shutdown. The original severe profile remains a deliberate fault-injection override.

## Physical experiments and handover · S4 and S6

The initial reduced-friction trial at μ = 0.02 produced essentially identical displacement to reference on this setup. It was superseded by Gazebo WheelSlip. The plugin is absent by default. The severe disturbed case uses dimensionless compliance 2 in both directions, nominal load 4.6 N and radius 0.034 m. It changes contact dynamics independently of the encoder model.

| Matched nominal test | Wheel prediction, reference / disturbed | Independent Gazebo measurement, reference / disturbed |
|---|---:|---:|
| Straight 443, longitudinal m | 1.0001 / 1.0005 | 1.0032 / 0.3229 |
| Straight 444, longitudinal m | 1.0005 / 0.9998 | 1.0037 / 0.3225 |
| Straight 445 and 446, longitudinal m | 0.4999 / 0.4999 | 0.5015 / 0.1154 |
| Straight 447, longitudinal m | 1.9999 / 1.9999 | 2.0061 / 0.8118 |
| Straight 448, longitudinal m | 1.9999 / 1.9996 | 2.0064 / 0.8155 |
| In-place 443, total yaw rad | 10.612 / 10.612 | 10.666 / 4.207 |
| Curve 443, longitudinal m | 0.9998 / 0.9918 | 1.0173 / 0.3839 |
| Curve 443, total yaw rad | 2.501 / 2.480 | 2.523 / 0.054 |

Longitudinal motion sums signed local arc increments. In-place rotation also had parasitic forward motion of 0.072 m reference and 0.009 m disturbed. Rendered sensors were disabled in characterization. All movement diagnostics were valid. Gazebo model truth averaged 123–193 Hz across selected motion runs with maximum gaps ≤10 ms. The two disturbed rotation runs agreed within 0.004 rad.

**Seventeen original severe-slip recordings** include a held-out straight trial at seed 901. Full captures remain under evidence/raw. Some startup observations arrived late or before discovery. The handover uses the repeated rotation and a uniform bag start at 0.5 s, retaining over four stationary seconds before commands. All 9,834 retained wheel samples matched truth and odometry, all IMU brackets were supported and every offline replay had zero rejected inputs and zero discontinuities. See [handover instructions](docs/HANDOVER.md) and per-run check.json. The [pilot slope](evidence/pilot/fit.json) from [six straight pairs](evidence/pilot/identification.csv) across three distances was 3.33 × 10⁻⁶ m. The bootstrap interval includes zero. Both original and extended M2 gave [0.377 m position RMSE and 44.8% horizontal coverage](evidence/heldout/comparison.csv) on the held-out trial. The systematic error dominates. The severe-slip pilot coefficient was retained as a historical comparison. The follow-up study supplied the selected value below. See [model explanation](docs/TA.md).

### Final simulation motion coefficient

A follow-up Gazebo study uses independent seeded random contact patches along controlled straight paths. Every 0.25 m of commanded travel, a Bernoulli draw with probability 0.25 selects unitless compliance 0.5 for both wheel contacts, otherwise zero. Each of the 0.5, 1 and 2 m distances has three independent matched nominal reference/disturbed pairs. Independent test seeds 902, 903 and 904 are excluded from fitting. All 21 additional recordings passed exact acquisition-spacing, alignment and replay checks after the uniform 0.5 s discovery exclusion. Their 11,412 wheel measurements matched truth and odometry, with zero rejections and discontinuities. The two studies together contain 38 recordings and 21,246 matched wheel samples. The new recordings are under `handover/patches/` in the teammate archive.

**Selected simulation coefficient k = 0.004333312980244574 m**, applied to the Gazebo perception YAML with team authorization. The fit's paired bootstrap 95% interval is [0.00006218, 0.00471361] m. It measures the reference-subtracted variability of random low-traction patches. Original reference and disturbed recordings, fitted variance, signed mean residuals and replay comparisons are available in the archive. [Identification data](evidence/random-slip/fit/identification.csv) · [Fit plot](evidence/random-slip/fit.png)

| Held-out M2 result, mean of three trials | k = 0 | Fitted k |
|---|---:|---:|
| Valid pose (%) | 100 | 100 |
| Position RMSE (mm) | 25.41 | 25.41 |
| Heading RMSE (degrees) | 0.1243 | 0.1243 |
| Horizontal 95% coverage (%) | 85.23 | 85.90 |
| Mean pose NEES | 250.24 | 14.51 |
| Mean terminal pose NEES | 463.75 | 6.73 |

The fitted covariance improves consistency of the held-out trajectories. The motion model still assumes independent wheel errors while both contacts can encounter the same patch. It has no absolute position correction for systematic slip. The measured covariance coverage remains below 95% and the number of repetitions is small. The coefficient is specific to the tested simulation contact distribution, with representative hardware calibration separate.

The [baseline and nominal course replays](evidence/random-slip/course-replay.json) with k = 0 and the fitted k produced identical poses and statuses at every jointly valid wheel epoch. Three recordings replayed without discontinuity. The original Task 2 baseline recorder replay lost continuity at the same point under both values, despite the live estimator completing the original course. The final stress reruns exercise the new default end to end.

## Robot, visualization and marking evidence · S10–S12

[Model checks](evidence/model.json) passed for Xacro, check_urdf, SDF conversion, inertia positivity and triangle inequalities, CAD scale, both wheel axes, caster attachment, sensor mounts, track dimensions and colors. Total modeled mass is 1.457 kg. Wheel extents are 68 × 31.75 × 68 mm. The axle-centered model uses a fixed 4.5 mm radius ball approximation for the caster and simplified sensor inertias. The body, wheels and course floors use #87D0FD, #2E3A9E and #FBCEB1. Task 1 and empty-world gray floor materials were updated to meet the explicit peach requirement. The original export is preserved.

| Marks available | Evidence |
|---|---|
| Task 1 · 5 | [Full trajectory](evidence/task1-trajectory.png), automatic finish and nominal repeat |
| Task 2 · 5 | [Two switches](evidence/task2-trajectory.png), trigger distances, camera confirmations and minimum gaps |
| Camera · 3 | [Actual image and scan](evidence/sensors.png), calibration pairing and lane validity |
| ROS and RQT · 2 | [Task 1 graph](evidence/task1-rqt.svg), [Task 2 graph](evidence/task2-rqt.svg), [TF tree](evidence/task2-tf.svg), [publisher inventory](evidence/task2-topics.json) |
| Feedback control · 3 | [Task 1 source](src/mct443s_simulation/scripts/task1_lane_test.py), [Task 2 source](src/mct443s_simulation/scripts/task2_lane_test.py), [technical explanation](docs/TA.md) |
| Robot · 2 | [URDF](src/mct443s_description/urdf/URDF_Files_Autonomous.urdf), [Xacro](src/mct443s_description/urdf/simulation.urdf.xacro) and [verification](validation/model.py) |

Graph exports use rqt_graph's live graph generator. Both had nine TF edges, one parent per child and expected TF publisher sets. RViz is optional. RViz briefly requested reliable subscriptions while loading and reported a scan filter drop. Settled subscriptions were best-effort for scan and camera, reliable for odometry. The live Task 2 GUI completed with the WSL steady-clock patch. GUI smoothness was not instrumented frame by frame.

**Extra load check.** A separate Task 1 GUI run with seed 444 and the YAML example stalled at about 4.72 m while additional visualization tools were being exercised. Diagnostics showed two rejected wheel inputs, four rejected IMUs, one discontinuity and a last valid pose at 29.2 simulation seconds. Zero commands confirmed a real safety stop. The immediate scheduling cause was not isolated. The launcher now monitors diagnostics while driving and exits with a restart instruction on irreversible continuity loss. This path is unit-tested. Keep optional viewers closed during assessed courses and use the exported evidence. The WSL display patch cannot repair sensor loss.

The same [Task 1 override run](evidence/gui-repeat.log) completed at 9.99 m estimated progress without the extra viewers. After completion a ROS subscription raised an exception during SIGINT teardown. The measurement runtime was subsequently changed to finish the active DDS callback before closing the executor. Full-course records predate that lifecycle change. Two fresh headless Task 2 sessions passed the [nominal](evidence/after-restart-nominal.json) and [baseline](evidence/after-restart-baseline.json) smoke checks and both exited cleanly after SIGINT. The short baseline session had one brief odometry wait and resumed within 0.10 wall seconds.

**Combined viewer test.** The [new Task 1 run](evidence/gui-tools.log) with nominal seed 444 and the same YAML override completed at 9.99 m estimated progress and exited cleanly with Gazebo, RViz and RQT open. The optional `--with-tools` mode launches viewers before calibration and caps real-time factor at 0.35. A LiDAR frame at 0.002 s predated RViz’s transform cache. This single successful run does not guarantee performance at every host load. Default launches remain unchanged.

## Source inventory and change summary · S0 and S13

The repository root is /home/zeinazz/auto_ws/simulation on local branch final-simulation, based on GitHub main 814541b. Remote tips checked on 21 December 2026 were feature/gazebo-simulation 54cb5c6 and backup/probabilistic-simulation ced12fd. The latter includes the validated controllers and navigation work from 653afcd. The sparse checkout selects description, simulation, navigation, docs, validation and original CAD. Hardware implementation was untouched. No work was staged, merged or pushed. No system software was installed by this work.

The former auto_car_simulation tree, loose controllers, startup script, setup file and run instructions are preserved in .preserved with COLCON_IGNORE and an original SHA-256 inventory. Loose controller hashes matched the repository versions. Local task worlds initially matched too. The original CAD directory has only a discovery exclusion marker added. Existing .vscode and .task2_scene_clock files remain in place. The optional plugin binary is local. Its sources are available for rebuild against Gazebo Sim 8.15.0.

Changes include the teammate's sensor and probability work, profile-derived ticks, the acquisition sampler, corrected empty-override handling, WheelSlip, independent truth recording, synchronized export, validation scripts, local setup, RViz configurations, tests and evidence. No external integration paths are needed. [Run instructions](run_simulation.txt) cover rebuilding, restarting and reproducing the recordings.

## Portable submission

`MCT443s-final.tar.gz` contains the source, CAD, optional plugin source, run guide, reports, verification scripts and the 38-recording motion archive. After extraction run `sha256sum -c SHA256SUMS --quiet` in the extracted folder before rebuilding. Run `python3 validation/verify_submission.py` to check the course reports, publisher ownership, restart and stress evidence, and motion archive. The original workspace retains the full raw recordings, preserved local files and compiled WSL plugin. These are excluded from the portable archive.

A clean extraction built all three packages through the demo shortcut. Both launcher help commands, the model check, 164 tests at that checkpoint, plugin rebuild and WSLg auto-selection passed on this host. A separate extraction of the motion archive reproduced the pilot fit and held-out comparison byte for byte. All full course measurements came from the primary workspace. The revised standalone motion archive also reproduced the random-contact fit and held-out comparison byte for byte. The revised extracted source built all three packages and passed 169 tests before the final process cleanup regression test was added.
