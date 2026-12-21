# Batch 1 sensor noise validation

> Historical branch results. See the [final live measurements](../../FINAL_REPORT.md) and [current commands](../../run_simulation.txt) for the consolidated workspace.

## Automated tests

On Ubuntu 24.04 in WSL with ROS 2 Jazzy, all three packages built in an isolated Linux workspace. The simulation model tests, existing navigation tests, and integration contract regressions reported **123 passed**.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 python3 -m pytest -q -s \
  src/mct443s_simulation/test src/mct443s_navigation/test validation/integration
```

The numerical checks below used seed 443. White IMU noise was measured with bias walk disabled and the configured constant center subtracted. The gyroscope walk check varied the interval between acquisitions. LiDAR used 200 scans of 450 four-meter returns per profile. Camera noise used one 640 × 480 RGB image with intensity 128.

| Statistic | Nominal configured | Nominal observed | Stress configured | Stress observed |
| --- | ---: | ---: | ---: | ---: |
| Gyro white σ in x/y/z (rad/s) | 0.01 | 0.01012 / 0.01000 / 0.01008 | 0.03 | 0.03036 / 0.03000 / 0.03023 |
| Acceleration white σ in x/y/z (m/s²) | 0.025 | 0.02490 / 0.02517 / 0.02503 | 0.10 | 0.09962 / 0.10066 / 0.10011 |
| LiDAR σ on retained hits (m) | 0.01 | 0.01001 | 0.03 | 0.03002 |
| LiDAR dropout | 0% | 0% | 5% | 4.97% |
| Camera σ (8-bit levels) | 3 | 3.013 | 8 | 8.003 |

The estimated yaw bias-walk intensity was 1.0032 × 10⁻⁵ rad²/s³ with 1.0 × 10⁻⁵ configured. Tests also covered disabled identity, random-stream independence and replay after backward time, fixed and sampled initial bias, IMU covariance and sentinels, stationary and multi-revolution encoder readings, LiDAR invalid returns and outliers, camera clipping and padded mono/RGB/BGR images, and invalid configuration.

## Gazebo smoke test

Use the Jazzy workspace and [same-host DDS settings](../../docs/gazebo-simulation.md#same-host-perception-check) in every terminal. Use a free ROS domain and launch one profile at a time. In the simulation terminal, set `profile` to `baseline`, `nominal` or `stress`.

```bash
description_share="$(ros2 pkg prefix --share mct443s_description)"
profile=nominal
ros2 launch mct443s_simulation simulation.launch.py world:=task2 headless:=true \
  camera_config:="$description_share/config/camera_mono.yaml" \
  sensor_noise_profile:="$profile" sensor_noise_seed:=443
```

In the navigation terminal, start perception and M2 with the supplied Gazebo settings.

```bash
sim_share="$(ros2 pkg prefix --share mct443s_simulation)"
ros2 launch mct443s_navigation perception_estimation.launch.py \
  config_file:="$sim_share/config/gazebo_perception.yaml" base_frame:=base_footprint \
  odom_topic:=/odom publish_odom_tf:=true
```

Once the streams settle, collect a sample from a third terminal using the same profile name.

```bash
OPENBLAS_NUM_THREADS=1 python3 -B validation/sensor_noise/live_smoke.py nominal --seconds 7
```

The probe checks operational publisher ownership, rates in simulation time, matching source headers, IMU covariance and orientation, camera calibration stamp pairing, scan metadata, and perception and M2 output. Lane processing can return valid lane geometry or report that it found no supported boundary pair. For stress the probe requires fresh encoder and IMU data at M2 even if stationary calibration remains incomplete.

### Observed Task 2 results

Baseline, nominal and stress passed the smoke probe on ROS 2 Jazzy and Gazebo Harmonic in WSL, using the monochrome camera and seed 443. Each profile had one publisher per operational sensor topic. Paired baseline IMU vectors and scan ranges were identical to the clean measurements.

| Delivered samples per simulation second | Baseline | Nominal | Stress |
| --- | ---: | ---: | ---: |
| Wheel | 1000.00 | 1000.00 | 1000.00 |
| IMU | 100.00 | 100.00 | 100.00 |
| LiDAR | 10.00 | 10.00 | 10.00 |
| Camera image | 30.29 | 30.30 | 30.30 |
| Exact image/calibration stamp matches | 111/112 | 110/111 | 109/110 |

The clean wheel stream ran at 1,000 Hz in both noisy trials. Harmonic publishes joint feedback at physics-step cadence on this build, despite the 50 Hz setting in the robot description. The adapter preserves the observed source cadence without adding a rate limiter. An earlier short nominal drive with the same wheel model produced 2,940 matched wheel messages. Its maximum position difference was 0.005234 rad, within the 0.005236 rad half-count bound. [Gazebo Harmonic joint-state plugin guide](https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/#libgazebo_ros_joint_state_publisherso)

| Paired live residual statistic | Nominal | Stress |
| --- | ---: | ---: |
| Gyro yaw mean (rad/s) | 0.01710 | 0.04716 |
| Gyro yaw σ, including bias drift (rad/s) | 0.01067 | 0.03192 |
| Acceleration Z σ (m/s²) | 0.02540 | 0.10141 |
| LiDAR σ on retained hits (m) | 0.01034 | 0.03034 |
| LiDAR hits that became unknown | 0/252 | 15/259 |
| Interior camera pixel σ (8-bit levels) | 3.013 | 8.001 |

The obstacle detector reported strong returns in each profile. With monochrome images, lane detection processed paired images and reported no supported boundary pair from this Task 2 start view, including baseline and the short nominal drive. M2 reported `VALID` in baseline and nominal. Stress kept M2 in `INITIALIZING` throughout the sample even while both sensor inputs were fresh.

An RGB baseline trial delivered 25.57 images per simulation second. With nominal noise in the separate camera process, the probe saw 25.17 clean and 21.57 operational images per simulation second, below the 30 Hz target. The received pixels had a standard deviation of 3.014 levels on channels away from clipping, and lane detection produced 88 valid outputs. Wheel and IMU delivery remained at 999.07 Hz and 100.00 Hz, respectively. M2 was `VALID` and the obstacle detector reported strong returns. The monochrome profile met the live camera rate check on this WSL/Fast DDS setup.

### Clock reset

A separate nominal simulation accepted a Gazebo time-only reset. ROS `/clock` moved from 4.356 s to 0 s. Both clean and operational camera and scan streams resumed in the new epoch, with 171 images and 57 scans observed on each side. The bridge's clean wheel and IMU topics stopped at the reset and emitted no new-epoch samples over the next 5.65 simulation seconds. Their operational topics consequently stayed silent. Restart the simulation and navigation for a complete new live run. The automated tests also exercised explicit resets and backward acquisition stamps, including bias and RNG replay. [Gazebo reset API](https://gazebosim.org/api/sim/8/reset_simulation.html)

These short trials covered live measurement integration. Full course acceptance and hardware characterization remain outside the recorded results.
