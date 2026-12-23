# Simulation sensor noise

The default profile is `baseline`. Select `nominal` or `stress` to inject measurement noise into the live Gazebo simulation. The noise is applied in the simulation package after the ROS bridge. Gazebo supplies the same measurements in each profile, with its sensor noise disabled in the supplied robot description.

The revised stress profile increases each stochastic sensor error above nominal while remaining within the existing M2 calibration envelope. To reproduce the original severe fault test, use `--sensor-noise-overrides src/mct443s_simulation/config/stress_original.yaml`. The stationary calibration sweep is described in the final report.

## Data flow

| Sensor | Clean measurement in ROS | Operational measurement in ROS |
| --- | --- | --- |
| Wheel encoders | `/sim/joint_states/raw` | `/joint_states` |
| Gyroscope and accelerometer | `/sim/imu/raw` | `/imu/data` |
| LiDAR | `/sim/scan` | `/scan` |
| Camera image | `/sim/camera/image_raw` when any image effect is active, otherwise `/camera/image_raw` | `/camera/image_raw` |
| Camera calibration | `/camera/camera_info` | `/camera/camera_info` |

The existing `sensor_measurements` node applies wheel, IMU and scan noise and retains the IMU orientation-unavailable flag and scan snapshot timing. The `camera_measurements` node runs only when an image effect is active. It processes the image buffer in a separate process so large frames and image computation do not share the wheel and IMU callback queue. Wheel traffic always passes through a 20 ms acquisition-time sampler before encoder measurement. Only an active camera model remaps the image bridge. Each operational topic has one publisher. Compare clean and operational measurements by exact acquisition stamp. Both nodes forward the original headers and frames, and publish from subscription callbacks at the operational cadence. Joint states use reliable, volatile QoS. IMU, scan and camera messages use best-effort, volatile sensor QoS.

The seed defaults to 443. Fixed stream IDs isolate gyro white noise, initial bias and bias walk, acceleration, scan noise and faults, and camera pixel noise and brightness. Replaying the same samples in order with the same settings and NumPy version reproduces the sequence. A backward ROS simulation clock jump restarts all noise streams and clears encoder history. A backward acquisition stamp also restarts the affected sensor history. Equal timestamps contribute zero bias-walk time. DDS or simulator frame loss can change which samples arrive at a model and therefore change a live run's sequence. The reviewed Harmonic time-only reset stopped the clean wheel and IMU streams. Restart the simulation and navigation when starting a new complete live run.

## Models and parameters

The profiles are defined in [sensor_noise.yaml](../src/mct443s_simulation/config/sensor_noise.yaml). Each IMU vector uses `[x, y, z]` in `IMU_Link`. For each effect, a zero standard deviation, intensity, bias or probability disables it. A camera blur width of 1 disables blur.

| YAML key | Units | Baseline | Nominal | Stress |
| --- | --- | --- | --- | --- |
| `encoder.counts_per_revolution` | Effective counts per wheel revolution | 0 | 224 | 224 |
| `gyro.white_sigma` | rad/s per axis | 0 | 0.01 | 0.012 |
| `gyro.initial_bias` | rad/s per axis | 0 | [0, 0, 0.018] | [0, 0, 0.022] |
| `gyro.initial_bias_sigma` | rad/s per axis | 0 | 0 | 0 |
| `gyro.walk_intensity` | rad²/s³ per axis | 0 | 1e-6 | 1.5e-6 |
| `accel.white_sigma` | m/s² per axis | 0 | 0.025 | 0.035 |
| `accel.bias` | m/s² per axis | 0 | 0 | 0 |
| `lidar.range_sigma` | m | 0 | 0.01 | 0.012 |
| `lidar.range_bias` | m, signed | 0 | 0 | 0 |
| `lidar.dropout_probability` | Per valid return | 0 | 0 | 0.002 |
| `lidar.outlier_probability` | Per valid return | 0 | 0 | 0 |
| `camera.pixel_sigma` | 8-bit intensity levels per channel | 0 | 3 | 4 |
| `camera.brightness_sigma` | 8-bit intensity levels per frame | 0 | 0 | 0 |
| `camera.blur_width` | Pixels, positive odd integer | 1 | 1 | 1 |
| `camera.delivery_delay_s` | s, 0 to 1 | 0 | 0 | 0 |

**Wheel encoders.** For count `N`, the angular step is `q = 2π/N` radians. Each driven position becomes `q × round(position / q)`, with nearest-even rounding at ties. Positions remain signed and continuous across turns. For available velocity arrays, the driven velocities are the differences of successive published positions divided by the acquisition interval. The first sample and repeated or backward stamps use zero for the driven velocities. The same position always quantizes to the same count. The estimator uses position deltas, and joint-state consumers retain the existing names, signs and optional velocity field.

**Gyroscope.** Each measurement adds a per-axis white Gaussian term to the clean rate and current bias. Each epoch starts at the configured fixed bias plus an optional Gaussian draw with standard deviation `initial_bias_sigma`. Over acquisition interval `dt`, a Gaussian bias increment has variance `walk_intensity × dt`. Each axis's white noise variance is added to the diagonal of the angular velocity covariance, retaining any valid source covariance and correlations. All-zero source covariance contributes no known variance. The unavailable sentinel is preserved. The fixed bias, sampled bias and bias walk are excluded from the white measurement covariance.

**Accelerometer.** The adapter adds constant per-axis bias and independent Gaussian white noise to the original specific force. Its covariance follows the same diagonal addition rule. Gravity stays in the measurement and the estimator continues to use the accelerometer for the stationary gate.

**LiDAR.** Finite in-range hits receive an additive bias and Gaussian noise. The source's invalid values, positive-infinity no-returns and finite values within 1 µm of maximum range keep their original encoding. A perturbed hit outside the valid hit interval becomes `NaN`, including values that round to the maximum-range band in the float32 ROS message. An optional outlier replaces a hit with a uniformly sampled range. An optional dropout takes precedence and becomes `NaN`. The obstacle detector treats `NaN` as unknown and uses original positive-infinity returns as free-space observations in the Gazebo configuration. Angle metadata, intensity, and the snapshot timing convention are preserved.

**Camera.** The adapter optionally applies a centered horizontal box blur with replicated edges, then adds a frame-wide Gaussian brightness offset and independent Gaussian noise per pixel and channel. Values are rounded and clipped to 0–255. `rgb8`, `bgr8` and `mono8` retain their channel order, frame, dimensions, stride and padding. An unsupported or malformed image passes through with a warning. With `delivery_delay_s`, each picture and its calibration are published that much later and keep the time the picture was taken. Without it, the calibration is directly bridged with the same optical frame and acquisition stamp.

## Hardware basis and limitations

- The project specifies GA25-370 motors and encoders, a 10.65:1 motor-to-wheel transmission ratio, and a 0.034 m simulation wheel radius with a 0.1885 m track. The 224 counts per wheel revolution are the value in `amr_hardware/config/robot_geometry.yaml`, still to be confirmed by turning the wheel once. WP4 uses a 0.0325 m radius, which requires team confirmation.
- The IMU is the Bosch BMI160. The gyro and accelerometer profile values are provisional. The navigation synthetic fixtures and B5 use related sensitivity settings. [BMI160 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi160-ds000.pdf) · [B5 assumptions](../validation/b5/config/hardware_and_baseline.json)
- The LDROBOT LD06 datasheet specifies a typical 10 mm ranging standard deviation above 0.30 m and through 12 m. The nominal model applies that constant to all valid hits, including the shorter range. The stress sigma and faults are provisional. An optional signed bias such as ±0.02 m or outlier probability such as 0.01 can be selected explicitly. [LD06 datasheet, Table 2](https://www.debix.io/Uploads/Temp/file/20220921/LDrobot_LD06_Datasheet.pdf#page=4)
- The Raspberry Pi Camera Module V2 uses the Sony IMX219. The simulated 640 × 480 mode at 30 Hz and profile noise are experimental. Horizontal blur is a configurable approximation of image smear. [Raspberry Pi camera hardware specifications](https://www.raspberrypi.com/documentation/accessories/camera.html#hardware-specifications)

The sensor noise layer changes simulated measurements. M2 continues to own simulated odometry and its configured TF edge. The robot state publisher continues to own the robot TF tree. The controller and the physical hardware pipeline keep their existing interfaces. Gazebo pose data remains available on Gazebo Transport for independent validation. Physical slip and the fitted motion-variance coefficient are described separately in the final report. The sensor model has no encoder missed-count model, LiDAR angular error or within-scan timing distortion. The original severe stress override can prevent calibration.

## Run the simulation

Build and source the [Gazebo workspace](gazebo-simulation.md). Run one command at a time.

```bash
ros2 launch mct443s_simulation simulation.launch.py world:=task2 sensor_noise_profile:=baseline
ros2 launch mct443s_simulation simulation.launch.py world:=task2 sensor_noise_profile:=nominal sensor_noise_seed:=443
ros2 launch mct443s_simulation simulation.launch.py world:=task2 sensor_noise_profile:=stress sensor_noise_seed:=443
```

Use `headless:=true` for terminal-only validation and the Gazebo guide's same-host configuration to run navigation. For an autonomous course, select the same profile and seed with `ros2 run mct443s_simulation run_course task2 --sensor-noise-profile nominal --sensor-noise-seed 443`.

To isolate LiDAR range noise and dropout, start with `baseline` and save these partial settings in `lidar_only.yaml`.

```yaml
lidar:
  range_sigma: 0.03
  range_bias: -0.02
  dropout_probability: 0.05
  outlier_probability: 0.01
```

```bash
ros2 launch mct443s_simulation simulation.launch.py world:=task2 sensor_noise_overrides:="$PWD/lidar_only.yaml"
```

Overrides merge into the selected profile at startup. IMU overrides supply three-element lists. The launch rejects unknown keys, invalid types, non-finite values, negative standard deviations and intensities, probabilities outside [0, 1], and even or nonpositive blur widths. The course runner accepts the same file with `--sensor-noise-overrides`.

See the [Batch 1 validation results](../validation/sensor_noise/README.md) for statistics, live results and reproduction commands.
