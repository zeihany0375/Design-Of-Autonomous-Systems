# Physical build

Use this directory for the bill of materials, chassis drawings, wiring diagrams, assembly notes, sensor calibration, and any microcontroller firmware. Keep the ROS 2 host-side driver in [mct443s_hardware](../src/mct443s_hardware/).

Record vehicle width, wheel radius, wheel separation or wheelbase as applicable, camera and IMU alignment, encoder calibration, and the obstacle sensor mounting. Record the hardware and firmware versions used during tests.

## Contents

| Folder | What |
|---|---|
| [pi_setup](pi_setup/) | Reproduce the robot Pi software setup (Picamera2, LD06 driver, UART, serial permissions) |
| [esp32_firmware](esp32_firmware/) | ESP32 firmware: BMI160 IMU over USB serial (encoders and motors to follow) |
| [tools](tools/) | Live browser viewers for the camera, LiDAR and IMU (bench testing only) |
| [calibration](calibration/) | Printable 9x6 inner-corner, 25 mm chessboard for camera calibration |

## Measured so far (real robot, 2026-12-21/22)

| Item | Value | Status |
|---|---|---|
| Camera | IMX219 on CSI, 640x480 at 30 Hz through `vision_camera`, full sensor field of view (63 x 50 deg) | Working; calibrated in full-FOV mode; pose measured from lane tape (see below); lane detection not yet run on the robot |
| LD06 LiDAR | `/dev/ttyAMA0`, 230400 baud, `/scan` at 10 Hz, ~456 points | Working; mount yaw -90 deg measured, x/z still CAD |
| IMU | GY-BMI160 at I2C 0x69 on the ESP32, `/imu/data` at 200 Hz | Working; mount x = -10.24 mm, y = 0, 180 deg about Y; yaw sign not yet checked by rotation |
| ESP32 | ESP32-D0WD rev 1.0, 4 MB flash, CP2102 USB (`/dev/ttyUSB0`) | Firmware 0.1.0-imu |

## Camera (2026-12-22)

### Field of view: switched to the full sensor

In the 640x480 mode libcamera picks by default, the IMX219 reads only the central 1280x960 of its
sensor (`ScalerCrop (1000, 752, 1280, 960)`): 27.4 x 20.7 deg. On real tape that showed both lane
lines only from about 0.8 m ahead, thin and close to the horizon (side-by-side pictures in the
laptop backup). `vision_camera` now has a `sensor_size` parameter; `config/camera.yaml` sets
`[1640, 1232]`, the full sensor binned 2x2 and scaled to 640x480 (`ScalerCrop (0, 2, 3280, 2460)`,
29-30 Hz measured). That gives 63.4 x 49.8 deg, close to the simulated camera (60 deg).
`sensor_size: [0, 0]` restores the old behaviour.

### Calibration (full-FOV mode, in use)

`hardware/calibration/imx219_full_20261222.yaml`, installed on the robot Pi as
`~/.ros/mct443s/imx219.yaml`. 9x6 / 25 mm board (square checked with a ruler: 25.0 mm), 20 poses,
tilts 25-57 deg, 0.27-0.49 m, captured with `hardware/tools/calib_view.py`, fitted with
`calibrate_vision fit`.

- 0.31 px RMS; leave-one-out 0.29 px mean; the two halves agree on focal length within ~0.5 %.
  fx 506.6, fy 505.7, cx 310.7, cy 258.4 px (raw, unrotated image).
- Independent check: the earlier crop-mode calibration (fx 1303 at 2 sensor px per image px)
  predicts fx = 1303 x 2 / 5.125 = 508 px for this mode; measured 506.6.
- Weak spot: few board points in the four extreme image corners; there the model is good to about
  0.5 deg. More corner poses would tighten it.
- Valid only for this lens focus and `sensor_size [1640, 1232]`. Do not turn the focus ring.
- The earlier crop-mode calibration is kept as `hardware/calibration/imx219_20261222.yaml` (on the
  Pi: `~/.ros/mct443s/imx219_cropmode_20261222.yaml`); it does not fit the current mode.
- `vision_camera` publishes the image unrotated (the sensor is mounted upside down, rotation 180).
  Calibration and all measurements use the unrotated image.

### Camera pose, measured from lane tape

Robot centred in a straight 40 cm taped lane on the floor, then `hardware/tools/tape_pose.py`
(three runs, identical within 0.05 deg / 0.4 mm):

| Quantity | Value | Note |
|---|---|---|
| Height of the lens above the floor | 56 mm | Assumes 40 cm between tape *centres*; 59 mm if 40 cm was between inner edges (to confirm). Rough ruler check: ~60 mm |
| Pitch, down | 16.5 deg | Camera re-tilted by hand before measuring |
| Yaw | 2.2 deg to the right of the lane direction | Robot was believed straight; if so the camera is twisted on its mount. At 1 m ahead 2.2 deg is ~4 cm sideways: straighten it or put it in the mount config |
| Lateral offset | 3 mm | Robot was centred by hand: consistent |

What the camera sees of a 0.40 m lane in this pose: both tape lines from 0.31 m to about 1.0 m
ahead, in a band of only ~90 image rows near the top of the picture. The low height (5.6 cm),
not the tilt, limits this: tilting moves the band but barely changes its size. A higher camera
would give the lane more pixels. Lane detection has not been run on the robot yet.

## Pi health notes

- No fan: the Pi ran at 82-85 deg C and throttled during calibration, partly because Ubuntu's
  `unattended-upgrade` was using most of one core. Fit a fan / Active Cooler.
- `vcgencmd get_throttled` showed that under-voltage had occurred since boot. Check the power bank
  rating (Pi 5 wants 5 V / 5 A, or 5 V / 3 A with reduced USB current) before motors are added.

## Next steps (in order)

Each step builds on the previous one. Owners to be agreed by the team.

1. **IMU yaw sign.** Run `imu_bench.launch.py` and `hardware/tools/imu_view.py`, turn the robot 90 deg
   left by hand: the heading must read about +90 deg. If it reads -90, fix the mount rotation in
   `imu_bench.launch.py`. Also measure the IMU height (z) and check the SCL/SDA pull-up voltage is 3.3 V.
2. **Encoders.** Add encoder counting to the ESP32 firmware (motors still unpowered), publish
   `/joint_states`, turn each wheel by hand to check direction and counts, then measure ticks per
   wheel revolution. Measure wheel radius and wheel separation on the real robot.
3. **Motors.** Add motor control with a command timeout (motors stop if the Pi goes quiet). First
   tests with the wheels off the ground, low speed. Then compare odometry with a measured distance.
4. **Camera.** Calibration and pose are done (see above). Confirm how the 40 cm was measured and
   whether the camera is twisted 2 deg. Enter the pose in the mount config (`mount.yaml` on main,
   `robot_geometry.yaml` on `hardware-architecture`; mind the 180 deg sensor rotation), then run
   the team's lane detection on live tape and check the lane centre it reports.
5. **LiDAR.** Measure the real x/z of the LD06 (replace the CAD values in `lidar_bench.launch.py`)
   and test detection against the real obstacles.
6. **Control branch.** Review `origin/wp04-control` against this hardware work and merge
   deliberately, not wholesale.
7. **Full tasks.** Lane following (10 m), then the two-lane obstacle task, with lane changes
   triggered only by live sensor detection.
