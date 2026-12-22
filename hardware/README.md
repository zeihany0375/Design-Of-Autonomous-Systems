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
| Camera | IMX219 on CSI, 640x480 at 30 Hz through `vision_camera` | Working; calibrated 2026-12-22 (see below); mount pose not done |
| LD06 LiDAR | `/dev/ttyAMA0`, 230400 baud, `/scan` at 10 Hz, ~456 points | Working; mount yaw -90 deg measured, x/z still CAD |
| IMU | GY-BMI160 at I2C 0x69 on the ESP32, `/imu/data` at 200 Hz | Working; mount x = -10.24 mm, y = 0, 180 deg about Y; yaw sign not yet checked by rotation |
| ESP32 | ESP32-D0WD rev 1.0, 4 MB flash, CP2102 USB (`/dev/ttyUSB0`) | Firmware 0.1.0-imu |

## Camera calibration (2026-12-22)

Measured with the 9x6 / 25 mm chessboard (square size checked with a ruler: 25.0 mm), 20 poses,
tilts 17-67 deg, distances 0.43-0.70 m, captured with `hardware/tools/calib_view.py` and fitted with
`calibrate_vision fit`. Result: `hardware/calibration/imx219_20261222.yaml`, installed on the robot Pi
as `~/.ros/mct443s/imx219.yaml` and verified in `/camera/camera_info`.

- Reprojection error 0.36 px RMS; leave-one-out 0.33 px mean; the two halves of the data agree on
  focal length within ~0.5 %. fx 1303, fy 1310, cx 313, cy 288 px.
- Distortion is small (about 3 px at the far image corners). The k2/k3 terms are large and opposite
  (narrow field of view, poorly constrained) but a fit with k3 = 0 differs by at most 0.14 deg, so the
  tool's output was kept unchanged.
- Valid only for this camera, this lens focus and the 640x480 mode. Turning the focus ring or
  changing the sensor mode means calibrating again (~10 min).
- **Open question: field of view.** In the 640x480 mode libcamera uses only the central 1280x960 of
  the sensor (`ScalerCrop (1000, 752, 1280, 960)`): 27.4 deg x 20.7 deg. That may be too narrow to see
  both lines of the 40 cm lane. A full-sensor mode scaled to 640x480 would need a small change in
  `capture.py` and a new calibration. Decide after mounting, by looking at real lane tape.
- `vision_camera` publishes the image unrotated (sensor reports rotation 180). The calibration was
  done on the unrotated image, so it matches.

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
4. **Camera.** Lens calibration is done (do not touch the focus ring). Mount the camera, measure its
   pose into `~/.ros/mct443s/mount.yaml`, check the field of view against real lane tape (see above),
   then run `vision_bench.launch.py`.
5. **LiDAR.** Measure the real x/z of the LD06 (replace the CAD values in `lidar_bench.launch.py`)
   and test detection against the real obstacles.
6. **Control branch.** Review `origin/wp04-control` against this hardware work and merge
   deliberately, not wholesale.
7. **Full tasks.** Lane following (10 m), then the two-lane obstacle task, with lane changes
   triggered only by live sensor detection.
