# Physical build

Use this directory for the bill of materials, chassis drawings, wiring diagrams, assembly notes, sensor calibration, and any microcontroller firmware. Keep the ROS 2 host-side driver in [amr_hardware](../src/amr_hardware/).

Robot dimensions and sensor positions are in one file, [robot_geometry.yaml](../src/amr_hardware/config/robot_geometry.yaml). Change them only there.

Record vehicle width, wheel radius, wheel separation or wheelbase as applicable, camera and IMU alignment, encoder calibration, and the obstacle sensor mounting. Record the hardware and firmware versions used during tests.

## Contents

| Folder | What |
|---|---|
| [pi_setup](pi_setup/) | Reproduce the robot Pi software setup (Picamera2, LD06 driver, UART, serial permissions) |
| [esp32_firmware](esp32_firmware/) | ESP32 firmware: BMI160 IMU over USB serial (encoders and motors to follow) |
| [tools](tools/) | Live browser viewers for the camera, LiDAR and IMU (bench testing only) |
| [calibration](calibration/) | Printable 9x6 inner-corner, 25 mm chessboard for camera calibration |

## Measured so far (real robot, 2026-12-21)

| Item | Value | Status |
|---|---|---|
| Camera | IMX219 on CSI, 640x480 at 30 Hz through `vision_camera` | Working; calibration and mount pose not done |
| LD06 LiDAR | `/dev/ttyAMA0`, 230400 baud, `/scan` at 10 Hz, ~456 points | Working; mount yaw -90 deg measured, position in robot_geometry.yaml |
| IMU | GY-BMI160 at I2C 0x69 on the ESP32, `/imu/data` at 200 Hz | Working; position in robot_geometry.yaml, 180 deg about Y; yaw sign not yet checked by rotation |
| ESP32 | ESP32-D0WD rev 1.0, 4 MB flash, CP2102 USB (`/dev/ttyUSB0`) | Firmware 0.1.0-imu |

## Next steps (in order)

Each step builds on the previous one. Owners to be agreed by the team.

1. **IMU yaw sign.** Run `imu_bench.launch.py` and `hardware/tools/imu_view.py`, turn the robot 90 deg
   left by hand: the heading must read about +90 deg. If it reads -90, fix the mount rotation in
   `robot_geometry.yaml`. Also check the SCL/SDA pull-up voltage is 3.3 V.
2. **Encoders.** Add encoder counting to the ESP32 firmware (motors still unpowered), publish
   `/joint_states`, turn each wheel by hand to check direction and counts, then measure ticks per
   wheel revolution. Measure wheel radius and wheel separation on the real robot.
3. **Motors.** Add motor control with a command timeout (motors stop if the Pi goes quiet). First
   tests with the wheels off the ground, low speed. Then compare odometry with a measured distance.
4. **Camera.** Decide focus, mount the camera, measure its tilt into `robot_geometry.yaml`,
   then calibrate with `hardware/calibration/chessboard_9x6_25mm_A4.pdf` (print at 100 %, check
   the 100 mm line) and `calibrate_vision`.
5. **LiDAR.** Measure the real x/z of the LD06 (`robot_geometry.yaml`)
   and test detection against the real obstacles.
6. **Control branch.** Done on this branch: the LQR solver, motor model and voltage feedforward were
   taken into `src/amr_control`. The branch itself is unchanged.
7. **Full tasks.** Lane following (10 m), then the two-lane obstacle task, with lane changes
   triggered only by live sensor detection.
