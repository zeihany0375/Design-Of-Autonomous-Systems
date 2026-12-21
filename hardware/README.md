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

## Measured so far (real robot, 2026-12-21)

| Item | Value | Status |
|---|---|---|
| Camera | IMX219 on CSI, 640x480 at 30 Hz through `vision_camera` | Working; calibration and mount pose not done |
| LD06 LiDAR | `/dev/ttyAMA0`, 230400 baud, `/scan` at 10 Hz, ~456 points | Working; mount yaw -90 deg measured, x/z still CAD |
| IMU | GY-BMI160 at I2C 0x69 on the ESP32, `/imu/data` at 200 Hz | Working; mount x = -10.24 mm, y = 0, 180 deg about Y; yaw sign not yet checked by rotation |
| ESP32 | ESP32-D0WD rev 1.0, 4 MB flash, CP2102 USB (`/dev/ttyUSB0`) | Firmware 0.1.0-imu |
