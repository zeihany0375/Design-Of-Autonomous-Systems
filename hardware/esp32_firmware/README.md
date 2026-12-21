# ESP32 firmware (`mct443s_esp32`)

Stage 1: reads the GY-BMI160 IMU (I2C, SDA = GPIO21, SCL = GPIO22) at 200 Hz and streams it to
the Raspberry Pi over the ESP32's USB port (CP2102, 460800 baud). Encoders and motors are not
implemented yet: this firmware never drives a motor pin.

On the Pi, `ros2 launch mct443s_hardware imu_bench.launch.py` starts the `esp32_bridge` node
(publishes `sensor_msgs/Imu` on `/imu/data`, frame `imu_link`) and the `base_link -> imu_link`
mounting TF.

## Build and flash (on the Pi, ESP32 on USB)

Arduino CLI with the Espressif core `esp32:esp32@4.0.0`, board `esp32:esp32:esp32` (ESP32-D0WD).
Install both with `bash hardware/pi_setup/setup_pi.sh --esp32` (about 2 GB download; puts
`arduino-cli` in `~/mct443s_ws/tools`). On a laptop, install Arduino CLI or Arduino IDE 2,
add the board URL `https://espressif.github.io/arduino-esp32/package_esp32_index.json`, install
core version 4.0.0 and select "ESP32 Dev Module".

The original IMU test program that was on the board is backed up outside the repository
(team member's laptop and the robot Pi, `~/mct443s_ws/esp32_backups`) with its restore command.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 --output-dir /tmp/fw_build hardware/esp32_firmware/mct443s_esp32
arduino-cli upload  --fqbn esp32:esp32:esp32:UploadSpeed=230400 -p /dev/ttyUSB0 \
    --input-dir /tmp/fw_build hardware/esp32_firmware/mct443s_esp32
```

Use 230400 for uploads: long transfers at higher speeds stalled on our board's USB link.

## Serial protocol

One ASCII line per message, `$...*HH` where `HH` is the XOR of all characters between `$` and `*`:

| Line | Meaning |
|---|---|
| `$IMU,seq,t_us,ax,ay,az,gx,gy,gz*HH` | Raw counts in the IMU's own axes; `t_us` = ESP32 `micros()` at the read |
| `$INFO,fw=...,chip=0xD1,addr=0x69,odr_hz=200,acc_lsb_per_g=8192,gyr_lsb_per_dps=65.6*HH` | Sent at boot and after each IMU (re)initialisation |
| `$STAT,uptime_ms,samples,i2c_errors,reinits,imu_ok*HH` | Every second |
| `$ERR,text*HH` | e.g. `imu_not_found_on_i2c`; the firmware retries the IMU every 0.5 s |

## Bench results (2026-12-21, robot still on a table)

`/imu/data` at 200.1 Hz, stamp steps 4.84–5.17 ms, receive delay median 0.45 ms, no lost lines;
gravity reads +9.78 m/s² upward in `base_link`. Gyro bias about 0.5 deg/s (removed by
`state_estimation` while stationary). Not yet verified: yaw sign with a physical rotation.
