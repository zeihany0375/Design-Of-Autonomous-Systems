# Robot Pi setup

Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12. Everything lives in `~/mct443s_ws`.

```bash
bash hardware/pi_setup/setup_pi.sh            # no sudo
bash hardware/pi_setup/setup_pi.sh --system   # adds the UART overlay and dialout group (sudo, reboot)
bash hardware/pi_setup/setup_pi.sh --esp32    # adds arduino-cli + ESP32 core for flashing (~2 GB)
```

What it does and why:

| Step | Why |
|---|---|
| Picamera2 0.3.39 and helpers installed with `pip --target ~/mct443s_ws/pydeps --no-deps` | Ubuntu has no Picamera2 package. Installing into a private folder leaves system Python untouched. |
| `kms.py` placeholder | Picamera2 imports the Raspberry Pi OS `kms++` preview library at start-up. We run headless, so a stand-in that fails loudly if ever used is enough. |
| `env.sh` | Puts `pydeps` and the source-built libcamera Python bindings (`/usr/local/lib/python3/dist-packages`) on `PYTHONPATH`. Source it after the ROS setup files. |
| `ldlidar_stl_ros2` at commit `bf668a8`, plus `#include <pthread.h>` in `log_module.cpp` | Official LD06 driver; it does not compile with GCC 13 without that include. |
| `dtoverlay=uart0-pi5` in `/boot/firmware/config.txt` | Enables the UART on GPIO14/15 (pins 8/10) as `/dev/ttyAMA0` for the LD06. (`/dev/ttyAMA10` is the Pi 5 debug port, not the GPIO pins.) |
| `dialout` group | Needed to open `/dev/ttyAMA0` and the ESP32's `/dev/ttyUSB0` without sudo. |
| `--esp32`: arduino-cli + `esp32:esp32@4.0.0` | Builds and flashes the ESP32 firmware directly from the Pi, where the ESP32 is plugged in. |

Prerequisite already present on our Pi: libcamera v0.7.1 (Raspberry Pi fork) and rpicam-apps v1.12.0
built from source into `/usr/local`. Do not install Ubuntu's libcamera packages on top of it.

Tips:
- Set `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on the Pi when on a phone hotspot, so
  image and scan traffic stays on the Pi.
- Never connect or disconnect the camera ribbon while the Pi is powered.

## Bring-up launch files

```bash
ros2 launch amr_hardware lidar_bench.launch.py   # LD06 and its mounting TF
ros2 launch amr_hardware imu_bench.launch.py     # ESP32 IMU bridge and its mounting TF
ros2 launch amr_hardware vision_bench.launch.py  # camera and lane detection
```

Note: `setup_pi.sh` was written from the steps used on our Pi but has not yet been run end-to-end
on a fresh install.
