#!/bin/bash
# Reproduce the robot Pi setup (Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy).
#
#   bash hardware/pi_setup/setup_pi.sh            # user-level steps only (no sudo)
#   bash hardware/pi_setup/setup_pi.sh --system   # also the two sudo steps (UART, dialout)
#   bash hardware/pi_setup/setup_pi.sh --esp32    # also arduino-cli + ESP32 core (~2 GB download)
# Flags can be combined.
#
# Safe to re-run. Works only inside ~/mct443s_ws; it never touches other workspaces.
# Prerequisite (already on our Pi, not done by this script): libcamera with Pi 5 support
# built from source into /usr/local (libcamera v0.7.1+rpt, rpicam-apps v1.12.0). Do not
# mix it with Ubuntu's libcamera packages.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$HOME/mct443s_ws"
PYDEPS="$WS/pydeps"
SYSTEM=0; ESP32=0
for arg in "$@"; do
    case "$arg" in
        --system) SYSTEM=1 ;;
        --esp32) ESP32=1 ;;
        *) echo "unknown option $arg"; exit 2 ;;
    esac
done
mkdir -p "$WS/src" "$PYDEPS"

echo "== 1. Picamera2 and helpers into $PYDEPS (no system packages changed)"
pip install --target "$PYDEPS" --no-deps picamera2==0.3.39 videodev2==0.0.4 piexif==1.1.3 \
    tqdm simplejpeg==1.10.1
# PiDNG has no aarch64 wheel; needs gcc and python3-dev headers.
pip install --target "$PYDEPS" --no-deps --no-build-isolation PiDNG==4.0.9
cp "$REPO/hardware/pi_setup/kms.py" "$PYDEPS/kms.py"

echo "== 2. $WS/env.sh (source it after the ROS setup files)"
cat > "$WS/env.sh" <<'EOF'
export PYTHONPATH="$HOME/mct443s_ws/pydeps:/usr/local/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
EOF

echo "== 3. LD06 LiDAR driver (ldlidar_stl_ros2) with the GCC 13 pthread fix"
LD="$WS/src/ldlidar_stl_ros2"
if [ ! -d "$LD" ]; then
    git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git "$LD"
    git -C "$LD" checkout bf668a8
fi
LOG="$LD/ldlidar_driver/src/logger/log_module.cpp"
if ! grep -q '^#include <pthread.h>' "$LOG"; then
    sed -i '18a #include <pthread.h>  // needed explicitly with GCC 13 (Ubuntu 24.04)' "$LOG"
fi

echo "== 4. Link the repo packages into the workspace and build"
PACKAGES="amr_msgs amr_perception amr_localization amr_planning amr_control amr_hardware amr_bringup"
for pkg in $PACKAGES; do
    [ -e "$WS/src/$pkg" ] || ln -s "$REPO/src/$pkg" "$WS/src/$pkg"
done
set +u; source /opt/ros/jazzy/setup.bash; set -u
cd "$WS"
colcon build --symlink-install --packages-select $PACKAGES
colcon build --packages-select ldlidar_stl_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release

if [ "$ESP32" = 1 ]; then
    echo "== ESP32 toolchain: arduino-cli in $WS/tools, Espressif core esp32:esp32@4.0.0 in ~/.arduino15"
    mkdir -p "$WS/tools"
    if [ ! -x "$WS/tools/arduino-cli" ]; then
        curl -sSL -o /tmp/arduino-cli.tgz \
            https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_ARM64.tar.gz
        tar -xzf /tmp/arduino-cli.tgz -C "$WS/tools" arduino-cli
        rm /tmp/arduino-cli.tgz
    fi
    ACLI="$WS/tools/arduino-cli"
    [ -f "$HOME/.arduino15/arduino-cli.yaml" ] || "$ACLI" config init > /dev/null
    "$ACLI" config set board_manager.additional_urls \
        https://espressif.github.io/arduino-esp32/package_esp32_index.json
    "$ACLI" core update-index
    "$ACLI" core install esp32:esp32@4.0.0
fi

if [ "$SYSTEM" = 1 ]; then
    echo "== 5. sudo: UART on GPIO14/15 for the LD06 and serial permissions"
    CFG=/boot/firmware/config.txt
    if ! grep -q '^dtoverlay=uart0-pi5' "$CFG"; then
        sudo cp "$CFG" "$CFG.bak-mct443s"
        printf '\n# MCT443s: LD06 LiDAR on GPIO14/15 (pins 8/10) -> /dev/ttyAMA0\n[all]\ndtoverlay=uart0-pi5\n' \
            | sudo tee -a "$CFG" > /dev/null
        echo "   config.txt updated (backup: $CFG.bak-mct443s). Reboot needed."
    fi
    sudo usermod -aG dialout "$USER"
    echo "   $USER added to dialout. Log out/in or reboot."
else
    echo "== Skipped sudo steps. Run with --system for the UART overlay and dialout group."
fi

echo "Done. In each new shell:"
echo "  source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash && source $WS/env.sh"
