#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -ne 1 ]; then
    echo "Usage: bash build_scene_clock_plugin.bash OUTPUT_DIRECTORY" >&2
    exit 2
fi

source /opt/ros/jazzy/setup.bash
if [ -d /opt/ros/jazzy/opt ]; then
    vendor_paths="$(find /opt/ros/jazzy/opt -mindepth 3 -maxdepth 3 -type d -name pkgconfig | paste -sd ':' -)"
    export PKG_CONFIG_PATH="$vendor_paths${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
fi
if [ "$(pkg-config --modversion gz-sim8)" != 8.15.0 ]; then
    echo "This patch builds against the Gazebo Sim 8.15.0 SDK." >&2
    exit 1
fi

python3 - "$1" <<'PY'
import os
from pathlib import Path
import shlex
import subprocess
import sys
from tempfile import TemporaryDirectory

output_dir = Path(sys.argv[1]).expanduser().resolve()
output_dir.mkdir(parents=True, exist_ok=True)
plugin = output_dir / "libgz-sim-scene-broadcaster-system.so"
source_url = "https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8_8.15.0/src/systems/scene_broadcaster"
with TemporaryDirectory(prefix="build-", dir=output_dir) as directory:
    scratch = Path(directory)
    for name in ("SceneBroadcaster.cc", "SceneBroadcaster.hh"):
        subprocess.run(
            ["curl", "--fail", "--silent", "--show-error", "--location",
             f"{source_url}/{name}", "--output", str(scratch / name)],
            check=True,
        )

    # A backward WSL clock correction stalls the wall-clock publish timer.
    source = scratch / "SceneBroadcaster.cc"
    text = source.read_text()
    if text.count("std::chrono::system_clock") != 3:
        raise SystemExit("Unexpected clock calls in the pinned SceneBroadcaster source")
    source.write_text(text.replace("std::chrono::system_clock", "std::chrono::steady_clock"))

    flags = shlex.split(subprocess.check_output(["pkg-config", "--cflags", "--libs", "gz-sim8"], text=True))
    temporary_plugin = scratch / "plugin.so"
    subprocess.run(
        ["c++", "-O2", "-shared", "-fPIC", "-Wl,-z,defs", str(source), *flags, "-o", str(temporary_plugin)],
        check=True,
    )
    os.replace(temporary_plugin, plugin)
print(plugin)
PY
