#!/usr/bin/env bash
set -eo pipefail

# The sources are Gazebo Sim 8.15.0's Apache-2.0 SceneBroadcaster with
# steady_clock used for the GUI state publish interval.
plugin_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
vendor_paths="$(find /opt/ros/jazzy/opt -mindepth 3 -maxdepth 3 -type d -name pkgconfig | paste -sd ':' -)"
export PKG_CONFIG_PATH="$vendor_paths${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
if [[ "$(pkg-config --modversion gz-sim8)" != 8.15.0 ]]; then
    echo "The SceneBroadcaster source matches Gazebo Sim 8.15.0." >&2
    exit 1
fi

mkdir -p "$plugin_root/lib"
output="$plugin_root/lib/libgz-sim-scene-broadcaster-system.so"
temporary="$(mktemp -- "$output.XXXXXX")"
trap 'rm -f -- "$temporary"' EXIT
read -r -a gazebo_flags < <(pkg-config --cflags --libs gz-sim8)
c++ -O2 -shared -fPIC -Wl,-z,defs "$plugin_root/src/SceneBroadcaster.cc" "${gazebo_flags[@]}" -o "$temporary"
mv -- "$temporary" "$output"
