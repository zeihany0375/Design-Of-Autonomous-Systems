#!/usr/bin/env bash
# Live course shortcut for the local workspace or a fresh extracted copy.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ ${1:-} != task1 && ${1:-} != task2 ]]; then
    echo 'Usage: bash demo.bash task1|task2 [run_course options]' >&2
    exit 2
fi
source /opt/ros/jazzy/setup.bash
if [[ ! -x install/mct443s_simulation/lib/mct443s_simulation/run_course ||
      ! -f install/mct443s_navigation/share/mct443s_navigation/package.xml ||
      ! -f install/mct443s_description/share/mct443s_description/package.xml ]]; then
    colcon build --base-paths src --packages-select mct443s_description mct443s_navigation mct443s_simulation
fi
source setup_integration.bash
for package in mct443s_description mct443s_simulation mct443s_navigation; do
    if [[ $(ros2 pkg prefix "$package") != "$PWD/install/$package" ]]; then
        echo "Wrong overlay for $package. Rebuild from this directory in a fresh Ubuntu terminal." >&2
        exit 1
    fi
done
exec ros2 run mct443s_simulation run_course "$@"
