#!/usr/bin/env bash
# Run the controller against the plant model in Python (no ROS, no Gazebo): task 1, task 2, latency sweep.
# Usage: bash WP4/run/2_offline_sim.sh
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
python3 src/amr_control/tools/offline_sim.py --task 1
python3 src/amr_control/tools/offline_sim.py --task 2
python3 src/amr_control/tools/offline_sim.py --sweep
echo "Expected: task 1 about 7.73 s, task 2 about 7.79 s, 0 contacts everywhere."
