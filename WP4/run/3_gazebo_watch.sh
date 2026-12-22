#!/usr/bin/env bash
# Open Gazebo with the window and watch one run. Nothing is saved. Stop with Ctrl+C.
# Usage: bash WP4/run/3_gazebo_watch.sh <task 1|2> [extra launch arguments, e.g. cam_delay:=0.15]
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
TASK="${1:-1}"; shift
ros2 launch amr_control sim_task.launch.py task:="$TASK" headless:=false "$@"
