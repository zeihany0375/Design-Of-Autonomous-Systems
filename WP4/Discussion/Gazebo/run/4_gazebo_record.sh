#!/usr/bin/env bash
# Run Gazebo, record the run to Results/Gazebo/recordings/<name>, then score it automatically.
# Press Ctrl+C once the robot has stopped after the finish line; scoring starts by itself.
# Usage: bash run/4_gazebo_record.sh <task 1|2> <run name> [extra launch arguments]
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
TASK="$1"; NAME="$2"
if [ -z "$TASK" ] || [ -z "$NAME" ]; then
    echo "Usage: bash run/4_gazebo_record.sh <task 1|2> <run name> [extra launch arguments]"; exit 1
fi
shift 2
if [ -e "$BAGS/$NAME" ]; then echo "$BAGS/$NAME already exists: choose another run name."; exit 1; fi
mkdir -p "$BAGS"
trap 'echo; echo "Stopping, waiting for the bag to close..."' INT    # Ctrl+C stops the launch, not this script
ros2 launch amr_control sim_task.launch.py task:="$TASK" headless:=false record:=true bag_dir:="$BAGS/$NAME" "$@"
trap - INT
python3 src/amr_control/tools/analyze_run.py "$BAGS/$NAME" --task "$TASK" --label "$*"
