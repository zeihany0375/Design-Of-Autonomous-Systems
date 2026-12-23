#!/usr/bin/env bash
# Score a real-robot run (no ground truth). See WP4/docs/hardware_kit.md for the test stages.
# Usage: bash run/6_score_robot.sh <run name in Results/Gazebo/recordings> [--straight] [--finish 10.0]
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
if [ -z "$1" ]; then echo "Usage: bash run/6_score_robot.sh <run name> [--straight]"; exit 1; fi
NAME="$1"; shift
python3 src/amr_control/tools/hw/score_hw_run.py "$BAGS/$NAME" "$@"
