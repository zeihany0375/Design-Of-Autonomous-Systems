#!/usr/bin/env bash
# Score a Gazebo run that is already recorded in WP4/results/bags/<name>.
# Usage: bash WP4/run/5_analyze.sh <task 1|2> <run name> [label for runs.csv]
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
if [ -z "$1" ] || [ -z "$2" ]; then echo "Usage: bash WP4/run/5_analyze.sh <task 1|2> <run name> [label]"; exit 1; fi
python3 src/amr_control/tools/analyze_run.py "$BAGS/$2" --task "$1" --label "${3:-}"
