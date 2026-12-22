#!/usr/bin/env bash
# Build the controller and the team's robot/world packages, then run the 38 unit tests.
# Usage: bash WP4/run/1_build_and_test.sh
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
mkdir -p "$WS/src"
for pkg in amr_control mct443s_description mct443s_simulation; do
    [ -e "$WS/src/$pkg" ] || ln -s "$REPO/src/$pkg" "$WS/src/$pkg"   # link the package into the workspace once
done
cd "$WS" || exit 1
colcon build --symlink-install --packages-select amr_control mct443s_description mct443s_simulation || exit 1
colcon test --packages-select amr_control
colcon test-result --verbose
echo "Expected: 38 tests, 0 errors, 0 failures, 0 skipped."
