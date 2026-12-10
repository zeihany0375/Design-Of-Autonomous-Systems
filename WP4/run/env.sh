# Sourced by every WP04 run script (not run on its own).
# Loads ROS 2 Jazzy and the WP04 workspace, then moves to the repository root.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"   # repository root
WS="$HOME/wp04_ws"                                            # colcon workspace (links to src/ packages)
BAGS="$REPO/WP4/results/bags"                                 # recorded Gazebo / robot runs go here
source /opt/ros/jazzy/setup.bash
if [ -f "$WS/install/setup.bash" ]; then source "$WS/install/setup.bash"; fi
cd "$REPO" || exit 1
