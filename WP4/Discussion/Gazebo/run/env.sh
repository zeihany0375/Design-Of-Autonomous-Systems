# Sourced by every WP04 run script (not run on its own).
# Loads ROS 2 Jazzy and the WP04 workspace, then moves to this Gazebo folder.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"      # this Gazebo folder
WS="$HOME/wp04_discussion_ws"                                 # colcon workspace (links to src/ packages)
BAGS="$REPO/../Results/Gazebo/recordings"                     # recorded Gazebo / robot runs go here
source /opt/ros/jazzy/setup.bash
if [ -f "$WS/install/setup.bash" ]; then source "$WS/install/setup.bash"; fi
cd "$REPO" || exit 1
