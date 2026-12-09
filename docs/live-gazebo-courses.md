# Run the live Gazebo courses

The course launcher starts Gazebo Harmonic, the simulated sensor bridges,
perception, M2 state estimation and the selected Gazebo test controller. The
controller starts after calibration. Press **Ctrl+C** to end the session.

## Build the integration workspace

Follow the [workspace build instructions](../README.md#build-the-workspace) from a single checkout of `main`. The build selects `mct443s_simulation` and its workspace dependencies `mct443s_description` and `mct443s_navigation`. In each course terminal, start from the checkout root and source Jazzy and the workspace.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 pkg executables mct443s_simulation
```

## Launch Task 1 or Task 2

Use these settings in each Ubuntu terminal that runs or monitors the course.
This same-host profile uses ROS 2 Jazzy, Gazebo Harmonic 8.15.0 and Fast DDS on WSL.

```bash
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_BUILTIN_TRANSPORTS='LARGE_DATA?max_msg_size=1MB&sockets_size=4MB&non_blocking=false'
export OPENBLAS_NUM_THREADS=1
export LP_NUM_THREADS=4
```

Run one course at a time. Add `--headless` for a run without a Gazebo window.

```bash
ros2 run mct443s_simulation run_course task1
ros2 run mct443s_simulation run_course task2
```

- Task 1 starts in the center of the straight lane and follows it for 10 m.
- Task 2 starts in the right lane, switches left at the first box, switches
  right at the second and stops at the finish. Both switches use a 1.00 m
  LiDAR clearance threshold measured from the front of the robot.
- M2 owns `/odom` and `odom → base_footprint`. Gazebo's actual pose is available
  for validation on Gazebo Transport at `/world/task1/pose/info` or
  `/world/task2/pose/info`. See the [sensor and TF reference](gazebo-simulation.md#simulator-interfaces).

## WSL run status

The integrated stack has operated live on the team's WSL setup. Earlier sessions encountered intermittent Fast DDS discovery failures and incomplete process cleanup. A separate bounded Fast DDS probe stopped at subscriber discovery before Gazebo started, and its processes exited cleanly. The combined checkout has no new recorded quantitative course-acceptance measurements. The figures below are from Member A's pinned-checkout runs.

## Optional WSL window fix

When the WSL wall clock jumps backward, Gazebo 8.15.0 can delay scene updates.
The optional local SceneBroadcaster uses monotonic time for those updates.
Building it requires the Gazebo Sim 8.15.0 SDK, `pkg-config`, `curl`, Python 3
and a C++ compiler.

```bash
plugin_dir="$HOME/.cache/mct443s/scene-clock"
bash src/mct443s_simulation/scripts/build_scene_clock_plugin.bash "$plugin_dir"
export MCT443S_SCENE_BROADCASTER="$plugin_dir/libgz-sim-scene-broadcaster-system.so"
ros2 run mct443s_simulation run_course task2
```

The setting applies to subsequent runs in that terminal. An explicit
`--scene-broadcaster` takes precedence.

## Historical pinned-checkout reproduction

The original course workspace paired simulation commit `54cb5c6cb83ec7e913b8e52b41fc7ed0d28b57a0` with the reviewed navigation commit `653afcd56160c73a37d0685c803d7ba2e9dfe065`. Use the following separate workspace to reproduce those runs.

```bash
reproduction_root="$(mktemp -d /tmp/mct443s-course-history.XXXXXX)"
git clone https://github.com/zeihany0375/Design-Of-Autonomous-Systems.git "$reproduction_root/simulation"
simulation_checkout="$reproduction_root/simulation"
cd "$simulation_checkout"
git switch --detach 54cb5c6cb83ec7e913b8e52b41fc7ed0d28b57a0
navigation_checkout="$reproduction_root/navigation"
course_ws="$reproduction_root/workspace"
git fetch origin 653afcd56160c73a37d0685c803d7ba2e9dfe065
git worktree add --detach "$navigation_checkout" 653afcd56160c73a37d0685c803d7ba2e9dfe065

mkdir -p "$course_ws/src"
for package in mct443s_description mct443s_simulation; do
  ln -s "$simulation_checkout/src/$package" "$course_ws/src/$package"
done
ln -s "$navigation_checkout/src/mct443s_navigation" "$course_ws/src/mct443s_navigation"

cd "$course_ws"
source /opt/ros/jazzy/setup.bash
rosdep check --from-paths src --ignore-src --rosdistro jazzy
colcon build --base-paths src --packages-up-to mct443s_simulation
source install/setup.bash
```

### Recorded results

Member A built the original integration packages in a fresh workspace with the pinned navigation revision.

- Task 1 completed 10.02 m in headless Gazebo with a maximum lateral error of 1.48 mm.
- Task 2 completed 10.02 m in the live Gazebo window with the optional scene plugin.
  The robot switched left and right at 0.99 m clearance and stopped in the right lane.
- Both runs received camera images and calibration, LiDAR, IMU and wheel feedback.
  The estimator published the only ROS `/odom` and provided `odom → base_footprint`.
