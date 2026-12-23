# Simulator launch

`simulation.launch.py` starts Gazebo Harmonic, spawns the robot, publishes its TF tree, and starts the ROS bridges. Use `world:=task1` or `world:=task2` for a track. The default world is `empty`. RViz is optional.

Run a complete autonomous course with `ros2 run mct443s_simulation run_course task1` or `ros2 run mct443s_simulation run_course task2`.

See the [Gazebo simulation guide](../../../docs/gazebo-simulation.md) for the build and launch commands.
