# Simulator launch

`simulation.launch.py` starts Gazebo Harmonic, spawns the robot, publishes its TF tree, and starts the ROS bridges. Use `world:=task1` or `world:=task2` for a track. The default world is `empty`. RViz is optional.

Run a complete autonomous course with `ros2 run mct443s_simulation run_course task1` or `ros2 run mct443s_simulation run_course task2`. `score_course.py` takes the same options:

| Option | Effect |
| --- | --- |
| `--tiles` | Grey gaps between floor tiles. The 0.60 m tile size is an estimate |
| `--start-offset 0.03` | Start 3 cm left of the lane centre |
| `--start-heading 3` | Start turned 3 degrees to the left |
| `--camera-delay 0.08` | Deliver each picture 80 ms late |

Lens distortion, the motors and the ESP32 are not simulated.

See the [Gazebo simulation guide](../../../docs/gazebo-simulation.md) for the build and launch commands.
