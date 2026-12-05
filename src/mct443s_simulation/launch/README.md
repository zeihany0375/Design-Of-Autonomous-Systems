# Simulator launch

Place the simulator startup, robot spawning, and simulator-specific topic bridge setup here. Use the top-level launch package to combine these with the navigation nodes.

Expose the world and spawn pose as launch arguments so both tasks can use the same simulator launch. Start Gazebo under ROS launch, wait for the selected world to accept spawn requests, and resolve assets from the installed ROS packages. See the [simulation integration plan](../../../docs/simulation-plan.md) for the startup sequence.
