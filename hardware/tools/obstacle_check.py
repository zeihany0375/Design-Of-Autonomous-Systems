#!/usr/bin/env python3
"""Show in one line what the robot thinks of each lane: free or blocked, and how far away the box is.

Needs `ros2 launch amr_bringup robot.launch.py task:=task2` running. Sends nothing to the robot.
Distances are from the front of the robot (the lens). A new line is kept whenever a lane changes state.
"""

import time

from amr_msgs.msg import LaneOccupancy
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

STATES = ["cannot see", "FREE", "BLOCKED"]


def describe(lane, count):
    side = {0: "RIGHT", count-1: "LEFT"}.get(lane.lane, "MIDDLE") if count > 1 else "MY"
    where = (f"box at {lane.clearance_m:.2f} m" if lane.clearance_valid
             else f"free for {lane.clear_distance_m:.1f} m")
    return f"{side} lane {STATES[lane.state]:10} {where:15}"


class ObstacleCheck(Node):
    def __init__(self):
        super().__init__("obstacle_check")
        self.states, self.heard = None, None
        self.create_subscription(LaneOccupancy, "/lane_occupancy", self.read, 5)
        self.create_timer(1., self.watch)

    def show(self, text, states):
        print(("\n" if states != self.states and self.states is not None else "\r")+f"{text:100}", end="", flush=True)
        self.states = states

    def read(self, msg):
        self.heard = time.monotonic()
        if not msg.valid:
            return self.show(f"No result: {msg.reason}. Is the camera seeing the lane?", ())
        self.show(" | ".join(describe(lane, len(msg.lanes)) for lane in reversed(msg.lanes)),
                  tuple(lane.state for lane in msg.lanes))

    def watch(self):
        if self.heard is None or time.monotonic()-self.heard > 1.5:
            self.show("No LiDAR result. Is robot.launch.py running with task:=task2?", None)


def main():
    rclpy.init()
    try:
        rclpy.spin(ObstacleCheck())
    except (KeyboardInterrupt, ExternalShutdownException):
        print()


if __name__ == "__main__":
    main()
