"""Stands in for robot.launch.py in the test of the control page: a robot that drives straight."""

import signal
import sys

from amr_msgs.msg import LaneInfo, TaskState, TrackState
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

arguments = dict(word.split(":=") for word in sys.argv[1:])
speed, goal = float(arguments["speed"]), float(arguments.get("distance", 10.))
fails = "max_braking=9" in arguments.get("tune", "")  # loses its position on the way


def leave(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGINT, leave)
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node = rclpy.create_node("fake_robot")
track, task, lane = (node.create_publisher(kind, name, 10) for kind, name in (
    (TrackState, "/track_state"), (TaskState, "/task_state"), (LaneInfo, "/lane_info")))
x, state, count = 0., TaskState.WAITING, 0


def start(_, response):
    global state
    state = TaskState.FOLLOW
    response.success, response.message = True, "started"
    return response


def step():
    global x, state, count
    count += 1
    valid = count > 10 and not (fails and x > .3)
    if state == TaskState.FOLLOW and valid:
        x = min(x+speed*.05, goal)
        if x >= goal:
            state = TaskState.FINISHED
    track.publish(TrackState(valid=valid, x_m=x, reason="" if valid else "no odometry"))
    task.publish(TaskState(state=state, distance_m=x))
    lane.publish(LaneInfo(valid=valid))


node.create_service(Trigger, "/start", start)
node.create_timer(.05, step)
print("[WARN] fake robot", flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
