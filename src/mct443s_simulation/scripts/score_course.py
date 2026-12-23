#!/usr/bin/env python3
"""Drive a course and score it with the true robot position from Gazebo.

Takes the same options as run_course. The true position is used for the score only. The
autonomy nodes never receive it.
"""

import json
import math
import os
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from amr_msgs.msg import TaskState, TrackState
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Transport
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from run_course import CourseLaunch, interrupt, parse_args

START_X, HALF_BOX = -5.0, 0.10
WHEEL_CENTER, WHEEL_WIDTH = 0.0919, 0.0317       # tyre centre from the robot's centre line, and tyre width
LANE, HALF_TAPE = 0.40, 0.0095


class Score(CourseLaunch):
    def __init__(self, workspace, course):
        super().__init__(workspace, course)
        self.truth, self.estimates, self.states = [], [], []
        os.environ["GZ_PARTITION"] = self.partition
        self.transport = Transport()
        self.transport.subscribe(Pose_V, f"/world/{course}/dynamic_pose/info", self.read_truth)
        self.create_subscription(TrackState, "/track_state", self.read_estimate, 50)

    def read_truth(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec*1e-9
        for pose in msg.pose:
            if pose.name == "auto_car":
                q = pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                # y = 0 at the centre of the starting lane, as in the track frame
                self.truth.append((t, pose.position.x-START_X, pose.position.y+(LANE/2 if self.course == "task2" else 0), yaw))

    def read_estimate(self, msg):
        self.estimates.append((msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, msg.x_m, msg.y_m, msg.heading_rad,
                               msg.valid))

    def on_task(self, msg):
        super().on_task(msg)
        self.states.append((msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, msg.state, msg.lane, msg.target_lane))

    def boxes(self, world_file):
        shift = LANE/2 if self.course == "task2" else 0.
        poses = [m.find("pose").text.split() for m in ElementTree.parse(world_file).findall("./world/model")
                 if "obstacle" in m.get("name")]
        return [(float(p[0])-START_X, float(p[1])+shift) for p in poses]

    def world_file(self, scene_broadcaster):
        path = super().world_file(scene_broadcaster)
        self.obstacles = self.boxes(path)
        return path

    def use_size(self):
        """Robot body, from the settings the nodes were started with."""
        body = self.settings["/**/lane_occupancy"]["ros__parameters"]
        self.front, self.rear, self.half_width = body["front"], body["rear"], body["left"]

    def result(self):
        truth = np.array(self.truth)
        truth = truth[(truth[:, 0] >= self.started_at) & (truth[:, 0] <= self.finished_at)]
        t, x, y, yaw = truth.T
        states = np.array(self.states, float)
        index = np.clip(np.searchsorted(states[:, 0], t)-1, 0, None)
        following = states[index, 1] == TaskState.FOLLOW
        lane = states[index, 2]
        off_center = np.abs(y-lane*LANE)[following]
        # A wheel is on the tape when its contact strip overlaps a tape strip.
        tapes = [LANE*(k-.5) for k in range(3 if self.course == "task2" else 2)]
        touching = np.zeros(len(t), bool)
        for side in (-1, 1):
            center = y+side*WHEEL_CENTER*np.cos(yaw)
            for tape in tapes:
                touching |= np.abs(center-tape) < WHEEL_WIDTH/2+HALF_TAPE
        changing = states[index, 1] == TaskState.CHANGE
        gaps = [min_gap(x, y, yaw, box, self.front, self.rear, self.half_width) for box in self.obstacles]
        crossed = t[x+self.front >= 10.]
        estimate = np.array(self.estimates, float)
        estimate = estimate[(estimate[:, 0] >= t[0]) & (estimate[:, 0] <= t[-1])]
        errors = [estimate[:, i]-np.interp(estimate[:, 0], t, v) for i, v in ((1, x), (2, y), (3, yaw))]
        return dict(
            course=self.course, finished=True, time_to_line_s=round(float(crossed[0]-self.started_at), 2) if len(crossed) else None,
            true_distance_m=round(float(x[-1]), 3), lane_changes=int(self.task.lane_changes),
            max_off_center_while_following_mm=round(float(off_center.max()*1000), 1),
            rms_off_center_while_following_mm=round(float(np.sqrt((off_center**2).mean())*1000), 1),
            wheel_on_tape_outside_lane_changes=bool((touching & ~changing).any()),
            obstacles_m=[(round(a, 2), round(b, 2)) for a, b in self.obstacles],
            smallest_gap_to_each_box_mm=[round(g*1000) for g in gaps],
            estimate_error_max=dict(x_mm=round(float(np.abs(errors[0]).max()*1000), 1),
                                    y_mm=round(float(np.abs(errors[1]).max()*1000), 1),
                                    heading_deg=round(float(np.degrees(np.abs(errors[2]).max())), 2)))


def min_gap(x, y, yaw, box, front, rear, half_width):
    """Smallest distance between the robot rectangle and a square box, 0 if they touch."""
    edge = np.linspace(-HALF_BOX, HALF_BOX, 21)
    side = np.full(21, HALF_BOX)
    outline = np.concatenate([np.column_stack(p) for p in ((edge, side), (edge, -side), (side, edge), (-side, edge))])+box
    dx, dy = outline[:, :1]-x, outline[:, 1:]-y
    forward, left = np.cos(yaw)*dx+np.sin(yaw)*dy, -np.sin(yaw)*dx+np.cos(yaw)*dy
    out_x = np.maximum(np.maximum(rear-forward, forward-front), 0)
    out_y = np.maximum(np.abs(left)-half_width, 0)
    return float(np.hypot(out_x, out_y).min())


def main():
    args = parse_args()
    args.exit_on_finish = args.headless = True
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        with TemporaryDirectory(prefix="mct443s-score-") as workspace:
            run = Score(Path(workspace), args.course)
            try:
                run.run(args)
                run.use_size()
                print(json.dumps(run.result(), indent=2), flush=True)
            finally:
                run.close()
    except (KeyboardInterrupt, RuntimeError, ValueError, OSError) as error:
        print(f"Run failed. {error}", flush=True)
        return 1
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
