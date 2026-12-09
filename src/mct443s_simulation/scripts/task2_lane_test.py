#!/usr/bin/env python3
"""Exercise both sensor-triggered lane changes in Gazebo Task 2."""

import argparse
import json
import math
from dataclasses import dataclass

from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from task1_lane_test import Task1LaneTest, run_controller


LANE_SPACING = 0.40
CHANGE_LENGTH = 0.95
TRIGGER_CLEARANCE = 1.00
MIN_SWITCH_CLEARANCE = 0.85
MAX_LANE_HOLD_DISTANCE = 1.40
BRIEF_LANE_HOLD_DISTANCE = 0.20
FINISH_LANE_HOLD_DISTANCE = 1.50
LANE_REFRESH_CLEARANCE = 2.50
LANE_REFRESH_WEIGHT = 0.10
CLEAR = 1
BLOCKED = 2


@dataclass
class Obstacle:
    stamp: float
    state: int
    clearance: float | None


@dataclass
class LaneChange:
    x: float
    y: float
    heading: float
    start_offset: float

    @classmethod
    def from_observation(cls, pose, lane):
        heading = pose.yaw + lane.heading
        lookahead_x = pose.x + lane.lookahead * math.cos(pose.yaw) - lane.center * math.sin(pose.yaw)
        lookahead_y = pose.y + lane.lookahead * math.sin(pose.yaw) + lane.center * math.cos(pose.yaw)
        return cls(lookahead_x, lookahead_y, heading, 0.0).starting_at(pose)

    def starting_at(self, pose):
        _, lateral = self.coordinates(pose.x, pose.y)
        return LaneChange(
            pose.x + lateral * math.sin(self.heading),
            pose.y - lateral * math.cos(self.heading),
            self.heading,
            lateral,
        )

    def coordinates(self, x, y):
        dx, dy = x - self.x, y - self.y
        forward = dx * math.cos(self.heading) + dy * math.sin(self.heading)
        lateral = -dx * math.sin(self.heading) + dy * math.cos(self.heading)
        return forward, lateral

    def refresh_from_observation(self, pose, lane):
        current = self.starting_at(pose)
        observed = LaneChange.from_observation(pose, lane)
        heading_error = math.remainder(observed.heading - current.heading, 2.0 * math.pi)
        if abs(heading_error) > 0.12 or abs(observed.start_offset - current.start_offset) > 0.12:
            return self
        weight = LANE_REFRESH_WEIGHT
        return LaneChange(
            current.x + weight * (observed.x - current.x),
            current.y + weight * (observed.y - current.y),
            current.heading + weight * heading_error,
            0.0,
        )

    def offset(self, lateral):
        return LaneChange(
            self.x - lateral * math.sin(self.heading),
            self.y + lateral * math.cos(self.heading),
            self.heading,
            0.0,
        )

    def steering_target(self, pose, forward, target_offset):
        lookahead = forward + 0.36
        u = max(0.0, min(1.0, lookahead / CHANGE_LENGTH))
        blend = u*u*(3.0 - 2.0*u)
        lateral = self.start_offset + (target_offset - self.start_offset) * blend
        return self.body_target(pose, lookahead, lateral)

    def body_target(self, pose, forward, lateral):
        heading = self.heading
        wx = self.x + forward * math.cos(heading) - lateral * math.sin(heading) - pose.x
        wy = self.y + forward * math.sin(heading) + lateral * math.cos(heading) - pose.y
        return (
            wx * math.cos(pose.yaw) + wy * math.sin(pose.yaw),
            -wx * math.sin(pose.yaw) + wy * math.cos(pose.yaw),
        )


class Task2LaneTest(Task1LaneTest):
    def __init__(self, distance, speed):
        super().__init__(distance, speed, node_name="task2_lane_test")
        self.obstacle = None
        self.change = None
        self.lane_line = None
        self.lane_seen_at = 0.0
        self.lane_refresh_stamp = 0.0
        self.switches = 0
        self.corridor_cleared = True
        self.create_subscription(
            String, "/perception/dev/obstacle_info", self.read_obstacle, qos_profile_sensor_data
        )

    def read_obstacle(self, message):
        try:
            data = json.loads(message.data)
            header = data["header"]
            if header["frame_id"] != "base_footprint" or data["reason"] in (
                "stale scan", "invalid scan timestamp", "invalid scan metadata or transform"
            ):
                return
            stamp = header["stamp"]
            stamp_s = stamp["sec"] + stamp["nanosec"] * 1e-9
            clearance = float(data["nearest_clearance_m"]) if data["distance_valid"] else None
            if clearance is not None and not math.isfinite(clearance):
                return
            self.obstacle = Obstacle(stamp_s, int(data["corridor_state"]), clearance)
        except (AttributeError, KeyError, TypeError, ValueError):
            return

    def matching_lane(self, pose, line, offset):
        match = None
        min_error = 0.16
        for lane in self.lanes:
            x = pose.x + lane.lookahead * math.cos(pose.yaw) - lane.center * math.sin(pose.yaw)
            y = pose.y + lane.lookahead * math.sin(pose.yaw) + lane.center * math.cos(pose.yaw)
            _, lateral = line.coordinates(x, y)
            error = abs(lateral - offset)
            if error < min_error:
                match, min_error = lane, error
        return match

    def drive(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        pose = self.fresh_pose(now)
        obstacle = self.obstacle
        camera_fresh = (0.0 <= now - self.lane_stamp <= 0.25
                        and self.lane_reason != "stale camera input")
        if self.done:
            self.send()
            return
        if pose is None:
            self.hold("Waiting for valid odometry.")
            return
        if obstacle is None or not 0.0 <= now - obstacle.stamp <= 0.30:
            self.hold("Waiting for a fresh LiDAR result.")
            return

        if self.start is None:
            if not camera_fresh or not self.lanes:
                self.send()
                return
            self.start = pose
        travelled = self.progress(pose)
        remaining = self.distance - travelled
        if remaining <= 0.008:
            self.done = True
            self.send()
            self.set_mode(f"Reached {travelled:.2f} m by odometry with {self.switches} lane changes. Stopping.")
            return

        if obstacle.state == CLEAR:
            self.corridor_cleared = True
        if self.change is None:
            self.follow_lane(pose, obstacle, travelled, remaining, camera_fresh)
        else:
            self.follow_change(pose, travelled, remaining, camera_fresh)

    def hold(self, reason):
        self.send()
        if self.start is not None:
            self.set_mode(reason)

    def follow_lane(self, pose, obstacle, travelled, remaining, camera_fresh):
        if obstacle.state == 0:
            self.hold("Waiting for the LiDAR corridor to become observable.")
            return
        clearance = obstacle.clearance
        can_switch = self.switches < 2 and self.corridor_cleared
        min_clearance = MIN_SWITCH_CLEARANCE if can_switch else 0.40
        if obstacle.state == BLOCKED and (clearance is None or clearance < min_clearance):
            self.send()
            self.set_mode("Stopped because the obstacle is too close.")
            return

        lane = None
        if self.switches == 0 and camera_fresh:
            lane = min(self.lanes, key=lambda sample: abs(sample.center), default=None)
            if lane is not None:
                self.lane_line = LaneChange.from_observation(pose, lane)
        elif camera_fresh:
            lane = self.matching_lane(pose, self.lane_line, 0.0)
            if (lane is not None and lane.stamp > self.lane_refresh_stamp
                    and (obstacle.state == CLEAR or clearance >= LANE_REFRESH_CLEARANCE)):
                self.lane_line = self.lane_line.refresh_from_observation(pose, lane)
                self.lane_refresh_stamp = lane.stamp
        if lane is not None:
            self.lane_seen_at = travelled
        elif not self.can_hold_lane(obstacle, travelled, remaining):
            self.send()
            self.set_mode("Waiting for the camera to confirm the current lane.")
            return

        if can_switch and obstacle.state == BLOCKED and clearance <= TRIGGER_CLEARANCE:
            self.change = self.lane_line.starting_at(pose)
            self.corridor_cleared = False
            ordinal, direction = ("First", "left") if self.switches == 0 else ("Second", "right")
            self.set_mode(f"{ordinal} box detected at {clearance:.2f} m clearance. "
                          f"Switching {direction} after {travelled:.2f} m of travel.")
            self.follow_change(pose, travelled, remaining, camera_fresh)
        elif lane is not None and self.switches == 0:
            self.set_mode("Following the right lane.")
            self.steer(lane.lookahead, lane.center, remaining)
        else:
            if travelled > self.lane_seen_at:
                self.set_mode("Following the last confirmed lane center with odometry.")
            forward, _ = self.lane_line.coordinates(pose.x, pose.y)
            lookahead = 0.65 if self.switches == 0 else 0.36
            self.steer(*self.lane_line.body_target(pose, forward + lookahead, 0.0), remaining)

    def can_hold_lane(self, obstacle, travelled, remaining):
        if self.lane_line is None:
            return False
        gap = travelled - self.lane_seen_at
        if obstacle.state == CLEAR and gap <= BRIEF_LANE_HOLD_DISTANCE:
            return True
        if obstacle.state == BLOCKED:
            return gap <= MAX_LANE_HOLD_DISTANCE
        # The camera looks ahead of the robot and loses the paint at the end.
        return (self.switches == 2 and remaining <= FINISH_LANE_HOLD_DISTANCE
                and gap <= FINISH_LANE_HOLD_DISTANCE)

    def follow_change(self, pose, travelled, remaining, camera_fresh):
        change = self.change
        forward, lateral = change.coordinates(pose.x, pose.y)
        target_offset = LANE_SPACING if self.switches == 0 else -LANE_SPACING
        heading_error = abs(math.remainder(change.heading - pose.yaw, 2.0 * math.pi))
        if (forward >= CHANGE_LENGTH and abs(lateral - target_offset) < 0.05
                and heading_error < 0.13 and camera_fresh
                and self.matching_lane(pose, change, target_offset) is not None):
            self.lane_line = change.offset(target_offset)
            self.lane_seen_at = travelled
            self.change = None
            self.switches += 1
            direction, ordinal = ("Left", "first") if self.switches == 1 else ("Right", "second")
            self.set_mode(f"{direction} lane confirmed by camera. Continuing past the {ordinal} box.")
        elif forward > CHANGE_LENGTH + 0.5:
            self.send()
            self.set_mode("Stopped while waiting for the camera to confirm the target lane.")
            return

        self.steer(*change.steering_target(pose, forward, target_offset), remaining)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=0.22)
    args = parser.parse_args()
    if not 0.10 <= args.speed <= 0.30:
        parser.error("speed must be 0.10–0.30 m/s")
    run_controller(Task2LaneTest, distance=10.0, speed=args.speed)


if __name__ == "__main__":
    main()
