"""Task logic: follow the lane, change lane when an obstacle blocks it, stop at the end.

Every decision uses what the sensors report now. There is no obstacle position, no
planned number of lane changes and no fixed order of left and right. The only course
facts are in the configuration: lane count, lane spacing and course length.
"""

from dataclasses import dataclass, field
from enum import IntEnum
import math


class State(IntEnum):
    WAITING = 0
    FOLLOW = 1
    CHANGE = 2
    HOLD = 3
    FINISHED = 4


CLEAR, BLOCKED = 1, 2


@dataclass(frozen=True)
class PlannerConfig:
    lane_count: int = 2
    lane_spacing: float = 0.40
    start_lane: int = 0
    course_length: float = 10.0
    finish_overrun: float = 0.15        # drive this far past the line, then stop
    speed: float = 0.25
    needs_obstacle_sensing: bool = True
    front: float = 0.207                # rear axle to front edge of the robot
    change_length: float = 1.10         # longest distance used to move to the next lane
    min_change_length: float = 1.10     # used when the obstacle is only seen at min_change_clearance
    trigger_clearance: float = 1.25     # change lane when the obstacle is this close
    min_change_clearance: float = 0.80  # closer than this there is no room to change
    target_clear_distance: float = 1.60 # free length needed in the lane we move to
    pass_margin: float = 0.50           # the lane we move to is free this much further than the obstacle
    stop_clearance: float = 0.25        # emergency stop during a change
    min_visible: float = 0.40           # stop if less than this is observed ahead
    settle_y: float = 0.05              # a change is complete inside these errors
    settle_heading: float = 0.13
    settle_lane_probability: float = 0.60
    settle_camera_distance: float = 0.30
    confirm_distance: float = 0.50      # stop if the change is not confirmed by then

    def __post_init__(self):
        if (self.lane_count < 1 or not 0 <= self.start_lane < self.lane_count or
                min(self.lane_spacing, self.course_length, self.speed, self.change_length, self.min_change_length) <= 0 or
                not 0 < self.stop_clearance < self.min_change_clearance < self.trigger_clearance):
            raise ValueError("invalid planner configuration")


@dataclass(frozen=True)
class Position:
    valid: bool
    x: float = 0.
    y: float = 0.
    heading: float = 0.
    lane_probability: tuple = ()
    since_camera: float = 0.
    reason: str = ""


@dataclass(frozen=True)
class LaneView:
    state: int
    clearance: float        # infinity when nothing is there
    clear_distance: float


@dataclass(frozen=True)
class Plan:
    state: State
    lane: int
    target_lane: int
    x_start: float
    length: float
    y_from: float
    y_to: float
    speed: float
    x_stop: float
    reason: str = ""


@dataclass
class Planner:
    config: PlannerConfig = field(default_factory=PlannerConfig)

    def __post_init__(self):
        self.lane = self.target = self.config.start_lane
        self.started = self.finished = self.crossed = False
        self.length = self.config.change_length  # of the current lane change
        self.x_change = 0.
        self.changes = 0

    @property
    def finish_x(self):
        return self.config.course_length+self.config.finish_overrun

    def start(self, position, lanes):
        """Returns why the robot cannot start, or an empty string."""
        if self.started:
            return "already started"
        if position is None or not position.valid:
            return position.reason if position else "no position on the track yet"
        if self.config.needs_obstacle_sensing and lanes is None:
            return "no obstacle sensing yet"
        self.started = True
        # Trust the lane the filter found, in case the robot was put in another one.
        if position.lane_probability:
            self.lane = self.target = max(range(self.config.lane_count), key=position.lane_probability.__getitem__)
        return ""

    def stop(self):
        self.started = False

    def step(self, position, lanes):
        """``lanes`` is one LaneView per lane, or None when the LiDAR result is missing."""
        if not self.started:
            return self.plan(State.WAITING, 0., "press start")
        if self.finished:
            return self.plan(State.FINISHED, 0.)
        if position is not None and position.valid:
            self.crossed = self.crossed or position.x >= self.config.course_length
        elif self.crossed:  # the tape ends behind the line, so the position may get lost there
            self.finished = True
            return self.plan(State.FINISHED, 0., "finished, crossed the line")
        if position is None or not position.valid:
            return self.plan(State.HOLD, 0., position.reason if position else "no position on the track")
        if position.x >= self.finish_x-.05:  # it may stop a little short
            self.finished = True
            return self.plan(State.FINISHED, 0., f"finished after {position.x:.2f} m")
        if lanes is None:
            if self.config.needs_obstacle_sensing:
                return self.plan(State.HOLD, 0., "no fresh LiDAR result")
            lanes = [LaneView(CLEAR, math.inf, math.inf)]*self.config.lane_count
        lanes = [self.on_course(position, lane) for lane in lanes]
        return self.change(position, lanes) if self.target != self.lane else self.follow(position, lanes)

    def on_course(self, position, view):
        """Walls and people behind the finish line are not obstacles."""
        room = self.finish_x-position.x-self.config.front
        beyond = math.isinf(view.clearance) or view.clearance > room
        return LaneView(CLEAR if beyond and view.state == BLOCKED else view.state,
                        math.inf if beyond else view.clearance,
                        math.inf if view.clear_distance >= room else view.clear_distance)

    def follow(self, position, lanes):
        cfg, own = self.config, lanes[self.lane]
        # A close return stops the robot before the Bayes filter is sure about it.
        blocked = own.state == BLOCKED or own.state != CLEAR and own.clearance <= cfg.min_change_clearance
        if blocked and own.clearance <= cfg.trigger_clearance:
            target = self.free_neighbour(lanes)
            if target is not None and own.clearance >= cfg.min_change_clearance:
                # Use the room there is: a longer change turns less, so the camera keeps the lane in view.
                free = min(lanes[target].clearance, lanes[target].clear_distance)
                spare = min(own.clearance-cfg.min_change_clearance, free-cfg.target_clear_distance)
                self.length = min(cfg.change_length, cfg.min_change_length+spare)
                self.target, self.x_change = target, position.x
                side = "left" if target > self.lane else "right"
                return self.plan(State.CHANGE, cfg.speed, f"obstacle {own.clearance:.2f} m ahead, moving {side}")
            # Stop where a lane change is still possible, in case the other lane becomes free.
            reason = "no free lane beside the obstacle" if target is None else "too close to the obstacle"
            return self.plan(State.HOLD, cfg.speed, reason,
                             position.x+max(own.clearance-cfg.min_change_clearance-.05, 0.))
        if not blocked and own.clear_distance < cfg.min_visible:
            return self.plan(State.HOLD, 0., "the lane ahead is not visible to the LiDAR")
        return self.plan(State.FOLLOW, cfg.speed)

    def free_neighbour(self, lanes):
        """The neighbour lane that is free for the longest distance, or None."""
        options = [(min(lanes[i].clearance, lanes[i].clear_distance), i) for i in (self.lane-1, self.lane+1)
                   if 0 <= i < len(lanes)]
        needed = max(self.config.target_clear_distance, lanes[self.lane].clearance+self.config.pass_margin)
        options = [(free, i) for free, i in options if free >= needed]
        return max(options)[1] if options else None

    def change(self, position, lanes):
        cfg = self.config
        travelled = position.x-self.x_change
        if lanes[self.target].state != CLEAR and lanes[self.target].clearance < cfg.stop_clearance:
            return self.plan(State.HOLD, 0., "obstacle in the lane being entered")
        settled = (travelled >= self.length and
                   abs(position.y-self.target*cfg.lane_spacing) < cfg.settle_y and
                   abs(position.heading) < cfg.settle_heading and
                   position.since_camera <= cfg.settle_camera_distance and
                   (not position.lane_probability or
                    position.lane_probability[self.target] >= cfg.settle_lane_probability))
        if settled:
            self.lane = self.target
            self.changes += 1
            return self.follow(position, lanes)
        if travelled > self.length+cfg.confirm_distance:
            return self.plan(State.HOLD, 0., "the camera has not confirmed the new lane")
        return self.plan(State.CHANGE, cfg.speed)

    def plan(self, state, speed, reason="", x_stop=None):
        cfg, changing = self.config, self.target != self.lane
        return Plan(state, self.lane, self.target, self.x_change if changing else 0.,
                    self.length if changing else 0., self.lane*cfg.lane_spacing, self.target*cfg.lane_spacing,
                    speed, self.finish_x if x_stop is None else min(x_stop, self.finish_x), reason)
