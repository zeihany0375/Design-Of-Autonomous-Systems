"""Is each lane free? Combines LiDAR scans with a Bayes filter.

The scan is moved into a frame that is centred on one lane and parallel to it. The
corridor test from obstacle.py then answers "blocked, clear or not visible" for that
lane, whatever the robot's own offset and heading are.

One scan can be wrong, so each lane keeps a probability of being occupied. It is stored
as log-odds: evidence for an obstacle adds, evidence for free space subtracts, and a
scan that cannot see the lane changes nothing.

No obstacle position is stored. When a lane is no longer blocked in the scans, its
probability falls again.
"""

from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from .obstacle import Config, State, inspect


REAR_MARGIN = .03  # m. Something at the rear right corner sticks out about 1 cm (drives of 2026-12-24)


@dataclass(frozen=True)
class OccupancyConfig:
    hit_log_odds: float = 1.5       # added by a clear obstacle return
    weak_log_odds: float = 0.4      # added by a return with few points
    free_log_odds: float = -0.8     # added when the lane is seen to be free
    min_log_odds: float = -1.5      # two clear returns after each other are enough for "blocked"
    max_log_odds: float = 3.0       # keeps the filter able to change its mind quickly
    blocked_probability: float = 0.75
    clear_probability: float = 0.25
    min_coverage: float = 0.6       # fraction of beams needed to call a stretch observed
    sure_points: int = 5            # this many echoes of one object are enough in a single scan ...
    sure_clearance: float = 0.3     # ... but not so close (m), where parts of the robot itself may show up
    clear_check_m: float = 1.2      # free stretch needed before a scan counts as "free"

    def __post_init__(self):
        if (not max(self.free_log_odds, self.min_log_odds) < 0 < min(self.hit_log_odds, self.weak_log_odds, self.max_log_odds) or
                not 0 < self.clear_probability < self.blocked_probability < 1 or
                not 0 < self.min_coverage <= 1 or self.clear_check_m <= 0):
            raise ValueError("invalid occupancy configuration")


@dataclass(frozen=True)
class LaneView:
    """What one scan shows about one lane."""

    strong: bool
    weak: bool
    clearance: float       # front edge to the nearest return, NaN if none
    clear_distance: float  # observed free distance ahead
    sure: bool = False     # no second scan needed


@dataclass(frozen=True)
class LaneResult:
    state: State
    probability: float
    clearance: float
    clear_distance: float


def lane_transform(rotation, origin, y, heading, lane_y):
    """Sensor pose in the frame of one lane (x along the lane, zero at the lane centre)."""
    c, s = np.cos(heading), np.sin(heading)
    turn = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    return turn @ rotation, turn @ np.asarray(origin, float) + [0., y-lane_y, 0.]


def remove_own_body(scan, rotation, origin, body):
    """Drop returns from the robot's own structure. Zero, because nothing is known behind it."""
    ranges = np.array(scan.ranges, dtype=float)
    angles = scan.angle_min + scan.angle_increment*np.arange(len(ranges))
    rays = np.column_stack((np.cos(angles), np.sin(angles))) @ np.asarray(rotation)[:, :2].T
    with np.errstate(invalid="ignore"):
        x, y = (np.asarray(origin) + rays*ranges[:, None])[:, :2].T
        own = (x > body.rear-REAR_MARGIN) & (x < body.front) & (y > body.right) & (y < body.left)
    ranges[own] = 0.
    return replace(scan, ranges=ranges)


def view_lane(scan, rotation, origin, y, heading, lane_y, corridor, config):
    """Look at one lane in one scan. Returns None if the scan is unusable."""
    evidence = inspect(scan, *lane_transform(rotation, origin, y, heading, lane_y), corridor)
    if not evidence.coverage:
        return None
    hits = [c for c in evidence.clusters if c.surface is not None]
    nearest = min(hits, key=lambda c: c.surface[0], default=None)
    clearance = max(0., nearest.surface[0]-corridor.front) if nearest else float("nan")
    seen = 0
    for fraction in evidence.coverage:
        if fraction < config.min_coverage:
            break
        seen += 1
    clear = corridor.horizon*seen/corridor.bands
    if nearest:
        clear = min(clear, clearance)
    sure = bool(nearest) and nearest.strong and nearest.count >= config.sure_points and clearance > config.sure_clearance
    return LaneView(any(c.strong for c in hits), bool(hits), clearance, clear, sure)


class LaneOccupancyFilter:
    def __init__(self, lane_count, config=OccupancyConfig()):
        self.config = config
        self.log_odds = np.zeros(lane_count)
        self.clear = [deque(maxlen=3) for _ in range(lane_count)]
        self.echo = [False]*lane_count

    def reset(self):
        self.log_odds[:] = 0.
        self.echo = [False]*len(self.echo)
        for recent in self.clear:
            recent.clear()

    def update(self, views):
        """Fuse one scan. ``views`` has one LaneView per lane."""
        cfg = self.config
        results = []
        for lane, view in enumerate(views):
            if view.sure:
                self.log_odds[lane] = max(self.log_odds[lane]+cfg.hit_log_odds, cfg.hit_log_odds)
            elif view.strong:
                self.log_odds[lane] += cfg.hit_log_odds
            elif view.weak:
                self.log_odds[lane] += cfg.weak_log_odds
            elif view.clear_distance >= cfg.clear_check_m:
                self.log_odds[lane] += cfg.free_log_odds
            self.log_odds[lane] = np.clip(self.log_odds[lane], cfg.min_log_odds, cfg.max_log_odds)
            probability = float(1./(1.+np.exp(-self.log_odds[lane])))
            state = (State.BLOCKED if probability >= cfg.blocked_probability else
                     State.CLEAR if probability <= cfg.clear_probability else State.UNKNOWN)
            self.clear[lane].append(view.clear_distance)  # median, so one bad scan does not brake the robot
            # An echo in one scan alone may be false, so the robot does not react to it yet.
            clearance = view.clearance if self.echo[lane] or view.sure else float("nan")
            self.echo[lane] = view.weak
            results.append(LaneResult(state, probability, clearance, float(np.median(self.clear[lane]))))
        return results


def lane_corridor(body, config_values):
    """Corridor as wide as the robot, centred on a lane."""
    half = (body.left-body.right)/2
    return Config(**dict(config_values, left=half, right=-half))
