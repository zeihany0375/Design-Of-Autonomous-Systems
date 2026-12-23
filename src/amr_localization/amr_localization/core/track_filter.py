"""Where is the robot on the track? An extended Kalman filter corrected by the camera.

State: [x, y, heading, gyro_bias] in the track frame.
  x        distance along the course from the start line
  y        sideways position, positive left, zero at the centre of the rightmost lane
  heading  zero along the lanes, positive counterclockwise

Predict: wheel and gyro odometry moves the state and makes it less certain.
Correct: the camera sees the lane tape and corrects y, heading and the gyro bias.

x cannot be corrected by straight tape, because every place along it looks the same.
It stays pure odometry, and its uncertainty grows honestly with distance.

A camera image is about 30 to 100 ms old when it has been processed. The filter keeps a
short history, corrects the state at the time the image was taken, and then replays
the odometry that arrived since.

LaneBelief is a separate discrete Bayes filter that answers "which lane am I in?". All
lanes look alike, but a robot in the rightmost lane never sees a lane on its right.
"""

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class FilterConfig:
    lane_count: int = 2
    lane_spacing: float = 0.40
    start_lane: int = 0
    # Uncertainty at the start line, where a person places the robot.
    start_sigma_y: float = 0.06
    start_sigma_heading: float = 0.09
    start_sigma_bias: float = 0.01
    # Motion noise. Variances grow with distance driven and with time.
    distance_noise: float = 0.0009      # m^2 per m, along the direction of travel
    slip_noise: float = 0.0001          # m^2 per m, sideways
    heading_noise: float = 0.0012       # rad^2 per m
    heading_drift: float = 1e-5         # rad^2 per s
    bias_drift: float = 1e-7            # (rad/s)^2 per s
    # Camera noise. Larger than single-image scatter, because its errors repeat between images.
    center_sigma: float = 0.02          # m, at the look-ahead distance
    lane_heading_sigma: float = 0.035   # rad
    gate: float = 13.8                  # reject measurements this unlikely (chi-square, 2 values, 0.1 %)
    history_s: float = 0.6
    recover_after: int = 15             # consecutive rejections before the filter opens up again

    def __post_init__(self):
        positive = (self.lane_spacing, self.start_sigma_y, self.start_sigma_heading, self.start_sigma_bias,
                    self.center_sigma, self.lane_heading_sigma, self.gate, self.history_s)
        noise = (self.distance_noise, self.slip_noise, self.heading_noise, self.heading_drift, self.bias_drift)
        if (not np.isfinite(positive+noise).all() or min(positive) <= 0 or min(noise) < 0 or
                self.lane_count < 1 or not 0 <= self.start_lane < self.lane_count or self.recover_after < 1):
            raise ValueError("invalid track filter configuration")


@dataclass(frozen=True)
class Step:
    """State at one time, with the odometry step that led to it."""

    stamp: float
    mean: np.ndarray
    cov: np.ndarray
    motion: np.ndarray  # body-frame [forward, left, turn]
    dt: float


def predict(mean, cov, motion, dt, cfg):
    dx, dy, turn = motion
    middle = mean[2]+(turn-mean[3]*dt)/2
    c, s = np.cos(middle), np.sin(middle)
    new = mean+[c*dx-s*dy, s*dx+c*dy, turn-mean[3]*dt, 0.]
    f = np.eye(4)
    f[0, 2], f[1, 2] = -s*dx-c*dy, c*dx-s*dy
    f[:2, 3] = -f[:2, 2]*dt/2
    f[2, 3] = -dt
    distance = np.hypot(dx, dy)
    rotation = np.array([[c, -s], [s, c]])
    noise = np.zeros((4, 4))
    noise[:2, :2] = rotation @ np.diag([cfg.distance_noise, cfg.slip_noise])*distance @ rotation.T
    noise[2, 2] = cfg.heading_noise*distance+cfg.heading_drift*dt
    noise[3, 3] = cfg.bias_drift*dt
    return new, f @ cov @ f.T+noise


def expected_lane(mean, lane_y, lookahead):
    """Lane centre and direction the camera should report, with the Jacobian."""
    c, s = np.cos(mean[2]), np.sin(mean[2])
    center = (lane_y-mean[1]-lookahead*s)/c
    h = np.zeros((2, 4))
    h[0, 1] = -1/c
    h[0, 2] = -lookahead+center*s/c
    h[1, 2] = -1.
    return np.array([center, -mean[2]]), h


class LaneBelief:
    """Discrete Bayes filter over lane numbers."""

    SEEN_IF_THERE = 0.8       # a neighbour lane that exists is usually visible
    SEEN_IF_NOT_THERE = 0.02  # a neighbour lane that does not exist is almost never seen
    IMAGE_WEIGHT = 0.3        # images 30 ms apart are not independent evidence
    FLOOR = 1e-3              # never become completely sure

    def __init__(self, count, start):
        self.p = np.full(count, .1/max(count-1, 1))
        self.p[start] = .9 if count > 1 else 1.

    def move(self, lanes):
        """The robot crossed into the next lane (+1 is left)."""
        shifted = np.zeros_like(self.p)
        for lane, value in enumerate(self.p):
            shifted[np.clip(lane+lanes, 0, len(self.p)-1)] += value
        self.p = .95*shifted+.05*self.p

    def see(self, left_visible, right_visible):
        likelihood = np.ones(len(self.p))
        for lane in range(len(self.p)):
            for visible, exists in ((left_visible, lane+1 < len(self.p)), (right_visible, lane > 0)):
                seen = self.SEEN_IF_THERE if exists else self.SEEN_IF_NOT_THERE
                likelihood[lane] *= seen if visible else 1-seen
        self.p = self.p*likelihood**self.IMAGE_WEIGHT
        self.p = np.maximum(self.p/self.p.sum(), self.FLOOR)
        self.p /= self.p.sum()

    @property
    def lane(self):
        return int(np.argmax(self.p))


class TrackFilter:
    def __init__(self, config=FilterConfig()):
        self.config = config
        self.reset()

    def reset(self):
        cfg = self.config
        self.mean = np.array([0., cfg.start_lane*cfg.lane_spacing, 0., 0.])
        self.cov = np.diag([1e-4, cfg.start_sigma_y**2, cfg.start_sigma_heading**2, cfg.start_sigma_bias**2])
        self.history = deque()
        self.belief = LaneBelief(cfg.lane_count, cfg.start_lane)
        self.stamp = None
        self.driven = self.driven_at_camera = 0.
        self.accepted = self.rejected = self.rejected_in_a_row = self.disagreements = 0

    # ---------------------------------------------------------------- odometry
    def start(self, stamp):
        self.stamp = stamp
        self.history.append(Step(stamp, self.mean, self.cov, np.zeros(3), 0.))

    def add_odometry(self, stamp, motion):
        """Body-frame motion [forward, left, turn] since the previous call."""
        dt = stamp-self.stamp
        lane = self.nearest_lane
        motion = np.asarray(motion, float)
        self.mean, self.cov = predict(self.mean, self.cov, motion, dt, self.config)
        self.stamp = stamp
        self.driven += float(np.hypot(*motion[:2]))
        self.history.append(Step(stamp, self.mean, self.cov, motion, dt))
        while self.history[0].stamp < stamp-self.config.history_s:
            self.history.popleft()
        if self.nearest_lane != lane:
            self.belief.move(self.nearest_lane-lane)

    # ---------------------------------------------------------------- camera
    def add_lanes(self, stamp, lookahead, lanes):
        """Correct with [(centre, heading), ...] from one image, ordered left to right."""
        if not lanes or not self.history or not self.history[0].stamp <= stamp <= self.stamp+.05:
            return False
        steps = list(self.history)
        index = max(i for i, step in enumerate(steps) if step.stamp <= max(stamp, steps[0].stamp))
        mean, cov = steps[index].mean, steps[index].cov
        rest, rest_dt = None, 0.
        if index+1 < len(steps):  # the image lies between two odometry samples
            following = steps[index+1]
            part = (stamp-steps[index].stamp)/following.dt
            mean, cov = predict(mean, cov, following.motion*part, following.dt*part, self.config)
            rest, rest_dt = following.motion*(1-part), following.dt*(1-part)

        informative = self.update_belief(lookahead, lanes)
        corrected = self.correct(mean, cov, lookahead, lanes)
        if corrected is None:
            self.rejected += 1
            self.rejected_in_a_row += 1
            if self.rejected_in_a_row >= self.config.recover_after:
                self.open_up()
            return False
        mean, cov = corrected
        self.accepted += 1
        self.rejected_in_a_row = 0
        self.driven_at_camera = self.driven

        # Replay the odometry that arrived after the image was taken.
        replayed = [Step(stamp, mean, cov, np.zeros(3), 0.)]
        for offset, step in enumerate(steps[index+1:]):
            motion, dt = (rest, rest_dt) if offset == 0 else (step.motion, step.dt)
            mean, cov = predict(mean, cov, motion, dt, self.config)
            replayed.append(Step(step.stamp, mean, cov, motion, dt))
        self.history = deque(steps[:index+1]+replayed if steps[index].stamp < stamp and index+1 < len(steps)
                             else steps[:index]+[Step(steps[index].stamp, *corrected, steps[index].motion,
                                                      steps[index].dt)]+replayed[1:])
        lane = self.nearest_lane
        self.mean, self.cov = mean, cov
        if self.nearest_lane != lane:  # the correction itself crossed the middle between two lanes
            self.belief.move(self.nearest_lane-lane)
        if informative:
            self.check_lane()
        return True

    def correct(self, mean, cov, lookahead, lanes):
        """One Kalman update per seen lane, or None if the image does not fit the prediction."""
        cfg = self.config
        noise = np.diag([cfg.center_sigma**2, cfg.lane_heading_sigma**2])
        if len(lanes) > cfg.lane_count:  # tape beside the course, for example the second lane in Task 1
            def misfit(first):
                return sum(abs(lanes[first+i][0]-expected_lane(mean, (cfg.lane_count-1-i)*cfg.lane_spacing, lookahead)[0][0])
                           for i in range(cfg.lane_count))
            first = min(range(len(lanes)-cfg.lane_count+1), key=misfit)
            lanes = lanes[first:first+cfg.lane_count]
        options = []
        # Seen lanes are neighbours, so one number fixes which lane each of them is.
        for leftmost in range(len(lanes)-1, cfg.lane_count):
            error = sum(abs(center-expected_lane(mean, (leftmost-i)*cfg.lane_spacing, lookahead)[0][0])
                        for i, (center, _) in enumerate(lanes))
            options.append((error, leftmost))
        if not options:
            return None
        leftmost = min(options)[1]
        used = 0
        for i, measured in enumerate(lanes):
            z, h = expected_lane(mean, (leftmost-i)*cfg.lane_spacing, lookahead)
            innovation = np.asarray(measured, float)-z
            s = h @ cov @ h.T+noise
            if innovation @ np.linalg.solve(s, innovation) > cfg.gate:
                continue
            gain = np.linalg.solve(s, h @ cov).T
            residual = np.eye(4)-gain @ h
            mean = mean+gain @ innovation
            cov = residual @ cov @ residual.T+gain @ noise @ gain.T
            cov = (cov+cov.T)/2
            used += 1
        return (mean, cov) if used else None

    def open_up(self):
        """The camera keeps disagreeing, so trust the prediction less from now on."""
        extra = np.diag([0., .05**2, .1**2, 0.])
        self.cov = self.cov+extra
        self.history = deque([Step(self.stamp, self.mean, self.cov, np.zeros(3), 0.)])
        self.rejected_in_a_row = 0

    # ---------------------------------------------------------------- lane identity
    def update_belief(self, lookahead, lanes):
        """Returns False if the image says nothing about the lane number."""
        half = self.config.lane_spacing/2
        beside = [center*np.cos(heading)-lookahead*np.sin(heading) for center, heading in lanes]
        if min(abs(y) for y in beside) >= half:
            return False
        self.belief.see(any(y > half for y in beside), any(y < -half for y in beside))
        return True

    def check_lane(self):
        """Move y by whole lanes if the lane belief clearly contradicts it for a while."""
        wrong = self.belief.p.max() > .95 and self.belief.lane != self.nearest_lane
        self.disagreements = self.disagreements+1 if wrong else 0
        if self.disagreements < 10:
            return
        shift = np.array([0., (self.belief.lane-self.nearest_lane)*self.config.lane_spacing, 0., 0.])
        self.mean = self.mean+shift
        self.history = deque(Step(s.stamp, s.mean+shift, s.cov, s.motion, s.dt) for s in self.history)
        self.disagreements = 0

    @property
    def nearest_lane(self):
        return int(np.clip(np.floor(self.mean[1]/self.config.lane_spacing+.5), 0, self.config.lane_count-1))

    @property
    def distance_since_camera(self):
        return self.driven-self.driven_at_camera
