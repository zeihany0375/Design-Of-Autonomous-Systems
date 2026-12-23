"""One control step: position and path in, wheel speeds out."""

from dataclasses import dataclass
import math

import numpy as np

from .feedforward import feedforward
from .protection import protect


@dataclass(frozen=True)
class Limits:
    wheel_radius: float
    track_width: float
    max_wheel_speed: float = 25.0       # rad/s
    max_turn_rate: float = 2.0          # rad/s
    max_acceleration: float = 0.5       # m/s^2
    max_braking: float = 0.8            # m/s^2
    max_lateral_acceleration: float = 1.0
    actuation_delay: float = 0.03       # s from this command to the wheels
    # Motors at full voltage cannot steer. If the robot stays max_speed_lead behind its command for
    # lag_time and no longer speeds up, it has found its real top speed and drives at top_speed_share of it from then on.
    max_speed_lead: float = 0.10        # m/s
    lag_time: float = 0.25              # s
    top_speed_share: float = 0.92
    max_state_age: float = 0.20         # s, older positions stop the robot

    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()) or self.actuation_delay < 0 or min(
                v for k, v in vars(self).items() if k != "actuation_delay") <= 0:
            raise ValueError("robot size and limits must be positive")


@dataclass(frozen=True)
class Track:
    stamp: float
    valid: bool
    x: float
    y: float
    heading: float
    speed: float
    turn_rate: float


@dataclass(frozen=True)
class Command:
    speed: float = 0.
    turn_rate: float = 0.
    left: float = 0.            # wheel speed, rad/s
    right: float = 0.
    left_voltage: float = 0.    # feedforward, V
    right_voltage: float = 0.


def look_ahead_in_time(track, dt):
    """Where the robot will be when the command acts. Images and messages are always late."""
    middle = track.heading+track.turn_rate*dt/2
    return (track.x+track.speed*dt*math.cos(middle), track.y+track.speed*dt*math.sin(middle),
            track.heading+track.turn_rate*dt)


class MotionController:
    """``steering`` is PurePursuit or PathLqr. ``motor`` is a RobotParams for feedforward, or None."""

    def __init__(self, steering, limits, motor=None):
        self.steering, self.limits, self.motor = steering, limits, motor
        self.stop()

    def stop(self):
        self.last = Command()
        self.last_time = None
        self.lag = self.speed_before = self.acceleration = 0.
        self.top_speed = math.inf
        return self.last

    def step(self, now, track, path):
        lim = self.limits
        if track is None or path is None or not track.valid or not 0 <= now-track.stamp <= lim.max_state_age:
            return self.stop()
        dt = min(now-self.last_time, .1) if self.last_time is not None else 0.
        self.last_time = now
        if dt < 0:
            return self.stop()
        x, y, heading = look_ahead_in_time(track, now-track.stamp+lim.actuation_delay)
        speed = self.speed(x, dt, path)
        speed = self.keep_steering_reserve(speed, max(track.speed, 0.), dt)
        turn = self.steering.turn_rate(x, y, heading, speed, path) if speed > 0 else 0.
        half = lim.track_width/2
        most = min(lim.max_turn_rate, speed/half)  # no wheel turns backwards while driving forwards
        turn = min(max(turn, -most), most)
        # Steering has priority: slow down rather than turn less when a wheel is at its limit.
        turn = min(max(turn, -lim.max_wheel_speed*lim.wheel_radius/half), lim.max_wheel_speed*lim.wheel_radius/half)
        speed = min(speed, lim.max_wheel_speed*lim.wheel_radius-abs(turn)*half)
        left, right = (speed-turn*half)/lim.wheel_radius, (speed+turn*half)/lim.wheel_radius
        voltage = np.zeros(2)
        if self.motor is not None and speed > 0:
            a = (speed-self.last.speed)/dt if dt > 0 else 0.
            a = min(max(a, -lim.max_braking), lim.max_acceleration)
            self.acceleration += min(dt/.1, 1.)*(a-self.acceleration)
            # Turning acceleration is left to the wheel loop. Calculated from noisy positions, it made the
            # voltage jump by up to 14 V, and that disturbed the encoders (first LQR drive, 2026-12-23).
            voltage = protect(feedforward(self.motor, speed, self.acceleration, turn, 0.), np.array([right, left]), self.motor)[0]
        self.last = Command(speed, turn, left, right, float(voltage[1]), float(voltage[0]))
        return self.last

    def keep_steering_reserve(self, speed, measured, dt):
        lim = self.limits
        behind = speed > measured+lim.max_speed_lead
        if not behind or measured < .3:
            self.lag = 0.
        elif self.lag == 0.:
            self.lag, self.speed_before = dt, measured
        else:
            self.lag += dt
        if self.lag >= lim.lag_time:
            if measured-self.speed_before < .1*lim.lag_time:  # slower than 0.1 m/s^2
                self.top_speed = min(self.top_speed, lim.top_speed_share*measured)
            self.lag = 0.
        return min(speed, measured+lim.max_speed_lead, self.top_speed)

    def speed(self, x, dt, path):
        lim = self.limits
        remaining = path.x_stop-x
        if remaining <= .005:
            target = 0.
        else:
            curvature = abs(path.at(x)[2])
            target = min(path.speed, math.sqrt(2*lim.max_braking*remaining),
                         math.sqrt(lim.max_lateral_acceleration/max(curvature, 1e-6)))
        previous = self.last.speed
        speed = min(max(target, previous-lim.max_braking*dt), previous+lim.max_acceleration*dt)
        return 0. if target == 0. and speed < .02 else max(speed, 0.)
