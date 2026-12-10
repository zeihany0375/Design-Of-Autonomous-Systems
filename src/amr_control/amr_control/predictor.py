"""Latency compensator (port of amrSim ``predictState``) and time-stamped buffers.

The camera pose is old when it arrives (capture delay), and the command computed now only acts
after the actuation delay. The compensator predicts the state at the moment the new command acts:

1. Start from the camera pose [t_c, x_c, y_c, psi_c] at its own capture time t_c [s].
2. Dead-reckon to the newest encoder/IMU sample with the buffered samples [t, v, Omega]
   (m/s, rad/s), using the midpoint heading. Each sample covers the interval that ends at its time.
3. Euler-integrate the nominal model ``robot()`` through the actuation delay T_act [s] with the
   voltage commands already sent [t_issue, V_R, V_L].

No ground truth is used. Camera dropouts only make step 2 longer.
"""

from __future__ import annotations

import math

import numpy as np

from .feedforward import robot
from .params import RobotParams


class TimedBuffer:
    """Rows [t, values...] in time order; rows older than ``horizon`` [s] are dropped."""

    def __init__(self, width: int, horizon: float) -> None:
        self.horizon = horizon
        self.rows = np.zeros((0, width))

    def append(self, row: list[float]) -> None:
        """Add one row; the first value is its time stamp [s]."""
        self.rows = np.vstack([self.rows, row])

    def prune(self, t_now: float) -> None:
        """Forget rows older than t_now - horizon."""
        self.rows = self.rows[self.rows[:, 0] >= t_now - self.horizon]

    def __len__(self) -> int:
        return self.rows.shape[0]


def applied_command(commands: np.ndarray, t: float, T_act: float) -> np.ndarray:
    """Voltage [V_R, V_L] acting at time t [s]: newest command issued at least T_act [s] earlier."""
    active = np.nonzero(commands[:, 0] + T_act <= t + 1e-9)[0] if len(commands) else []
    if len(active) == 0:
        return np.zeros(2)
    return commands[active[-1], 1:3].copy()


def predict_state(
    camera_pose: np.ndarray,
    encoder: np.ndarray,
    commands: np.ndarray,
    P: RobotParams,
    t_now: float,
    T_act: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Predicted [x, y, psi, v, Omega] at t_now + T_act, and the pose [t, x, y, psi] at the newest sample."""
    x, y, psi = (float(value) for value in camera_pose[1:4])
    t = float(camera_pose[0])
    for t_i, v_i, omega_i in encoder[encoder[:, 0] > t + 1e-12]:
        h = t_i - t
        psi_mid = psi + omega_i * h / 2  # chord direction of the arc driven in this interval
        x, y, psi = x + v_i * math.cos(psi_mid) * h, y + v_i * math.sin(psi_mid) * h, psi + omega_i * h
        t = float(t_i)
    pose_at_encoder = np.array([t, x, y, psi])
    X = np.array([x, y, psi, encoder[-1, 1], encoder[-1, 2], 0.0, 0.0])
    t_end = t_now + T_act
    while t_end - t > 1e-9:
        h = min(P.Ts, t_end - t)
        X = X + h * robot(X, applied_command(commands, t, T_act), P)
        t += h
    return X[:5], pose_at_encoder
