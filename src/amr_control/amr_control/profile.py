"""Velocity profile along the path (port of amrSim ``profileGen``).

Speed limit per sample: v_lim = min(v_max, r w_max / (1 + b |kappa| / 2), sqrt(a_lat / |kappa|)),
i.e. the cruise cap, the outer wheel at full voltage, and the lateral acceleration in curves.
A forward pass limits acceleration to min(a_max, 0.9 x the motor limit at the current speed);
a backward pass limits braking to a_max; the speed is 0 at the path end.
Inputs: path, parameters, start index i0 and start speed v0 [m/s] (a replan starts from the robot).
Outputs: v [m/s] and dv/ds [1/s] per path sample (central differences).
"""

from __future__ import annotations

import math

import numpy as np

from .params import RobotParams
from .path import Path

MIN_ACCELERATION = 0.05  # floor of the forward-pass acceleration so the profile never stalls [m/s^2]


def profile_gen(path: Path, P: RobotParams, i0: int = 0, v0: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """Speed v [m/s] and dv/ds [1/s] along the path, starting at sample i0 with speed v0."""
    n = len(path.x)
    ds = np.diff(path.s)
    abs_kappa = np.abs(path.kappa)
    v = np.minimum.reduce([
        np.full(n, P.v_max),
        P.r * P.w_max / (1 + P.b * abs_kappa / 2),
        np.sqrt(P.a_lat / np.maximum(abs_kappa, 1e-9)),
    ])
    v[i0] = v0
    v[-1] = 0.0
    for i in range(i0, n - 1):  # forward pass: what the motors can give at this speed
        a_motor = 2 * (P.k_t * ((P.V_bat - P.k_e * v[i] / P.r) / P.R_a - P.I_0) - P.T_rr) / (P.r * P.m_eq)
        a_allowed = max(min(P.a_max, 0.9 * a_motor), MIN_ACCELERATION)
        v[i + 1] = min(v[i + 1], math.sqrt(v[i] ** 2 + 2 * a_allowed * ds[i]))
    for i in range(n - 2, i0 - 1, -1):  # backward pass: brake in time
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * P.a_max * ds[i]))
    v[:i0] = v[i0]  # behind the robot: unused
    dvds = np.empty(n)
    dvds[1:-1] = (v[2:] - v[:-2]) / (path.s[2:] - path.s[:-2])
    dvds[0] = (v[1] - v[0]) / (path.s[1] - path.s[0])
    dvds[-1] = (v[-1] - v[-2]) / (path.s[-1] - path.s[-2])
    return v, dvds
