"""Voltage feedforward: the motor voltage that should produce a wanted motion (from WP04).

``feedforward(P, v, a, Omega, alpha)`` inverts the robot and motor model. It returns [V_R, V_L] [V]
for speed v [m/s], acceleration a [m/s^2], yaw rate Omega [rad/s] and yaw acceleration alpha [rad/s^2].
"""

from __future__ import annotations

import numpy as np

from .params import RobotParams

FRICTION_SPEED = 0.5  # wheel speed scale of the tanh friction model [rad/s] (amrSim constant)


def wheel_speeds(P: RobotParams, v: float, omega: float) -> np.ndarray:
    """Wheel speeds [w_R, w_L] [rad/s] from body speed v [m/s] and yaw rate omega [rad/s]."""
    return np.array([v + P.b * omega / 2, v - P.b * omega / 2]) / P.r


def feedforward(P: RobotParams, v: float, a: float, omega: float, alpha: float) -> np.ndarray:
    """Voltages [V_R, V_L] [V] that produce the reference motion on the nominal model (amrSim feedforward)."""
    w = wheel_speeds(P, v, omega)
    friction = np.tanh(w / FRICTION_SPEED)
    S = P.r * (P.m_eq * a - P.m * P.d * omega**2)  # sum of wheel torques [N m]
    D = 2 * P.r / P.b * (P.J_eq * alpha + P.m * P.d * v * omega)  # difference of wheel torques [N m]
    M = np.array([S + D, S - D]) / 2 + P.T_rr * friction
    return P.R_a * (M / P.k_t + P.I_0 * friction) + P.k_e * w
