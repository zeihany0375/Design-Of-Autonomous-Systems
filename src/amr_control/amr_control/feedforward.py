"""Robot dynamics and voltage feed-forward (ports of amrSim ``robot`` and ``feedforward``).

* ``robot(X, U, P)``: state derivative of the differential-drive robot with its DC motors.
  X = [x, y, psi, v, Omega, phi_R, phi_L] (m, m, rad, m/s, rad/s, rad, rad), U = [V_R, V_L] [V].
* ``feedforward(P, v, a, Omega, alpha)``: inverse dynamics, the voltages [V_R, V_L] [V] that give
  speed v [m/s], acceleration a [m/s^2], yaw rate Omega [rad/s] and yaw acceleration alpha [rad/s^2].
"""

from __future__ import annotations

import math

import numpy as np

from .params import RobotParams

FRICTION_SPEED = 0.5  # wheel speed scale of the tanh friction model [rad/s] (amrSim constant)


def wheel_speeds(P: RobotParams, v: float, omega: float) -> np.ndarray:
    """Wheel speeds [w_R, w_L] [rad/s] from body speed v [m/s] and yaw rate omega [rad/s]."""
    return np.array([v + P.b * omega / 2, v - P.b * omega / 2]) / P.r


def robot(X: np.ndarray, U: np.ndarray, P: RobotParams) -> np.ndarray:
    """State derivative (amrSim robot): Newton-Euler about the axle centre, COM ahead by d."""
    v, omega = X[3], X[4]
    w = wheel_speeds(P, v, omega)
    friction = np.tanh(w / FRICTION_SPEED)
    M = P.k_t * ((U - P.k_e * w) / P.R_a - P.I_0 * friction) - P.T_rr * friction  # wheel torque [N m]
    v_dot = ((M[0] + M[1]) / P.r + P.m * P.d * omega**2) / P.m_eq
    omega_dot = (P.b / (2 * P.r) * (M[0] - M[1]) - P.m * P.d * v * omega) / P.J_eq
    return np.array([v * math.cos(X[2]), v * math.sin(X[2]), omega, v_dot, omega_dot, w[0], w[1]])


def feedforward(P: RobotParams, v: float, a: float, omega: float, alpha: float) -> np.ndarray:
    """Voltages [V_R, V_L] [V] that produce the reference motion on the nominal model (amrSim feedforward)."""
    w = wheel_speeds(P, v, omega)
    friction = np.tanh(w / FRICTION_SPEED)
    S = P.r * (P.m_eq * a - P.m * P.d * omega**2)  # sum of wheel torques [N m]
    D = 2 * P.r / P.b * (P.J_eq * alpha + P.m * P.d * v * omega)  # difference of wheel torques [N m]
    M = np.array([S + D, S - D]) / 2 + P.T_rr * friction
    return P.R_a * (M / P.k_t + P.I_0 * friction) + P.k_e * w
