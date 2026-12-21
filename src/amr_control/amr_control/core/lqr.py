"""LQR path tracking, and the discrete LQR solver from the WP04 controller.

Errors: e_y (sideways, m) and e_psi (heading, rad). Input: turn rate (rad/s).
  d e_y   / dt = v e_psi
  d e_psi / dt = turn rate - v * curvature
The gain is computed for several speeds, because sideways motion depends on speed.
Bryson's rule sets the weights: each one is 1 / (largest acceptable value)^2.
"""

import math

import numpy as np
from scipy.linalg import expm


def zoh(A, B, Ts):
    """Zero-order hold: expm([A B; 0 0] Ts) = [Ad Bd; 0 I]."""
    nx, nu = A.shape[0], B.shape[1]
    block = np.zeros((nx+nu, nx+nu))
    block[:nx, :nx], block[:nx, nx:] = A, B
    M = expm(block*Ts)
    return M[:nx, :nx], M[:nx, nx:]


def dlqr(Ad, Bd, Q, R):
    """Discrete LQR gain by Riccati iteration until the relative change is below 1e-13."""
    S = Q.copy()
    for _ in range(200000):
        K = np.linalg.solve(R+Bd.T @ S @ Bd, Bd.T @ S @ Ad)
        S_next = Q+Ad.T @ S @ (Ad-Bd @ K)
        S_next = (S_next+S_next.T)/2
        if np.linalg.norm(S_next-S, "fro") <= 1e-13*np.linalg.norm(S_next, "fro"):
            return np.linalg.solve(R+Bd.T @ S_next @ Bd, Bd.T @ S_next @ Ad)
        S = S_next
    raise RuntimeError("Riccati iteration did not converge: check the model parameters.")


class PathLqr:
    def __init__(self, period, allowed_e_y=0.02, allowed_e_psi_deg=4.0, allowed_turn_rate=0.6,
                 speeds=(.1, .2, .3, .45, .6, .8, 1., 1.4), max_e_y=0.10):
        if min(period, allowed_e_y, allowed_e_psi_deg, allowed_turn_rate, max_e_y) <= 0:
            raise ValueError("LQR limits must be positive")
        self.speeds, self.max_e_y = np.array(speeds), max_e_y
        Q = np.diag([allowed_e_y**-2, math.radians(allowed_e_psi_deg)**-2])*period
        R = np.array([[allowed_turn_rate**-2]])*period
        self.gains = np.array([dlqr(*zoh(np.array([[0., v], [0., 0.]]), np.array([[0.], [1.]]), period), Q, R)[0]
                               for v in speeds])

    def gain(self, speed):
        k = np.array([np.interp(speed, self.speeds, self.gains[:, i]) for i in range(2)])
        k[0] *= min(1., max(speed, 0.)/self.speeds[0])  # a robot standing still cannot move sideways
        return k

    def turn_rate(self, x, y, heading, speed, path):
        y_ref, heading_ref, curvature = path.at(x)
        slip = heading-heading_ref
        e_y = np.clip((y-y_ref)*math.cos(heading_ref), -self.max_e_y, self.max_e_y)
        e_psi = math.atan2(math.sin(slip), math.cos(slip))
        return float(speed*curvature-self.gain(speed) @ [e_y, e_psi])
