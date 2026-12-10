"""Actuator protection (port of amrSim ``protect``).

Input: U = [V_R, V_L] [V] from the control law and the wheel speeds w = [w_R, w_L] [rad/s].
Output: protected U [V] and a flag that is True when U had to be changed (saturation).

1. Steering priority: if a wheel needs more than V_bat, both voltages are shifted by the excess.
   The steering difference V_R - V_L is kept; only a little speed is given up.
2. Clamp both voltages to +-V_bat.
3. Current band: |(U - k_e w) / R_a| <= I_stall, the driver current limit.
"""

from __future__ import annotations

import numpy as np

from .params import RobotParams


def protect(U: np.ndarray, w: np.ndarray, P: RobotParams) -> tuple[np.ndarray, bool]:
    """Apply steering priority, the battery limit and the current band; return (U, saturated)."""
    U_in = np.asarray(U, dtype=float)
    U = U_in.copy()
    if U.max() > P.V_bat:
        U = U - (U.max() - P.V_bat)
    if U.min() < -P.V_bat:
        U = U + (-P.V_bat - U.min())
    U = np.clip(U, -P.V_bat, P.V_bat)
    back_emf = P.k_e * np.asarray(w, dtype=float)
    U = np.minimum(np.maximum(U, back_emf - P.R_a * P.I_stall), back_emf + P.R_a * P.I_stall)
    return U, bool(np.any(np.abs(U - U_in) > 1e-9))
