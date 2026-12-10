"""Actuator protection keeps the steering difference and respects the limits."""

import numpy as np

from amr_control.protection import protect


def test_protection_keeps_steering_difference_when_over_battery(P):
    U, saturated = protect(np.array([12.0, 9.0]), np.array([30.0, 30.0]), P)
    assert saturated
    assert U[0] - U[1] == np.float64(3.0)
    assert U.max() <= P.V_bat + 1e-12


def test_protection_leaves_feasible_command_unchanged(P):
    U_in = np.array([5.0, 4.0])
    w = (U_in - 0.3) / P.k_e  # current well inside the band
    U, saturated = protect(U_in, w, P)
    assert not saturated and np.array_equal(U, U_in)


def test_protection_respects_current_band(P):
    rng = np.random.default_rng(1)
    for _ in range(200):
        U, _ = protect(rng.uniform(-20, 20, 2), w := rng.uniform(-50, 50, 2), P)
        current = (U - P.k_e * w) / P.R_a
        assert np.all(np.abs(current) <= P.I_stall + 1e-9)
        assert np.all(np.abs(U) <= P.V_bat + 1e-9)
