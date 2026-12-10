"""Feed-forward is the exact inverse of the robot model."""

import numpy as np
import pytest

from amr_control.feedforward import feedforward, robot


@pytest.mark.parametrize("v, a, omega, alpha", [(0.5, 1.0, 0.2, 0.5), (1.4, 0.0, 0.36, -1.0), (0.2, -2.0, -0.5, 3.0)])
def test_feedforward_voltage_gives_reference_accelerations(P, v, a, omega, alpha):
    U = feedforward(P, v, a, omega, alpha)
    X = np.array([0.0, 0.0, 0.3, v, omega, 0.0, 0.0])
    X_dot = robot(X, U, P)
    assert X_dot[3] == pytest.approx(a, abs=1e-9)
    assert X_dot[4] == pytest.approx(alpha, abs=1e-9)


def test_feedforward_cruise_voltage_is_below_battery(P):
    U = feedforward(P, P.v_top, 0.0, 0.0, 0.0)
    assert np.all(U < P.V_bat)
