"""Path curvature against finite differences; velocity profile respects every limit."""

import numpy as np
import pytest

from amr_control.path import build_path, lane_change_segments
from amr_control.profile import profile_gen

SEGMENTS = np.array([0, -0.2, 0.1, 1, 1.0, 0, 0, 2, 0.8, 0.5, 0, 3, 1.2, 0.5, -0.4, 4, 2.0, 0.35, 0, 1, 0.7, 0, 0])


SINGLE_SEGMENTS = {  # one segment of each type, starting at (0, 0) with heading 0.3 rad
    "arc": [2, 1.5, 0.8, 0],
    "clothoid": [3, 2.0, 0.2, -0.6],
    "quintic": [4, 2.5, 0.4, 0],
}


@pytest.mark.parametrize("name", SINGLE_SEGMENTS)
def test_path_curvature_matches_heading_derivative(name):
    path = build_path(np.array([0.0, 0.0, 0.3, *SINGLE_SEGMENTS[name]]), 0.002)
    dpsi_ds = np.gradient(path.psi, path.s)
    assert np.max(np.abs(dpsi_ds[3:-3] - path.kappa[3:-3])) < 1e-3


@pytest.mark.parametrize("name", SINGLE_SEGMENTS)
def test_path_curvature_derivative_matches_finite_differences(name):
    path = build_path(np.array([0.0, 0.0, 0.3, *SINGLE_SEGMENTS[name]]), 0.002)
    dk_ds = np.gradient(path.kappa, path.s)
    assert np.max(np.abs(dk_ds[3:-3] - path.dkds[3:-3])) < 1e-3


def test_lane_change_ends_in_the_other_lane():
    path = build_path(lane_change_segments(0.0, -0.2, np.array([[1.0, 3.0, 0.4]]), 10.0), 0.005)
    assert abs(path.y[-1] - 0.2) < 1e-12 and abs(path.psi[-1]) < 1e-12 and abs(path.x[-1] - 10.0) < 1e-9


def test_profile_respects_speed_acceleration_and_end_limits(P):
    path = build_path(SEGMENTS, 0.005)
    v, _ = profile_gen(path, P)
    kappa = np.abs(path.kappa)
    assert v[0] == 0 and v[-1] == 0
    assert np.all(v <= P.v_max + 1e-12)
    assert np.all(v <= P.r * P.w_max / (1 + P.b * kappa / 2) + 1e-12)
    assert np.all(v <= np.sqrt(P.a_lat / np.maximum(kappa, 1e-9)) + 1e-12)
    accel = np.diff(v**2) / (2 * np.diff(path.s))
    assert np.all(accel <= P.a_max + 1e-9) and np.all(accel >= -P.a_max - 1e-9)
