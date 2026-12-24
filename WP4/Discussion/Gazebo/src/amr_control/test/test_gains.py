"""LQR gains: stable at every scheduling speed, YAML up to date, interpolation and e_y fade."""

import numpy as np
import pytest

from amr_control.gains import interpolate_gain, lin_model, load_gains, zoh
from conftest import CONFIG


def test_lqr_closed_loop_is_stable_at_all_six_speeds(P, schedule):
    v_grid, K_sched = schedule
    assert len(v_grid) == 6
    for v, K in zip(v_grid, K_sched):
        Ad, Bd = zoh(*lin_model(P, v), P.Ts)
        assert max(abs(np.linalg.eigvals(Ad - Bd @ K))) < 1.0


def test_zoh_matches_scipy_cont2discrete(P):
    from scipy.signal import cont2discrete

    A, B = lin_model(P, 0.8)
    Ad, Bd = zoh(A, B, P.Ts)
    Ad2, Bd2, *_ = cont2discrete((A, B, np.eye(4), np.zeros((4, 2))), P.Ts, method="zoh")
    assert np.allclose(Ad, Ad2, atol=1e-12) and np.allclose(Bd, Bd2, atol=1e-12)


def test_riccati_iteration_matches_scipy_dare(P, schedule):
    from scipy.linalg import solve_discrete_are

    v_grid, K_sched = schedule
    Ad, Bd = zoh(*lin_model(P, v_grid[2]), P.Ts)
    Q, R = np.diag(P.Q_diag) * P.Ts, np.diag(P.R_diag) * P.Ts
    S = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ S @ Bd, Bd.T @ S @ Ad)
    assert np.allclose(K, K_sched[2], rtol=1e-6)


def test_yaml_gains_match_regenerated_gains(schedule):
    v_grid, K_sched = schedule
    v_yaml, K_yaml = load_gains(CONFIG / "lqr_gains.yaml")
    assert np.allclose(v_yaml, v_grid, atol=1e-12), "lqr_gains.yaml is stale: run tools/generate_gains.py"
    assert np.allclose(K_yaml, K_sched, atol=1e-9), "lqr_gains.yaml is stale: run tools/generate_gains.py"


def test_interpolation_is_linear_between_grid_points_and_clamped(schedule):
    v_grid, K_sched = schedule
    mid = (v_grid[1] + v_grid[2]) / 2
    assert np.allclose(interpolate_gain(v_grid, K_sched, mid), (K_sched[1] + K_sched[2]) / 2)
    assert np.allclose(interpolate_gain(v_grid, K_sched, 5.0), K_sched[-1])


def test_lateral_gain_fades_to_zero_at_standstill(schedule):
    v_grid, K_sched = schedule
    assert np.allclose(interpolate_gain(v_grid, K_sched, 0.0)[:, 0], 0.0)
    half = interpolate_gain(v_grid, K_sched, v_grid[0] / 2)
    assert np.allclose(half[:, 0], K_sched[0][:, 0] / 2)
    assert np.allclose(half[:, 1:], K_sched[0][:, 1:])  # other columns do not fade
