"""Latency compensator: identity without delay, exact dead reckoning, dropouts handled."""

import math

import numpy as np
import pytest

from amr_control.predictor import applied_command, predict_state


def test_predictor_with_zero_delay_returns_camera_pose(P):
    camera = np.array([1.0, 2.0, 0.1, 0.05])
    encoder = np.array([[1.0, 0.8, 0.0]])
    X, pose = predict_state(camera, encoder, np.zeros((0, 3)), P, t_now=1.0, T_act=0.0)
    assert np.allclose(X[:3], camera[1:])
    assert X[3] == 0.8


def test_constant_speed_dead_reckoning_is_exact(P):
    camera = np.array([0.0, 1.0, 0.0, 0.2])
    t = np.arange(0.01, 0.31, 0.01)
    encoder = np.column_stack([t, np.full_like(t, 1.2), np.zeros_like(t)])
    _, pose = predict_state(camera, encoder, np.zeros((0, 3)), P, t_now=t[-1], T_act=0.0)
    assert pose[1] == pytest.approx(1.0 + 1.2 * 0.3 * math.cos(0.2), abs=1e-12)
    assert pose[2] == pytest.approx(1.2 * 0.3 * math.sin(0.2), abs=1e-12)


def test_camera_dropout_lengthens_dead_reckoning(P):
    """An older camera pose is dead-reckoned over more samples and still lands on the true arc."""
    v, omega = 1.0, 0.5
    t = np.arange(0.01, 1.01, 0.01)
    encoder = np.column_stack([t, np.full_like(t, v), np.full_like(t, omega)])

    def true_pose(time: float) -> np.ndarray:  # circle arc from (0, 0, 0) at t = 0
        return np.array([v / omega * math.sin(omega * time), v / omega * (1 - math.cos(omega * time)), omega * time])

    for t_camera in (0.95, 0.70, 0.40):  # 5, 30 and 60 samples of dead reckoning
        camera = np.concatenate([[t_camera], true_pose(t_camera)])
        _, pose = predict_state(camera, encoder, np.zeros((0, 3)), P, 1.0, 0.0)
        assert pose[0] == pytest.approx(1.0)
        assert np.allclose(pose[1:], true_pose(1.0), atol=1e-5)


def test_applied_command_respects_actuation_delay():
    commands = np.array([[0.00, 1.0, 1.0], [0.01, 2.0, 2.0], [0.02, 3.0, 3.0]])
    assert np.array_equal(applied_command(commands, 0.02, 0.01), [2.0, 2.0])
    assert np.array_equal(applied_command(commands, 0.005, 0.01), [0.0, 0.0])
