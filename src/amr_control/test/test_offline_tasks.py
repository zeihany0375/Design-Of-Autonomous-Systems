"""Both course tasks complete in the offline simulation, also with long camera latency."""

import math

import pytest


@pytest.mark.parametrize("task", [1, 2])
def test_task_completes_without_tape_contacts(task):
    from offline_sim import simulate

    _, m = simulate(task)
    assert not math.isnan(m["T_finish_s"]) and m["T_finish_s"] < 9.0
    assert m["tape_contacts"] == 0 and m["collisions"] == 0
    assert m["ey_peak_mm"] < 30.0


@pytest.mark.parametrize("task", [1, 2])
def test_task_completes_with_200ms_camera_latency(task):
    from offline_sim import simulate

    _, m = simulate(task, cam_delay=0.2)
    assert not math.isnan(m["T_finish_s"])
    assert m["tape_contacts"] == 0 and m["collisions"] == 0


def test_controller_stops_when_camera_is_lost():
    """Camera frames stop after 1 s: dead-reckoning, then a controlled stop (no ground truth used)."""
    from offline_sim import simulate

    log, m = simulate(1, cam_rate=1e-9, t_max=6.0)  # only the frame at t = 0 arrives
    modes = set(log[:, 26].astype(int))
    assert {2, 3}.issubset(modes)  # DEAD_RECKON and STOPPING were used
    assert abs(log[-1, 4]) < 0.05  # robot has (nearly) stopped
