"""Fixture and nominal-regression checks against archived B2 results."""

from dataclasses import replace
import csv
from pathlib import Path

import numpy as np
import pytest

from geometry import stripe_visibility, transition
from run import CONFIG, RIG, calibration, evaluate, scene_groups
from mct443s_navigation.fixtures.lane_cases import expected_geometry


def test_transition_offsets_and_yaw():
    scene = transition(RIG, .20, 10)
    assert scene.centers == (0., -.40)
    assert np.array_equal(scene.image, transition(RIG, .20, 10).image)
    assert np.any(scene.image == 18)
    geometry = expected_geometry(scene.centers, scene.yaw, 1.)
    assert geometry[0, 2] == pytest.approx(np.tan(np.deg2rad(10)))


def test_visibility_matches_level_camera_analytic_bounds():
    rig = replace(RIG, camera_xyz=(0., 0., .1), base_height=0., camera_pitch=0.)
    scene = transition(rig, .20, 0)
    offset = -.6
    start, stop = stripe_visibility(scene, offset, rig, CONFIG, useful=False)
    expected = (.6 + rig.tape_width / 2) * 640 / (639 * np.tan(np.pi / 6))
    assert start == pytest.approx(expected)
    assert stop == pytest.approx(5.)
    assert stripe_visibility(scene, offset, rig, CONFIG) == pytest.approx((expected, 1.8))


def test_nominal_baseline_agrees_with_archived_b2():
    fixed, _, _ = scene_groups(RIG)
    test = evaluate(fixed, RIG, calibration(RIG), [1.1], "test", "nominal")
    source = Path(__file__).resolve().parents[2] / "b2/robustness.csv"
    with source.open() as csv_file:
        b2 = {row["case"]: row for row in csv.DictReader(csv_file) if row["variant"] == "baseline"}
    for row in test:
        expected = b2[row["case"]]
        for field in ("reported", "correct", "false_positive", "invalid"):
            assert row[field] == int(expected[field])
        if row["center_error_m"] != "":
            assert max(row["left_error_m"], row["right_error_m"]) == pytest.approx(
                float(expected["max_boundary_error_m"]), abs=1e-6)
            assert row["center_error_m"] == pytest.approx(float(expected["max_center_error_m"]), abs=1e-6)
            assert row["heading_error_deg"] == pytest.approx(float(expected["max_heading_error_deg"]), abs=1e-6)
