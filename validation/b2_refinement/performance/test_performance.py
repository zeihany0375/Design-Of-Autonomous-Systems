"""Check source matching, watchdog accounting and timing calculations without ROS."""

import pytest

from validation.b2_refinement.performance.analyze import joined, measurements, pending_bound
from validation.b2_refinement.performance.run import PROFILES


def geometry(stamp, reason=""):
    return dict(header=dict(stamp=dict(sec=0, nanosec=stamp), frame_id="b1_mock/base_link"),
                lookahead_m=1.1, valid=False, lanes=[], reason=reason)


def test_watchdog_not_counted_as_camera_output():
    camera = [[10, "measured", "centered", 100, 110, 120]]
    detector = [[10, "image", 130], [10, "info", 140], [10, "start", 160]]
    records, watchdog = joined(camera, detector,
                               [[50, 200, geometry(10)], [300_000_010, 260, geometry(10, "stale camera input")]],
                               [[10, 230, "b1_mock/camera_optical"]])
    assert len(records) == 1
    assert len(watchdog) == 1
    assert records[10]["received"] == 200
    stages = measurements(list(records.values()))
    assert stages["pair_wait"] == [30 / 1e6]
    assert stages["pair_dispatch"] == [20 / 1e6]
    assert stages["source_to_geometry"] == [40 / 1e6]


def test_unknown_or_duplicate_stamps_rejected():
    camera = [[10, "measured", "centered", 100, 110, 120]]
    with pytest.raises(ValueError, match="was not published"):
        joined(camera, [], [[20, 200, geometry(11)]], [])
    with pytest.raises(ValueError, match="Duplicate geometry"):
        joined(camera, [], [[20, 200, geometry(10)], [21, 201, geometry(10)]], [])


def test_backlog_bounds_and_independent_debug_controls():
    frames = [dict(image_pub=100, image=103, info=105, start=108),
              dict(image_pub=104, image=106, info=107, start=109),
              dict(image_pub=106, image=110, info=112, start=112)]
    assert pending_bound(frames) == (2, 3)
    assert PROFILES["debug_active"][:2] == PROFILES["debug_idle"][:2] == PROFILES["debug_off"][:2]
    assert PROFILES["threshold_40"][1] == 40


def test_geometry_equivalence_tolerates_only_numerical_rounding():
    from validation.b2_refinement.performance.analyze import equivalent

    reference = dict(valid=True, reason="", lanes=[dict(center_y_m=0.1, left_observed=True)])
    perturbed = dict(valid=True, reason="", lanes=[dict(center_y_m=0.1 + 1e-15, left_observed=True)])
    assert equivalent(perturbed, reference)
    perturbed["lanes"][0]["left_observed"] = False
    assert not equivalent(perturbed, reference)
