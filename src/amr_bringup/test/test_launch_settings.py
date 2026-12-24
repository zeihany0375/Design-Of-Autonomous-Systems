from pathlib import Path
import runpy

import pytest

LAUNCH = runpy.run_path(str(Path(__file__).parents[1]/"launch/autonomy.launch.py"))
settings = LAUNCH["controller_settings"]


def test_lane_change_settings_go_to_the_planner():
    tune = "trigger_clearance=1.8,allowed_e_y=0.01"
    assert LAUNCH["split_tune"]("task2", tune) == ({"trigger_clearance": 1.8}, "allowed_e_y=0.01")
    assert LAUNCH["split_tune"]("task1", tune) == ({}, tune)


def test_tune_becomes_controller_parameters():
    assert settings("speed_loop", "base_lookahead=0.2, lookahead_time=0.1", False) == {
        "base_lookahead": .2, "lookahead_time": .1}
    assert settings("hybrid", "allowed_e_y=0.01", True) == {"allowed_e_y": .01, "max_speed_lead": 100.}
    assert settings("speed_loop", "", False) == {}


def test_wrong_name_or_wrong_controller_is_an_error():
    for control, tune in (("speed_loop", "lookahed_time=1"), ("speed_loop", "allowed_e_y=0.01"),
                          ("hybrid", "base_lookahead=0.2"), ("hybrid", "allowed_e_y")):
        with pytest.raises(ValueError):
            settings(control, tune, False)


def test_every_tunable_setting_exists():
    from dataclasses import fields
    from amr_control.core.motion import Limits
    assert LAUNCH["LIMITS"] <= {f.name for f in fields(Limits)}


def test_second_launch_is_refused(tmp_path):
    only_one = runpy.run_path(str(Path(__file__).parents[1]/"launch/robot.launch.py"))["only_one"]
    first = only_one(tmp_path/"lock")
    with pytest.raises(RuntimeError, match="ALREADY RUNNING"):
        only_one(tmp_path/"lock")
    first.close()
    only_one(tmp_path/"lock").close()
