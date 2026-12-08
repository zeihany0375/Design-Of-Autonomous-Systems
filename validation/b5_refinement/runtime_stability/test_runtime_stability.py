import csv
import json
from pathlib import Path
import subprocess
import sys
import time

import pytest

from preflight import command
from timing import (Anchor, GUARD_NS, JUMP_NS, NS, PAUSE_NS, RESET_AT, age_components, due_count,
                    guarded, retention, window_complete)
from timing_analysis import clock_summary, qualified_system_clock, summarize
from workload_runner import environment, stop


def test_same_epoch_anchor_preserves_source_stamp():
    anchor = Anchor(monotonic=2*NS, source=1_790_000_000*NS)
    stamp = anchor.stamp(NS//30)
    assert stamp == anchor.source + NS//30
    assert anchor.stamp(NS//30) == stamp
    actual, source, residual = age_components(anchor.monotonic+NS//30, stamp,
                                              anchor.monotonic+NS//30+4_000_000, stamp+10_000_000)
    assert (actual, source, residual) == (4_000_000, 10_000_000, 6_000_000)


def test_absolute_epoch_offset_is_distinct_from_a_step():
    initial = 10**18
    normal = [(i*NS, initial+i*NS, 1000) for i in range(4)]
    stats = clock_summary("host", "system", normal)
    assert stats["initial_offset_ns"] == initial
    assert stats["abs_divergence_ms_p95"] == 0
    normal.extend(((4*NS, initial+5*NS, 1000), (5*NS, initial+5*NS, 1000)))
    stats = clock_summary("host", "system", normal)
    assert stats["forward_steps_gt20ms"] == stats["backward_steps_gt20ms"] == 1
    assert stats["max_forward_step_ms"] == 1000


@pytest.mark.parametrize("rate", (10, 30, 50, 100))
def test_due_count_matches_integer_source_schedule(rate):
    schedule = [i*NS//rate for i in range(rate)]
    for elapsed in (0, 17_000_000, NS//3, NS, 2*NS):
        for offset in (0, NS//10):
            for index in (0, 2, rate):
                expected = sum(t+offset <= elapsed for t in schedule[index:])
                assert due_count(index, rate, elapsed, offset, NS) == expected


def test_sim_clock_start_pause_and_jump_are_separate():
    anchor = Anchor(5*NS, 1_790_000_000*NS)
    assert anchor.stamp(-1) < anchor.stamp(0)
    assert anchor.stamp(RESET_AT+25, "pause") == anchor.stamp(RESET_AT, "pause")
    assert anchor.offset(RESET_AT+PAUSE_NS+2, "pause") == RESET_AT+2
    assert anchor.offset(RESET_AT, "backward") == RESET_AT-JUMP_NS
    assert anchor.offset(RESET_AT, "forward") == RESET_AT+JUMP_NS
    assert anchor.offset(RESET_AT, "explicit") == RESET_AT-JUMP_NS


@pytest.mark.parametrize("reset", ("pause", "backward", "forward", "explicit"))
def test_guard_discards_old_due_and_does_not_restamp(reset):
    assert not guarded(RESET_AT-2*GUARD_NS, RESET_AT-2*GUARD_NS, reset)
    assert guarded(RESET_AT-2*GUARD_NS, RESET_AT+2*GUARD_NS, reset)
    assert guarded(RESET_AT, RESET_AT, reset)
    after = RESET_AT+PAUSE_NS+2*GUARD_NS
    assert not guarded(after, after, reset)
    assert not guarded(RESET_AT-2*GUARD_NS, after, "none")


def test_missing_denominators_and_incomplete_runs():
    assert retention(1, 2) == .5
    assert retention(0, 2) == 0
    assert retention(0, 0) is None
    assert window_complete(20, 20, {"feed": 0})
    assert not window_complete(19, 20, {"feed": 0})
    assert not window_complete(20, 20, {"feed": None})
    assert not window_complete(20, 20, {"feed": -9})


def test_system_clock_gate_rejects_short_samples_and_steps(tmp_path):
    path = tmp_path / "clocks.csv"

    def record(count, step):
        with path.open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("monotonic_ns", "system_ns", "pairing_width_ns"))
            for i in range(count):
                mono = i*NS//10
                writer.writerow((mono, 10**18 + mono + (step if i>=400 else 0), 1000))

    record(151, 0)
    assert not qualified_system_clock(path)
    record(601, 0)
    assert qualified_system_clock(path)
    record(601, NS)
    assert not qualified_system_clock(path)


def test_child_deadline_and_orderly_stop():
    start = time.monotonic()
    result = command([sys.executable, "-c", "import time; time.sleep(10)"], .08)
    assert result["timeout"] and result["exited"]
    process = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(10)"])
    stop([process])
    assert process.poll() is not None
    assert time.monotonic()-start < 3


def test_transport_profiles_use_command_local_overrides(monkeypatch):
    monkeypatch.setenv("CYCLONEDDS_URI", "outside")
    assert environment("localhost")["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert "CYCLONEDDS_URI" not in environment("subnet")
    assert '<FragmentSize>1024B</FragmentSize>' in environment("loopback")["CYCLONEDDS_URI"]


def test_existing_camera_and_configuration_preserved():
    path = Path(__file__).resolve().parents[2] / "b5/config/hardware_and_baseline.json"
    manifest = json.loads(path.read_text())
    assert manifest["reviewed"]["b2"]["threshold"] == 100
    assert manifest["reviewed"]["b2"]["lookahead_m"] == 1.1
    rig = manifest["synthetic"]["rig"]
    assert (rig["width"], rig["height"], rig["hfov_deg"], rig["camera_hz"]) == (640, 480, 60, 30)
    assert manifest["physical"]["camera"]["nominal_manufacturer"]["horizontal_fov_deg"] == 62.2
    assert manifest["reviewed"]["b3"]["no_return"] == "unknown"
    assert manifest["reviewed"]["b4"]["method"] == "M2"


def test_unstarted_run_does_not_fabricate_counts(tmp_path):
    (tmp_path/"run.json").write_text('{"complete": false}')
    assert not any(summarize(tmp_path))
