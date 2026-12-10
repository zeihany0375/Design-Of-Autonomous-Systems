#!/usr/bin/env python3
"""Score a run of the REAL robot from a ros2 bag (hardware kit step 6). No ground truth needed.

Record during the run:
    ros2 bag record -o run1 /control/debug /control/diagnostics /lane/pose /motor/cmd_duty /joint_states
Then:
    python3 tools/hw/score_hw_run.py run1 [--straight]

Race = first non-zero voltage command until the estimated x reaches --finish (default 10 m) or the
end of the bag. Reported (aligned table):
  time [s]               race duration (start to finish estimate, encoder odometry)
  peak |e_y| ctrl [mm]   lateral error seen by the controller (/control/debug index 1)
  peak |y| camera [mm]   lateral offset measured by the camera (/lane/pose position.y). On a straight
                         lane (--straight, Task 1 and the speed stages) this IS the true lateral error,
                         so it is the pass/fail number: peak < 30 mm.
  saturated [%]          share of the race with a protection limit active (index 14); pass: < 30 %
  camera age max [ms]    longest time without a fresh camera pose (index 15)
  compute max [ms]       slowest controller step (index 16); must stay well below 10 ms
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_run import read_bag  # noqa: E402

TOPICS = ["/control/debug", "/lane/pose"]
LIMIT_EY_MM = 30.0  # pass: peak lateral error below 3 cm
LIMIT_SAT = 30.0  # pass: protection active less than 30 % of the race


def score(bag: Path, finish_x: float, straight: bool) -> list[tuple[str, str, str]]:
    """Rows (quantity, value, verdict) for one bag."""
    data = read_bag(bag, TOPICS)
    if not data["/control/debug"]:
        raise SystemExit(f"{bag}: no /control/debug messages.")
    t = np.array([s for s, _ in data["/control/debug"]])
    debug = np.array([m.data for _, m in data["/control/debug"]])
    moving = np.nonzero(np.abs(debug[:, 12]) + np.abs(debug[:, 13]) > 0)[0]
    if len(moving) == 0:
        raise SystemExit(f"{bag}: the controller never sent a non-zero voltage.")
    start = moving[0]
    done = np.nonzero(debug[start:, 5] >= finish_x)[0]
    end = start + (done[0] if len(done) else len(t) - 1 - start)
    race = slice(start, end + 1)
    ey_ctrl = 1e3 * np.nanmax(np.abs(debug[race, 1]))
    sat = 100.0 * np.mean(debug[race, 14] > 0.5)
    rows = [("time [s]", f"{t[end] - t[start]:.2f}", "finished" if len(done) else "did not reach finish"),
            ("peak |e_y| ctrl [mm]", f"{ey_ctrl:.1f}", "")]
    cam = [(s, m.pose.position.y) for s, m in data["/lane/pose"] if t[start] <= s <= t[end]]
    if cam:
        ey_cam = 1e3 * max(abs(y) for _, y in cam)
        verdict = ("PASS" if ey_cam < LIMIT_EY_MM else "FAIL") if straight else "info (lane changes)"
        rows.append(("peak |y| camera [mm]", f"{ey_cam:.1f}", verdict))
    else:
        rows.append(("peak |y| camera [mm]", "n/a", "no /lane/pose in bag"))
    rows += [("saturated [%]", f"{sat:.1f}", "PASS" if sat < LIMIT_SAT else "FAIL"),
             ("camera age max [ms]", f"{1e3 * np.nanmax(debug[race, 15]):.0f}", ""),
             ("compute max [ms]", f"{1e3 * np.nanmax(debug[race, 16]):.2f}", "")]
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("bag", type=Path)
    parser.add_argument("--finish", type=float, default=10.0, help="finish line, estimated x [m]")
    parser.add_argument("--straight", action="store_true", help="straight lane: camera offset = true error")
    args = parser.parse_args()
    rows = score(args.bag, args.finish, args.straight)
    print(f"Hardware run {args.bag.name}")
    print(f"{'quantity':<22}{'value':>10}  verdict")
    for name, value, verdict in rows:
        print(f"{name:<22}{value:>10}  {verdict}")


if __name__ == "__main__":
    main()
