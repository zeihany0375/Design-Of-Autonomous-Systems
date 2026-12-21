"""Validate and fit recorded random-contact experiments using the B4 tools."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / "b4"))
from gazebo_motion import live_identification, live_replay
from handover import export

IDENTIFICATION = {445: .5, 446: .5, 449: .5, 443: 1., 444: 1., 450: 1.,
                  447: 2., 448: 2., 451: 2.}
HELD_OUT = {902: .5, 903: 1., 904: 2.}


def validate_patches(path, seed, distance):
    meta = json.loads((path / "metadata.json").read_text())
    if meta["distance_m"] != distance or meta["seed"] != seed:
        raise ValueError(f"Wrong study settings in {path}")
    if meta["condition"] != "disturbed":
        return
    if not meta.get("random_slip") or meta["slip_compliance"] != .5:
        raise ValueError(f"Wrong disturbance in {path}")
    patches = meta["slip_patches"]
    expected = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(173,))).random(
        round(distance/.25)) < .25
    actual = np.array([p["compliance"] for p in patches])
    if [p["index"] for p in patches] != list(range(len(expected))) or not np.array_equal(actual, expected*.5):
        raise ValueError(f"Patch schedule incomplete in {path}")
    times = np.array([p["truth_stamp_ns"] for p in patches]) * 1e-9
    if len(times) > 1 and np.max(abs(np.diff(times)-1)) > .2:
        raise ValueError(f"Patch timing outside 0.2 s tolerance in {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    args.destination.mkdir(parents=True)
    fit_trials, hold_trials = [], []
    for seed, distance in {**IDENTIFICATION, **HELD_OUT}.items():
        for condition in ("reference", "disturbed") if seed in IDENTIFICATION else ("disturbed",):
            name = f"straight-{seed}-{condition}"
            src = args.source/name
            dst = args.destination/name
            validate_patches(src, seed, distance)
            export(src, dst)
            (fit_trials if seed in IDENTIFICATION else hold_trials).append(dst)
    live_identification(fit_trials, args.destination/"fit")
    live_replay(hold_trials, args.destination/"heldout", args.destination/"fit/fit.json")


if __name__ == "__main__":
    main()
