"""Replay a stationary run twice, varying only the known injected initial yaw bias."""
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
import sys

from gazebo_motion import trial
from run import replay


def compare(record):
    meta, geometry, settings, alignment, data, _, _ = trial(record)
    if meta["trajectory"] != "stationary" or meta["profile"] != "stress":
        raise ValueError("Expected a stationary stress recording")
    bias = meta["sensor_noise"]["gyro"]["initial_bias"][2]
    if not bias:
        raise ValueError("The input trial must include the original nonzero bias")
    results = {}
    for label, shift in [("original", 0.), ("remove_initial_bias", bias)]:
        # Reuse the exact random walk, noise, acceleration, wheels and delivery times.
        events = tuple((arrival, kind, stamp, (value[0]-shift, value[1]) if kind=="imu" else value, variance)
                       for arrival, kind, stamp, value, variance in data.events)
        estimator, align, rows, *_ = replay(replace(data, events=events), settings, geometry,
                                            initial_yaw=0., **alignment)
        first = next((stamp for stamp,row in rows.items() if row[0].status=="VALID"), None)
        results[label] = dict(initial_bias_rad_s=bias-shift, states=dict(Counter(r[0].status for r in rows.values())),
                              first_valid_s_from_first_wheel=None if first is None else first-data.wheels[0],
                              bias_valid=estimator.cal.valid, rejected_imu=align.rejected_imu,
                              rejected_wheels=align.rejected_wheels, discontinuities=estimator.discontinuities)
    return results


if __name__ == "__main__":
    print(json.dumps(compare(Path(sys.argv[1])), indent=2))
