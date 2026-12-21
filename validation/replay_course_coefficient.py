"""Check whether the fitted covariance coefficient changes recorded M2 poses or status."""
import argparse
import json
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / "b4"))
from gazebo_motion import trial
from run import replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fit", type=Path)
    parser.add_argument("trials", nargs="+", type=Path)
    args = parser.parse_args()
    k = json.loads(args.fit.read_text())["coefficient_m"]
    results = {}
    for path in args.trials:
        _, geometry, settings, alignment, data, _, _ = trial(path)
        zero, _, old, *_ = replay(data, settings, replace(geometry, motion_noise_per_m=0.),
                                  initial_yaw=0., **alignment)
        fitted, _, new, *_ = replay(data, settings, replace(geometry, motion_noise_per_m=k),
                                    initial_yaw=0., **alignment)
        same_states = old.keys() == new.keys() and all(
            old[t][0].status == new[t][0].status and old[t][0].valid == new[t][0].valid for t in old)
        valid = [t for t in old if t in new and old[t][0].valid and new[t][0].valid]
        delta = max((float(np.max(np.abs(old[t][0].pose - new[t][0].pose))) for t in valid),
                    default=None)
        results[path.name] = dict(states_equal=same_states, max_pose_difference=delta,
                                  valid_updates=len(valid),
                                  terminal_cov_trace_original=float(np.trace(old[valid[-1]][0].pose_cov)) if valid else None,
                                  terminal_cov_trace_new=float(np.trace(new[valid[-1]][0].pose_cov)) if valid else None,
                                  original_discontinuities=zero.discontinuities,
                                  new_discontinuities=fitted.discontinuities)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
