"""Run independent camera, detector, geometry, and optional debug processes."""

import argparse
import itertools
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

WORKER = Path(__file__).with_name("worker.py")
# Main 30 Hz profiles repeat in interleaved order. Lower rates characterize scaling.
PROFILES = {
    "debug_active": (30, 100, True, True, False),
    "debug_idle": (30, 100, True, False, False),
    "debug_off": (30, 100, False, False, False),
    "threshold_40": (30, 40, False, False, False),
    "rate_10": (10, 100, False, False, False),
    "rate_20": (20, 100, False, False, False),
    "untraced": (30, 100, False, False, True),
}


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        status = process.wait(timeout=7)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
        raise
    if status:
        raise RuntimeError(f"Benchmark worker exited {status}")


def session(output, label, repetition, duration, warmup):
    rate, threshold, debug, subscribed, untraced = PROFILES[label]
    folder = output / f"{label}_{repetition}"
    folder.mkdir(parents=True, exist_ok=True)
    workers = []
    logs = []

    def launch(role, *extra):
        log = (folder / f"{role}.log").open("w")
        logs.append(log)
        process = subprocess.Popen([sys.executable, "-B", str(WORKER), role,
                                    str(folder / f"{role}.json"), *extra], stdout=log, stderr=log)
        workers.append(process)
        return process

    start = time.monotonic()
    try:
        launch("geometry")
        if subscribed:
            launch("debug")
        launch("detector", "--threshold", str(threshold),
               *(["--debug"] if debug else []), *(["--untraced"] if untraced else []))
        camera = launch("camera", "--rate", str(rate), "--duration", str(duration),
                        "--warmup", str(warmup))
        if camera.wait(timeout=duration+warmup+24):
            raise RuntimeError(f"Camera worker failed in {folder}")
        time.sleep(.15)
    finally:
        errors = []
        for process in reversed(workers):
            try:
                stop(process)
            except (RuntimeError, subprocess.TimeoutExpired) as error:
                errors.append(str(error))
        for log in logs:
            log.close()
        if errors:
            raise RuntimeError(f"{folder}: {'; '.join(errors)}")
    (folder / "run.json").write_text(json.dumps(dict(
        profile=label, repetition=repetition, rate_hz=rate, threshold=threshold, debug=debug,
        subscriber=subscribed, untraced=untraced, duration_s=duration, warmup_s=warmup,
        total_wall_s=time.monotonic()-start), indent=2)+"\n")
    print(f"Saved {folder}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=31.)
    parser.add_argument("--warmup", type=float, default=3.)
    parser.add_argument("--only", choices=PROFILES)
    options = parser.parse_args()
    expected = {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "ROS_DOMAIN_ID": "91",
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}
    if any(os.environ.get(key) != value for key, value in expected.items()):
        raise SystemExit(f"Set the independent DDS configuration: {expected}")
    primary = ("debug_active", "debug_idle", "debug_off", "threshold_40")
    plan = list(itertools.product(range(1, 4), primary))
    plan.extend((1, p) for p in ("rate_10", "rate_20", "untraced"))
    if options.only:
        plan = [(1, options.only)]
    for repetition, label in plan:
        session(options.out.resolve(), label, repetition, options.duration, options.warmup)


if __name__ == "__main__":
    main()
