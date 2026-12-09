"""Run bounded B5-R1 transport and workload profiles without a ROS daemon."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from preflight import blocked_tasks, command
from timing import Anchor, NS

HERE = Path(__file__).resolve().parent
LOOPBACK = ('<CycloneDDS><Domain Id="91"><General><Interfaces><NetworkInterface name="lo"/>'
            '</Interfaces><AllowMulticast>false</AllowMulticast><MaxMessageSize>1200B</MaxMessageSize>'
            '<FragmentSize>1024B</FragmentSize></General><Discovery><ParticipantIndex>auto</ParticipantIndex>'
            '<Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>')
MOTION = ("imu", "wheel")
ALL = (*MOTION, "scan", "camera")
ENDPOINTS = {"imu": ("state", ("imu/data",)), "wheel": ("state", ("joint_states",)),
             "scan": ("obstacle", ("scan",)), "camera": ("lane", ("camera/image_raw", "camera/camera_info"))}
PROFILES = {
    "W1": (MOTION, ()), "W2": (MOTION, ("state",)),
    "W3": ((*MOTION, "scan"), ("state",)),
    "W4": ((*MOTION, "scan"), ("state", "obstacle")),
    "W5": (ALL, ("state", "obstacle")), "W6": (ALL, ("state", "obstacle", "lane")),
    "W7": (ALL, ("state", "obstacle", "lane")),
    "lane": (("camera",), ("lane",)), "obstacle": (("scan",), ("obstacle",)),
    "payload": (ALL, ()),
}


def environment(transport):
    env = os.environ.copy()
    for key in ("CYCLONEDDS_URI", "ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS"):
        env.pop(key, None)
    env.update(ROS_DOMAIN_ID="91", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", OPENBLAS_NUM_THREADS="1",
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST" if transport == "localhost" else "SUBNET")
    if transport == "loopback":
        env["CYCLONEDDS_URI"] = LOOPBACK
    return env


def wait_until(processes, deadline):
    while time.monotonic() < deadline and any(process.poll() is None for process in processes):
        time.sleep(.03)


def stop(processes):
    live = [process for process in processes if process.poll() is None]
    for process in live:
        process.send_signal(signal.SIGINT)
    wait_until(live, time.monotonic() + 4)
    for process in live:
        if process.poll() is None:
            process.kill()
    wait_until(live, time.monotonic() + 1)


def trial(path, profile, transport="loopback", mode="system", scheduler="bounded",
          length=19., scenario="S07", reset="none", payload=False, viewer=None, split_observer=False):
    if not math.isfinite(length) or not 4 < length <= 70:
        raise ValueError("acquisition length must be greater than 4 s and at most 70 s")
    path.mkdir(parents=True)
    blocked = blocked_tasks()
    if blocked:
        (path / "run.json").write_text(json.dumps(dict(complete=False, blocked_before=blocked)) + "\n")
        return False
    streams, adapters = PROFILES[profile]
    groups = {"feed_motion": [kind for kind in streams if kind in MOTION],
              "feed_optical": [kind for kind in streams if kind not in MOTION]}
    groups = {key: value for key, value in groups.items() if value}
    static_owner = "feed_optical" if "feed_optical" in groups else "feed_motion"
    roles = [*adapters, "monitor", *groups]
    if split_observer and "camera" in streams:
        roles.append("optical_monitor")
    if mode == "sim":
        roles.append("clock")
    if reset == "explicit" and "state" not in adapters:
        raise ValueError("explicit reset requires the state estimator")
    env = environment(transport)
    anchor = Anchor.sample()
    start = anchor.monotonic + 6 * NS
    source = anchor.source + 6 * NS
    shared = ["--scenario", scenario, "--length", str(length), "--mono", str(start), "--ros", str(source),
              "--mode", mode, "--scheduler", scheduler, "--reset", reset]
    if payload:
        shared.append("--payload")
    if split_observer:
        shared.append("--split-observer")
    if profile == "W7" or viewer:
        shared += ["--debug", "--truth"]
    processes = {}
    gui = None
    problem = None
    try:
        for role in roles:
            args = [sys.executable, "-B", str(HERE / "worker.py"), role, str(path / (role + ".json")), *shared]
            if role in groups:
                args.extend(["--streams", *groups[role]])
                args.append("--static-owner" if role == static_owner else "--no-static-owner")
            if role == "monitor":
                args.extend(["--expect", *(f"{topic}={1+(adapter in adapters)}"
                                           for kind in streams for adapter, topics in (ENDPOINTS[kind],)
                                           for topic in topics)])
            with (path / (role + ".log")).open("w") as log:
                processes[role] = subprocess.Popen(args, stdout=log, stderr=log, env=env)
        if viewer:
            args = ["rviz2", "-d", str(HERE / "rviz" / (viewer + ".rviz"))]
            if mode == "sim":
                args += ["--ros-args", "-r", "/clock:=/b5_demo/clock", "-p", "use_sim_time:=true"]
            for key in ("QT_QPA_PLATFORM_PLUGIN_PATH", "QT_QPA_FONTDIR"):
                env.pop(key, None)
            with (path / "rviz.log").open("w") as log:
                gui = subprocess.Popen(args, stdout=log, stderr=log, env=env)
        deadline = start / NS + length + 7
        while any(process.poll() is None for process in processes.values()):
            if any(process.returncode not in (None, 0) for process in processes.values()):
                problem = "worker exited unsuccessfully"
                break
            if time.monotonic() >= deadline:
                problem = "shared deadline"
                break
            time.sleep(.03)
    except KeyboardInterrupt:
        problem = "interrupted"
        raise
    except OSError as exc:
        problem = str(exc)
    finally:
        early_viewer_exit = gui.poll() if gui else None
        stop([*processes.values(), *([gui] if gui else [])])
        exit_codes = {key: process.poll() for key, process in processes.items()}
        unread = [role for role in roles if not (path / (role + ".json")).is_file()]
        visited = not unread and all(json.loads((path / (role + ".json")).read_text())["visited_end"]
                                     for role in roles)
        blocked = blocked_tasks()
        complete = not problem and visited and not blocked and all(code == 0 for code in exit_codes.values())
        record = dict(complete=complete, problem=problem, profile=profile, mode=mode, transport=transport,
                      scheduler=scheduler, scenario=scenario, reset=reset, payload=payload,
                      split_observer=split_observer, static_owner=static_owner,
                      length=length, start=start, epoch=source, anchor_uncertainty_ns=anchor.uncertainty,
                      streams=streams, adapters=adapters, roles=roles, exit_codes=exit_codes, unread=unread,
                      blocked_after=blocked, viewer=viewer, early_viewer_exit=early_viewer_exit,
                      environment={key: env.get(key) for key in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION",
                                   "ROS_AUTOMATIC_DISCOVERY_RANGE", "CYCLONEDDS_URI")},
                      viewer_exit=gui.poll() if gui else None)
        (path / "run.json").write_text(json.dumps(record, indent=2) + "\n")
    print(path.name, "complete" if complete else problem or "incomplete", flush=True)
    return complete


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--group", choices=("single", "transport", "incremental", "clock", "reset", "sustained",
                                           "equivalence"), default="single")
    parser.add_argument("--profile", choices=PROFILES, default="W6")
    parser.add_argument("--transport", choices=("subnet", "localhost", "loopback"), default="loopback")
    parser.add_argument("--mode", choices=("system", "sim"), default="system")
    parser.add_argument("--scheduler", choices=("r0", "bounded"), default="bounded")
    parser.add_argument("--length", type=float, default=19.)
    parser.add_argument("--scenario", choices=("S01", "S02", "S04", "S07"), default="S07")
    parser.add_argument("--reset", choices=("none", "pause", "backward", "forward", "explicit"), default="none")
    parser.add_argument("--viewer", choices=("base", "odom"))
    parser.add_argument("--split-observer", action="store_true")
    parser.add_argument("--payload", action="store_true", help="reuse prepared payloads in a single no-adapter trial")
    args = parser.parse_args()
    if args.reset != "none" and (args.mode != "sim" or args.scenario != "S01"):
        parser.error("clock actions require stationary S01 with controlled simulation time")
    if args.payload and (args.group != "single" or PROFILES[args.profile][1]):
        parser.error("--payload requires a single transport profile with no active adapters")
    if blocked_tasks() or command(["ip", "-4", "route"]).get("exit") != 0 or blocked_tasks():
        raise SystemExit("Network preflight failed or D-state tasks are present.")
    options = dict(transport=args.transport, mode=args.mode, scheduler=args.scheduler, length=args.length,
                   scenario=args.scenario, reset=args.reset, viewer=args.viewer,
                   split_observer=args.split_observer, payload=args.payload)
    if args.group == "single":
        raise SystemExit(0 if trial(args.output, args.profile, **options) else 1)
    if args.group == "transport":
        plan = [(f"{transport}-{profile}", profile, dict(transport=transport, payload=True, length=8.))
                for profile in ("W1", "payload") for transport in ("localhost", "subnet", "loopback")]
    elif args.group == "incremental":
        plan = [(name, name, options) for name in ("W1", "W2", "W3", "W4", "W5", "lane", "obstacle", "W6", "W7")]
    elif args.group == "clock":
        plan = [(name, "W6", {**options, "mode": mode, "scheduler": scheduler})
                for name, mode, scheduler in (("system-r0", "system", "r0"),
                                              ("system-bounded", "system", "bounded"),
                                              ("sim-bounded", "sim", "bounded"))]
    elif args.group == "reset":
        plan = [(reset, "W6", dict(mode="sim", transport=args.transport, scenario="S01", length=14., reset=reset))
                for reset in ("none", "pause", "backward", "forward", "explicit")]
        plan.append(("fresh-epoch-restart", "W6", dict(mode="sim", transport=args.transport,
                                                       scenario="S01", length=9.)))
    elif args.group == "equivalence":
        plan = [(f"{scenario}-{name}", name, {**options, "scenario": scenario, "length": 9.})
                for scenario in ("S01", "S02") for name in ("W6", "lane", "obstacle", "W2")]
    else:
        plan = [(name, profile, {**options, "length": 65.})
                for name, profile in (("off1", "W6"), ("off2", "W6"), ("off3", "W6"), ("on", "W7"))]
    for name, profile, spec in plan:
        if blocked_tasks():
            raise SystemExit("D-state task observed. Stopping remaining workloads.")
        if args.group == "sustained":
            from timing_analysis import passes_nominal
            previous = [path for path in sorted(args.output.glob("off*")) if (path / "run.json").is_file()]
            if len(previous) >= 2 and not any(passes_nominal(path) for path in previous[-2:]):
                break
            if name == "on" and not (len(previous) == 3 and all(passes_nominal(path) for path in previous)):
                break
        trial(args.output / name, profile, **spec)
        if args.group == "reset" and name == "none":
            from timing_analysis import reset_control_healthy
            if not reset_control_healthy(args.output / name):
                raise SystemExit("Stationary simulation-time control did not establish a healthy graph.")


if __name__ == "__main__":
    main()
