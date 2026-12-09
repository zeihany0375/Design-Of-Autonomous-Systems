"""Collect bounded host diagnostics and closely paired clock samples."""
import argparse
import csv
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile
import time


def blocked_tasks():
    tasks = []
    for path in Path("/proc").glob("[0-9]*"):
        try:
            name, fields = (path / "stat").read_text().rsplit(")", 1)
            if fields.split()[0] == "D":
                tasks.append(dict(pid=int(path.name), process=name.split("(", 1)[1],
                                  wait=(path / "wchan").read_text().strip()))
        except OSError:
            continue
    return tasks


def command(args, seconds=4):
    with tempfile.TemporaryFile() as log:
        try:
            process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
        except OSError as exc:
            return dict(unavailable=str(exc))
        try:
            process.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            process.kill()
            try:
                process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                pass
            return dict(timeout=True, pid=process.pid, exited=process.poll() is not None)
        log.seek(0)
        return dict(exit=process.returncode, output=log.read().decode(errors="replace").strip())


def host():
    os_info = platform.freedesktop_os_release()
    before = blocked_tasks()
    network = {}
    if not before:
        for name, args in (("interfaces", ["ip", "-br", "address"]), ("ipv4", ["ip", "-4", "-br", "address"]),
                           ("routes", ["ip", "-4", "route"])):
            network[name] = command(args)
            if network[name].get("timeout") or blocked_tasks():
                break
    after = blocked_tasks()
    return dict(os=os_info["PRETTY_NAME"], kernel=platform.release(), python=platform.python_version(),
                clock_implementations={key: time.get_clock_info(key).implementation
                                       for key in ("time", "monotonic", "perf_counter")},
                logical_cpus=os.cpu_count(), affinity_cpus=len(os.sched_getaffinity(0)),
                memory={line.split(":")[0]: line.split(":")[1].strip()
                        for line in Path("/proc/meminfo").read_text().splitlines()
                        if line.startswith(("MemTotal:", "MemAvailable:", "SwapTotal:", "SwapFree:"))},
                filesystem_free_bytes=shutil.disk_usage(".").free, load=os.getloadavg(),
                blocked_before=before, blocked_after=after, network=network,
                network_ok=len(network) == 3 and all(result.get("exit") == 0 for result in network.values()),
                versions=command(["dpkg-query", "-W", "ros-jazzy-cyclonedds", "ros-jazzy-rmw-cyclonedds-cpp"]),
                environment={key: os.environ.get(key) for key in
                             ("ROS_DISTRO", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID",
                              "ROS_AUTOMATIC_DISCOVERY_RANGE", "CYCLONEDDS_URI", "ROS_LOCALHOST_ONLY")})


def clocks(seconds):
    sources = {"system_ns": time.time_ns, "perf_ns": time.perf_counter_ns}
    try:
        from rclpy.clock import Clock, ClockType
        sources["ros_system_ns"] = Clock(clock_type=ClockType.SYSTEM_TIME).now
    except ImportError:
        pass
    for key in ("CLOCK_MONOTONIC_RAW", "CLOCK_BOOTTIME"):
        if hasattr(time, key):
            clock_id = getattr(time, key)
            sources[key.lower() + "_ns"] = lambda clock_id=clock_id: time.clock_gettime_ns(clock_id)
    start = time.monotonic_ns()
    for index in range(round(seconds * 10) + 1):
        scheduled = start + index * 100_000_000
        time.sleep(max(0., (scheduled - time.monotonic_ns()) / 1e9))
        before = time.monotonic_ns()
        row = {}
        for name, read in sources.items():
            stamp = read()
            row[name] = stamp if isinstance(stamp, int) else stamp.nanoseconds
        after = time.monotonic_ns()
        yield dict(monotonic_ns=(before + after) // 2, pairing_width_ns=after - before,
                   sampling_delay_ns=before - scheduled, **row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=60.)
    args = parser.parse_args()
    if not 0 <= args.seconds <= 65:
        parser.error("probe duration must be between 0 and 65 seconds")
    args.output.mkdir(parents=True)
    report = host()
    (args.output / "host.json").write_text(json.dumps(report, indent=2) + "\n")
    if report["blocked_before"] or report["blocked_after"] or not report["network_ok"]:
        raise SystemExit("Host preflight failed. Review host.json before ROS workloads.")
    with (args.output / "clocks.csv").open("w", newline="") as stream:
        for index, row in enumerate(clocks(args.seconds)):
            if not index:
                writer = csv.DictWriter(stream, row, lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)


if __name__ == "__main__":
    main()
