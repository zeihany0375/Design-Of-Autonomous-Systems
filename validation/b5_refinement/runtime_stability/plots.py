"""Render compact figures from the recorded B5-R1 trial exports."""
import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def rows(path):
    if not path.is_file():
        return []
    with path.open() as stream:
        return list(csv.DictReader(stream))


def save(figure, path):
    figure.tight_layout()
    figure.savefig(path, dpi=135)
    plt.close(figure)


def host_plot(root, out):
    host = rows(root/"preflight/clocks.csv")
    if not host:
        return
    figure, axis = plt.subplots(figsize=(9, 4))
    mono = np.array([int(row["monotonic_ns"]) for row in host], dtype=np.int64)
    for field, label in (("system_ns", "Python system"), ("ros_system_ns", "ROS system"),
                         ("clock_monotonic_raw_ns", "Linux raw monotonic"), ("perf_ns", "Python perf counter"),
                         ("clock_boottime_ns", "Linux boottime")):
        if field not in host[0]:
            continue
        data = np.array([int(row[field]) for row in host], dtype=np.int64)
        delta = (data-data[0]) - (mono-mono[0])
        axis.plot((mono-mono[0])/1e9, delta/1e6, label=label)
    axis.set(xlabel="Elapsed monotonic time (s)", ylabel="Elapsed difference (ms)",
             title="Clock progression without ROS workloads")
    axis.legend()
    axis.grid(alpha=.2)
    save(figure, out/"host_clock.png")


def camera_plot(out):
    data = rows(out/"timing_samples.csv")
    profiles = ("clock/system-r0", "clock/system-bounded", "clock/sim-bounded")
    if not any(r["run"] in profiles for r in data):
        return
    figure, axes = plt.subplots(3, 2, figsize=(11, 9))
    for profile in profiles:
        label = profile.split("/")[-1]
        schedule = [r for r in data if r["run"] == profile and r["publish_s"]]
        outputs = [r for r in data if r["run"] == profile and r["source_age_ms"]]
        x = [float(r["scheduled_s"]) for r in schedule]
        y = [float(r["scheduled_s"]) for r in outputs]
        axes[0,0].plot(x, [float(r["publish_s"]) for r in schedule], label=label)
        axes[0,1].plot(x, [float(r["late_ms"]) for r in schedule], label=label)
        axes[1,0].plot(x, [float(r["generation_ms"]) for r in schedule], label=label)
        axes[1,1].plot(x, [float(r["spacing_ms"] or np.nan) for r in schedule], label=label)
        axes[2,0].plot(x, [int(r["due"]) for r in schedule], label=label)
        line, = axes[2,1].plot(y, [float(r["source_age_ms"]) for r in outputs], label=label)
        axes[2,1].plot(y, [float(r["monotonic_age_ms"]) for r in outputs], linestyle=":", color=line.get_color())
    for axis, label in zip(axes.flat, ("Actual publication (s)", "Scheduling lateness (ms)",
                                      "Generation duration (ms)", "Inter-publication spacing (ms)",
                                      "Events due", "Age (ms), dotted for monotonic")):
        axis.set(xlabel="Scheduled time in measurement window (s)", ylabel=label)
        axis.grid(alpha=.2)
    axes[0,0].legend()
    figure.suptitle("Matched camera replay and source-age observations")
    save(figure, out/"camera_timing.png")


def workload_plot(out):
    data = rows(out/"measurements.csv")
    profiles = [f"incremental/W{i}" for i in range(1,8)]
    names = ("lane_info", "obstacle_info", "odom")
    if not any(r["run"] in profiles for r in data):
        return
    figure, axes = plt.subplots(1, 2, figsize=(11, 4))
    by_key = {(r["run"], r["topic"]): r for r in data}
    for topic in names:
        for axis, column in zip(axes, ("receive_hz", "source_age_ms_p95")):
            values = [float(by_key.get((name, topic), {}).get(column) or np.nan) for name in profiles]
            axis.plot([name.split("/")[-1] for name in profiles], values, ".-", label=topic)
    for axis, label in zip(axes, ("Output receipt (Hz)", "ROS source age P95 (ms)")):
        axis.set(ylabel=label)
        axis.legend()
        axis.grid(alpha=.2)
    figure.suptitle("Incremental simulation-time workload")
    save(figure, out/"workloads.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    host_plot(args.raw, args.output)
    camera_plot(args.output)
    workload_plot(args.output)
