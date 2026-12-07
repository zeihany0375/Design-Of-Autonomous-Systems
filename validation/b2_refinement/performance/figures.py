"""Generate transport timing and throughput plots from completed sessions."""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


LABELS = {"debug_active": "Debug + subscriber", "debug_idle": "Debug, no subscriber",
          "debug_off": "Debug off", "threshold_40": "Threshold 40, debug off",
          "rate_10": "10 Hz, debug off", "rate_20": "20 Hz, debug off",
          "untraced": "Debug off, no trace"}
COLORS = {name: f"C{index}" for index, name in enumerate(LABELS)}


def save(output, filename, fig):
    fig.tight_layout()
    fig.savefig(output / filename, dpi=125)
    plt.close(fig)


def render(output, runs, timings, windows):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for profile, label in LABELS.items():
        values = np.sort(timings.get((profile, "source_to_geometry"), []))
        if len(values):
            axes[0].plot(values, np.arange(1, len(values)+1)/len(values),
                         label=label, color=COLORS[profile])
        subset = [row for row in runs if row["profile"] == profile]
        for index, row in enumerate(subset):
            axes[1].scatter(row["input_hz"], row["output_hz"], color=COLORS[profile],
                            label=label if index == 0 else None)
    axes[0].axvline(33.33, color="0.3", linestyle="--", label="30 Hz period")
    axes[0].set(xlabel="Source to geometry subscriber (ms)", ylabel="Cumulative frame fraction",
                xscale="symlog")
    axes[0].legend(fontsize=7)
    limits = axes[1].get_xlim()
    axes[1].plot(limits, limits, color="0.65", linewidth=1)
    axes[1].set(xlabel="Actual input frequency (Hz)", ylabel="Geometry output frequency (Hz)")
    save(output, "latency_and_throughput.png", fig)

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for profile in ("debug_active", "debug_idle", "debug_off", "threshold_40"):
        repetitions = sorted({row["repetition"] for row in windows if row["profile"] == profile})
        for index, repetition in enumerate(repetitions):
            rows = [row for row in windows if row["profile"] == profile and row["repetition"] == repetition]
            seconds = [row["second"] for row in rows]
            axes[0].plot(seconds, [row["p95_ms"] for row in rows], color=COLORS[profile],
                         alpha=.65, label=LABELS[profile] if index == 0 else None)
            axes[1].plot(seconds, [row["max_start_age_ms"] for row in rows],
                         color=COLORS[profile], alpha=.65)
    axes[0].axhline(33.33, color="0.3", linestyle="--", linewidth=1)
    axes[0].set_ylabel("Latency P95 per second (ms)")
    axes[1].set(xlabel="Elapsed measured time (s)", ylabel="Peak source-age proxy (ms)")
    axes[0].legend(fontsize=8)
    save(output, "freshness.png", fig)

    stages = ("image_publish", "image_to_callback", "pair_wait", "tf_lookup",
              "conversion_validation", "calibration_preparation", "core", "geometry_publish",
              "geometry_to_subscriber", "overlay", "debug_conversion", "debug_publish")
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharey=True)
    for ax, stat in zip(axes, ("median", "P95")):
        for index, profile in enumerate(("debug_active", "debug_idle", "debug_off")):
            values = [timings.get((profile, stage), []) for stage in stages]
            percentile = 50 if stat == "median" else 95
            ax.barh(np.arange(len(stages)) + .24*(index-1),
                    [np.percentile(value, percentile) if len(value) else 0 for value in values],
                    height=.23, label=LABELS[profile], color=COLORS[profile])
        ax.set(xlabel=f"{stat} (ms)", yticks=np.arange(len(stages)),
               yticklabels=[name.replace("_", " ") for name in stages])
    axes[0].invert_yaxis()
    axes[1].legend(fontsize=7)
    save(output, "pipeline_breakdown.png", fig)

    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for status, color, label in ((True, "tab:green", "Watchdog observed"),
                                 (False, "tab:red", "Watchdog not observed")):
        subset = [row for row in runs if row["pause_watchdog_pass"] is status]
        if subset:
            axes[0].scatter([row["pause_monotonic_gap_ms"] for row in subset],
                            [row["pause_ros_gap_ms"] for row in subset], color=color, label=label)
    axes[0].axhline(250, linestyle="--", color="0.4", label="ROS stale age")
    axes[0].set(xlabel="Monotonic pause gap (ms)", ylabel="ROS source-stamp gap (ms)")
    axes[0].legend(fontsize=8)
    for profile, label in LABELS.items():
        original = timings.get((profile, "source_to_geometry"), [])
        proxy = timings.get((profile, "monotonic_geometry_proxy"), [])
        if original and proxy:
            axes[1].scatter(np.percentile(original, 95), np.percentile(proxy, 95),
                            color=COLORS[profile], label=label)
    limits = axes[1].get_xlim()
    axes[1].plot(limits, limits, color="0.65", linewidth=1)
    axes[1].set(xlabel="ROS source-to-geometry P95 (ms)", ylabel="Monotonic proxy P95 (ms)")
    axes[1].legend(fontsize=7)
    save(output, "clock_and_pause.png", fig)
