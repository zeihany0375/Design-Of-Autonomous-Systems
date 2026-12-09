"""Reproducible preprocessing, overlay, and held-out result plots."""

from collections import defaultdict

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from methods import CONFIG, evaluate
from mct443s_navigation.lane_debug import overlay


def save(output, name, fig):
    fig.tight_layout()
    fig.savefig(output / name, dpi=115)
    plt.close(fig)


def render(output, model, methods, cases, rows, summaries, timing, metrics):
    keys = [method.key for method in methods]
    labels = [key.replace("conditional_", "fallback ").replace("_", " ") for key in keys]
    lookup = {(case.split, case.name): case for case in cases}
    samples = [lookup[key] for key in (("archive", "low_light"), ("archive", "uneven_light"),
                                       ("held_out", "contrast_0.03"), ("held_out", "shadow_1"),
                                       ("held_out", "negative_tile"), ("held_out", "noise_40"))]
    fig, axes = plt.subplots(len(samples), len(methods)+1, figsize=(15, 9), squeeze=False)
    fig2, overlays = plt.subplots(len(samples), len(methods)+1, figsize=(15, 9), squeeze=False)
    for index, case in enumerate(samples):
        for ax in (axes[index, 0], overlays[index, 0]):
            ax.imshow(cv2.cvtColor(case.image, cv2.COLOR_BGR2RGB))
            ax.set_title(case.name.replace("_", " "), fontsize=8)
        for j, method in enumerate(methods, 1):
            result, details = evaluate(case.image, model, method, diagnostics=True)
            title = details["mode"]
            if details["threshold"] is not None:
                title += f" {details['threshold']:.0f}"
            else:
                title += f" {method.block}/{method.subtraction}"
            axes[index, j].imshow(details["mask"], cmap="gray", vmin=0, vmax=255)
            axes[index, j].set_title(title + (" (fallback)" if details["fallback_ns"] else ""), fontsize=8)
            image = overlay(case.image, result, details, model, CONFIG)
            overlays[index, j].imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
            overlays[index, j].set_title(f"{labels[j-1]} | {len(result.lanes)} lanes", fontsize=8)
    for ax in (*axes.flat, *overlays.flat):
        ax.axis("off")
    save(output, "masks.jpg", fig)
    save(output, "overlays.jpg", fig2)

    fig, axes = plt.subplots(1, 3, figsize=(10, 3))
    for ax, case in zip(axes, (lookup["archive", "centered"], *samples[:2])):
        _, details = evaluate(case.image, model, methods[0])
        a, b = details["roi"]
        counts = np.bincount(details["gray"][a:b].ravel(), minlength=256)
        ax.plot(counts, color="0.25")
        ax.axvline(100, label="Fixed 100", color="tab:red")
        _, otsu = evaluate(case.image, model, next(m for m in methods if m.mode == "otsu"))
        ax.axvline(otsu["threshold"], label="Otsu", color="tab:blue", ls="--")
        ax.set(title=case.name.replace("_", " "), yscale="symlog", xlabel="Gray level",
               ylabel="ROI pixels", xlim=(0,255))
    axes[-1].legend(fontsize=8)
    save(output, "histograms.png", fig)

    held = [row for row in rows if row["split"] == "held_out"]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6))
    for key, label in zip(keys, labels):
        for ax, category in zip(axes[0], ("brightness", "contrast")):
            grouped = defaultdict(lambda: [0, 0])
            for row in held:
                if row["method"] == key and row["category"] == category:
                    grouped[row["variation"]][0] += row["correct"]
                    grouped[row["variation"]][1] += row["expected"]
            x = sorted(grouped)
            ax.plot(x, [grouped[i][0]/grouped[i][1] for i in x], "o-", label=label)
            ax.set(xlabel=f"{category.capitalize()} gain", ylabel="Correct / physical lanes", ylim=(-.05,1.05))
    categories = ("shadow", "uneven", "noise", "clutter", "combined", "negative")
    pos = np.arange(len(categories))
    width = .8/len(keys)
    for index, (key,label) in enumerate(zip(keys, labels)):
        counts = []
        false = []
        for category in categories:
            group = [row for row in held if row["method"] == key and row["category"] == category]
            counts.append(sum(row["correct"] for row in group) / max(1, sum(row["expected"] for row in group)))
            false.append(sum(row["false_positive"] for row in group))
        axes[1,0].bar(pos+index*width, counts, width, label=label)
        axes[1,1].bar(pos+index*width, false, width)
    for ax in axes[1]:
        ax.set(xticks=pos+.4, xticklabels=categories)
        ax.tick_params(axis="x", labelrotation=35)
    axes[1,0].set_ylabel("Correct / physical lanes")
    axes[1,1].set_ylabel("False positives")
    axes[0,1].legend(fontsize=7)
    save(output, "held_out_performance.png", fig)

    fig, axes = plt.subplots(1, 3, figsize=(12, 4))
    y = np.arange(len(keys))
    for ax, field, xlabel in zip(axes, ("center_max_m", "heading_max_deg", "p95"),
                                 ("Max correct center error (mm)", "Max correct heading error (°)",
                                  "Processing P95 (ms)")):
        if field == "p95":
            for j, metric in enumerate(("threshold_ms", "core_ms")):
                values = [next(row[field] for row in timing if row["metric"] == metric and row["method"] == key)
                          for key in keys]
                ax.barh(y+(j-.5)*.3, values, .3, label=metric.replace("_ms",""))
            ax.legend(fontsize=7)
        else:
            values = [next(row[field] for row in summaries if row["split"] == "held_out" and row["method"] == key)
                      for key in keys]
            ax.barh(y, np.asarray(values)* (1000 if field.endswith("_m") else 1))
        ax.set(xlabel=xlabel, yticks=y, yticklabels=labels if ax == axes[0] else [])
        ax.invert_yaxis()
    save(output, "accuracy_and_timing.png", fig)

    fig, axes = plt.subplots(2, 2, figsize=(11, 7))
    splits = ("development", "held_out", "archive")
    for j, split in enumerate(splits):
        values = [next(row["correct_rate"] for row in summaries
                       if row["method"] == key and row["split"] == split) for key in keys]
        axes[0, 0].bar(np.arange(len(keys)) + (j-1)*.25, values, width=.25, label=split)
    axes[0, 0].set(xticks=np.arange(len(keys)), xticklabels=labels, ylabel="Correct / physical lanes",
                   title="Selected methods across data splits", ylim=(0, 1))
    axes[0, 0].tick_params(axis="x", rotation=30, labelsize=8)
    axes[0, 0].legend(fontsize=7)
    thresholds = [40, 60, 80, 100, 120, 140]
    axes[0, 1].plot(thresholds, [metrics[f"fixed_{t}"]["correct"] for t in thresholds], "o-")
    axes[0, 1].set(xlabel="Fixed threshold", ylabel="Correct development lanes / 46")
    for ax, mode in zip(axes[1], ("mean", "gaussian")):
        blocks = [15, 31, 51, 71]
        constants = [3, 5, 10, 15]
        matrix = [[metrics[f"{mode}_{block}_{c}"]["correct"] for c in constants] for block in blocks]
        scale = ax.imshow(matrix, vmin=0, vmax=46, cmap="viridis")
        for i, row in enumerate(matrix):
            for j, count in enumerate(row):
                fp = metrics[f"{mode}_{blocks[i]}_{constants[j]}"]["false_positive"]
                ax.text(j, i, f"{count} / {fp}", ha="center", va="center", color="white", fontsize=8)
        ax.set(xticks=range(4), xticklabels=constants, yticks=range(4), yticklabels=blocks,
               xlabel="Subtraction constant", ylabel="Neighborhood (px)",
               title=f"Adaptive {mode}, correct / false positive")
        fig.colorbar(scale, ax=ax, fraction=.035)
    save(output, "parameter_sensitivity.png", fig)

    figures = output / "examples"
    figures.mkdir(exist_ok=True)
    for case in samples:
        cv2.imwrite(str(figures / f"{case.split}_{case.name}.png"), case.image)
