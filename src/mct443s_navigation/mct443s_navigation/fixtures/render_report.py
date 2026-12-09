"""Export compact review figures and separate fixture geometry."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np

from . import camera, lidar, motion
from .model import Rig


def generate(destination, rig=Rig()):
    destination.mkdir(parents=True, exist_ok=True)
    truth = {"rig": asdict(rig), "camera": {}, "lidar": {}, "motion": {}}
    fig, axes = plt.subplots(2, 3, figsize=(9, 5))
    for name, ax in zip(camera.SCENES, axes.flat):
        image, truth["camera"][name] = camera.render(name, rig)
        cv2.imwrite(str(destination / f"camera_{name}.png"), image)
        ax.imshow(image)
        ax.set_title(name.replace("_", " "))
        ax.axis("off")
    axes.flat[-1].axis("off")
    fig.tight_layout()
    fig.savefig(destination / "camera_contact.jpg", dpi=110)
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(10, 5), sharex=True, sharey=True)
    for name, ax in zip(lidar.SCENES, axes.flat):
        angles, ranges, truth["lidar"][name] = lidar.scan(name, rig)
        valid = np.isfinite(ranges) & (ranges >= rig.scan_min) & (ranges <= rig.scan_max)
        sx, sy, _ = rig.lidar_xyz
        ax.scatter(sx + ranges[valid] * np.cos(angles[valid]),
                   sy + ranges[valid] * np.sin(angles[valid]), s=5, label="returns")
        ax.add_patch(Rectangle((rig.rear, -rig.footprint_width / 2),
                               rig.front - rig.rear, rig.footprint_width, color="0.7"))
        half_width = rig.footprint_width / 2 + rig.margin
        ax.add_patch(Rectangle((rig.front, -half_width), rig.horizon, 2 * half_width,
                               fill=False, linestyle="--", color="0.4"))
        for x, y, radius in lidar.SCENES[name]:
            ax.add_patch(Circle((x, y), radius, fill=False, color="tab:red"))
        ax.plot(sx, sy, "kx")
        ax.arrow(sx, sy, 0.18, 0, width=0.005, color="k")
        ax.arrow(sx, sy, 0, 0.18, width=0.005, color="k")
        ax.set(title=name, xlim=(-0.25, rig.front + rig.horizon + 0.1),
               ylim=(-0.8, 0.8), aspect="equal")
    fig.supxlabel("Base x (m), cross and arrows show LiDAR origin and axes")
    fig.supylabel("Base y (m)")
    fig.tight_layout()
    fig.savefig(destination / "lidar.png", dpi=125)
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(10, 6))
    for name in motion.SCENES:
        sample = motion.measurements(name, rig)
        time = sample["wheel_time_s"]
        values = motion.trajectory(name, time, rig)
        truth["motion"][name] = {key: value.tolist() for key, value in
                                 motion.trajectory(name, [0., time[-1]], rig).items()}
        (line,) = axes[0, 0].plot(*values["base_m"].T, label=name)
        color = line.get_color()
        axes[0, 0].plot(*values["axle_m"].T, "--", color=color)
        axes[0, 1].plot(time, sample["joint_rad"][:, 0], color=color)
        axes[0, 1].plot(time, sample["joint_rad"][:, 1], "--", color=color)
        axes[0, 2].plot(sample["imu_time_s"], sample["gyro_radps"][:, 2], color=color)
        axes[1, 0].plot(time, values["yaw_rad"], color=color)
        axes[1, 1].plot(time, values["speed_mps"], color=color)
    axes[0, 0].set(xlabel="x (m)", ylabel="y (m)", aspect="equal")
    axes[0, 0].legend(fontsize=7)
    axes[1, 2].axis("off")
    for ax, title in zip(axes.flat, ("Base (solid) and axle (dashed)", "Left / right wheel (rad)",
                                    "Gyro z (rad/s)", "Expected heading (rad)", "Axle speed (m/s)")):
        ax.set_title(title)
        if ax != axes[0, 0]:
            ax.set_xlabel("Time (s)")
    fig.tight_layout()
    fig.savefig(destination / "motion.png", dpi=125)
    plt.close(fig)
    (destination / "geometry.json").write_text(json.dumps(truth, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    generate(parser.parse_args().destination)


if __name__ == "__main__":
    main()
