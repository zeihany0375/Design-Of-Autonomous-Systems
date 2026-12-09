"""Deterministic image-only lighting changes with inherited ground truth."""

from dataclasses import dataclass

import cv2
import numpy as np

from mct443s_navigation.fixtures.lane_cases import make_cases


@dataclass(frozen=True)
class Case:
    split: str
    name: str
    category: str
    image: np.ndarray
    centers: tuple
    yaw: float
    value: float | None = None
    source: str = ""


def levels(image, gain=1., pivot=0.):
    return np.clip(pivot + (image.astype(float) - pivot) * gain, 0, 255).astype(np.uint8)


def illumination(image, direction, low):
    y, x = np.mgrid[:image.shape[0], :image.shape[1]].astype(float)
    x /= image.shape[1] - 1
    y /= image.shape[0] - 1
    distribution = {"right": x, "left": 1-x, "far": 1-y,
                    "spot": np.exp(-((x-.30)**2+(y-.28)**2)/.035)}
    return levels(image, (low + (1-low) * distribution[direction])[:, :, None])


def shadow(image, center, size, darkness, soft):
    opacity = np.zeros(image.shape[:2], np.uint8)
    cv2.ellipse(opacity, center, size, 0, 0, 360, 255, -1)
    if soft:
        opacity = cv2.GaussianBlur(opacity, (soft, soft), 0)
    return levels(image, 1 - (1-darkness) * opacity[:, :, None] / 255)


def noise(image, sigma, seed, impulses=False):
    rng = np.random.default_rng(seed)
    result = np.clip(image.astype(float) + rng.normal(0, sigma, (*image.shape[:2], 1)),
                     0, 255).astype(np.uint8)
    if impulses:
        points = rng.random(image.shape[:2])
        result[points < .001] = 0
        result[points > .999] = 255
    return result


def clutter(image, kind):
    output = image.copy()
    if kind == "objects":
        cv2.rectangle(output, (88, 190), (190, 239), (30,)*3, -1)
        cv2.ellipse(output, (515, 92), (18, 28), 30, 0, 360, (50,)*3, -1)
    elif kind == "tile":
        for x in (60, 200, 340, 480, 620):
            cv2.line(output, (x, 120), (x, 479), (126,)*3, 2)
        for y in (115, 200, 350):
            cv2.line(output, (0, y), (639, y), (126,)*3, 2)
    elif kind == "elongated":
        cv2.line(output, (300, 82), (240, 350), (70,)*3, 6)
        cv2.line(output, (470, 120), (612, 300), (72,)*3, 4)
    elif kind == "texture":
        y, x = np.indices(output.shape[:2])
        output = np.clip(output.astype(float) + (10*np.sin(x/4)*np.cos(y/7))[:, :, None],
                         0, 255).astype(np.uint8)
    return output


def dataset():
    originals = make_cases()
    result = [Case("archive", name, "original", image, centers, yaw, source=name)
              for name, (image, centers, yaw) in originals.items()]
    for split, index in (("development", 0), ("held_out", 1)):
        def add(name, category, source, transform, value=None):
            image, centers, yaw = originals[source]
            altered = transform(image)
            if index:
                altered = np.minimum(altered.astype(np.uint16) + 3, 255).astype(np.uint8)
            result.append(Case(split, name, category, altered, centers, yaw, value, source))

        source = ("centered", "heading_right")[index]
        other = ("displaced", "heading")[index]
        for gain in (.15, .25, .33, .50, .75, 1., 1.25):
            add(f"brightness_{gain:.2f}", "brightness", source, lambda im: levels(im, gain), gain)
            add(f"brightness_two_{gain:.2f}", "brightness", "two_lanes", lambda im: levels(im, gain), gain)
        for gain in (.01, .03, .08, .16, .35, .70, 1.20):
            add(f"contrast_{gain:.2f}", "contrast", other,
                lambda im: levels(im, gain, (155, 112)[index]), gain)
        for direction in ("right", "left", "far", "spot"):
            add("uneven_" + direction, "uneven", source,
                lambda im: illumination(im, direction, (.23, .32)[index]))
        for number, (center, size, darkness, soft) in enumerate((
                ((140+60*index, 130), (150, 40), .25, 0),
                ((320, 135+15*index), (310, 36), .45, 41),
                ((490-40*index, 95), (155, 32), .18, 15))):
            add(f"shadow_{number}", "shadow", source,
                lambda im: shadow(im, center, size, darkness, soft))
        for number, sigma in enumerate((3, 12, 25, 40)):
            add(f"noise_{sigma}", "noise", other, lambda im: noise(im, sigma, 443+50*index+number,
                                                                  impulses=number >= 2), sigma)
        for kind in ("objects", "tile", "elongated", "texture"):
            add("clutter_" + kind, "clutter", source, lambda im: clutter(im, kind))
            add("negative_" + kind, "negative", "empty",
                lambda im: clutter(levels(im, (1., .75)[index]), kind))
        add("negative_dim", "negative", "empty", lambda im: levels(im, (.25, .18)[index]))
        add("negative_bright", "negative", "empty", lambda im: levels(im, (1.25, 1.05)[index]))
        add("negative_lone_stripe", "negative", "missing_boundary",
            lambda im: levels(im, (.65, .35)[index]))
        add("negative_shadow", "negative", "empty",
            lambda im: shadow(im, (320, 150), (250, 45+15*index), .25, (0, 31)[index]))
        add("negative_low_contrast", "negative", "empty",
            lambda im: levels(clutter(im, "texture"), .05, (180, 105)[index]))
        add("dim_noise", "combined", source,
            lambda im: noise(levels(im, (.27, .35)[index]), (5, 8)[index], 900+index))
        add("uneven_clutter", "combined", other, lambda im: illumination(
            clutter(im, ("objects", "tile")[index]), ("right", "left")[index], .30))
        add("shadow_occlusion", "combined", "partial_occlusion",
            lambda im: shadow(im, (460-100*index, 100), (150, 40), .38, (21, 13)[index]))
    return result
