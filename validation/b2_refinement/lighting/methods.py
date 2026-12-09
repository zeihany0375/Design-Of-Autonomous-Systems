"""Offline segmentation methods feeding the existing geometry implementation."""

from dataclasses import dataclass
from time import perf_counter_ns

import cv2
import numpy as np

from mct443s_navigation.core.lane import LaneConfig, LaneResult, detect_mask

CONFIG = LaneConfig()


@dataclass(frozen=True)
class Method:
    mode: str
    threshold: int = 100
    block: int = 0
    subtraction: int = 0
    alternative: str = "otsu"

    @property
    def key(self):
        if self.mode in ("mean", "gaussian"):
            return f"{self.mode}_{self.block}_{self.subtraction}"
        if self.mode == "fixed":
            return f"fixed_{self.threshold}"
        if self.mode == "conditional":
            return f"conditional_{self.alternative}_{self.threshold}_{self.block}_{self.subtraction}"
        return self.mode


def gray_roi(image):
    if not isinstance(image, np.ndarray) or image.dtype != np.uint8 or not image.size:
        raise ValueError("expected a nonempty uint8 image")
    if image.ndim == 3 and image.shape[2] == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    elif image.ndim != 2:
        raise ValueError("expected a mono or BGR image")
    top, bottom = int(len(image)*CONFIG.roi_top), int(len(image)*CONFIG.roi_bottom)
    return image, top, bottom


def alternative_mask(roi, mode, method):
    if mode == "otsu":
        return cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    if mode == "fixed":
        return cv2.threshold(roi, method.threshold, 255, cv2.THRESH_BINARY_INV)
    adaptive = {"mean": cv2.ADAPTIVE_THRESH_MEAN_C, "gaussian": cv2.ADAPTIVE_THRESH_GAUSSIAN_C}
    return None, cv2.adaptiveThreshold(roi, 255, adaptive[mode], cv2.THRESH_BINARY_INV,
                                      method.block, method.subtraction)


def segment(image, method):
    gray, top, bottom = gray_roi(image)
    roi = gray[top:bottom]
    fallback_ns = 0
    mode, reason = method.mode, "requested"
    fixed_ratio, low, high = None, None, None
    if mode == "conditional":
        mode, reason = "fixed", "fixed_mask_not_saturated"
        threshold, binary = cv2.threshold(roi, 100, 255, cv2.THRESH_BINARY_INV)
        fixed_ratio = cv2.countNonZero(binary) / binary.size
        if fixed_ratio >= .65:
            # Histogram quantiles are linear in pixels and avoid sorting the image.
            cumulative = np.cumsum(np.bincount(roi.ravel(), minlength=256))
            low, high = np.searchsorted(cumulative, np.array([.01, .90])*roi.size).tolist()
            if high <= 100 and high - low >= 12:
                start = perf_counter_ns()
                mode, reason = method.alternative, "dim_floor_fixed_mask_saturated"
                threshold, binary = alternative_mask(roi, mode, method)
                fallback_ns = perf_counter_ns() - start
            else:
                reason = "saturated_without_dim_contrast_evidence"
    else:
        threshold, binary = alternative_mask(roi, mode, method)
    mask = np.zeros_like(gray)
    mask[top:bottom] = binary
    return mask, dict(gray=gray, roi=(top, bottom), mode=mode, threshold=threshold,
                      reason=reason, fallback_ns=fallback_ns, fixed_ratio=fixed_ratio,
                      p01=low, p90=high, foreground=cv2.countNonZero(binary)/binary.size)


def evaluate(image, model, method, diagnostics=False):
    start = perf_counter_ns()
    try:
        mask, details = segment(image, method)
    except ValueError as error:
        return LaneResult(CONFIG.lookahead_m, reason=str(error)), {}
    segmented = perf_counter_ns()
    candidates = [] if diagnostics else None
    result = detect_mask(mask, model, CONFIG, candidates)
    finish = perf_counter_ns()
    details.update(mask=mask, candidates=candidates, threshold_ns=segmented-start, total_ns=finish-start)
    return result, details
