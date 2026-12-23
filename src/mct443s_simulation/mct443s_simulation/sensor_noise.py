"""Measurement models, independent of ROS messages and wall time."""

from math import isfinite, tau

import numpy as np


WHEEL_JOINTS = {"Left_Wheel_Joint", "Right_Wheel_Joint"}
SCAN_MAX_TOLERANCE_M = 1e-6  # Navigation's at-max classification.


class WheelSampler:
    """Forward the first acquisition in each 20 ms slot, without interpolation."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.next_stamp = None

    def accept(self, stamp_ns):
        period = 20_000_000
        if self.next_stamp is None:
            self.next_stamp = stamp_ns
        if stamp_ns < self.next_stamp:
            return False
        self.next_stamp += (1 + (stamp_ns - self.next_stamp) // period) * period
        return True


class EncoderNoise:
    def __init__(self, config):
        counts = config.counts_per_revolution
        self.step = tau / counts if counts else 0.0
        self.reset()

    def reset(self):
        self.stamp = None
        self.positions = {}

    def measure(self, stamp_ns, names, positions, velocities):
        if not self.step or len(positions) != len(names):
            return positions, velocities

        dt = (stamp_ns - self.stamp) * 1e-9 if self.stamp is not None else 0.0
        measured = list(positions)
        speeds = list(velocities)
        new_positions = {}
        for index, name in enumerate(names):
            if name not in WHEEL_JOINTS or not isfinite(positions[index]):
                continue
            angle = self.step * round(positions[index] / self.step)
            measured[index] = new_positions[name] = angle
            if len(speeds) == len(names):
                speeds[index] = (
                    (angle - self.positions[name]) / dt if dt > 0 and name in self.positions else 0.0
                )
        self.stamp, self.positions = stamp_ns, new_positions
        return measured, speeds


class _RandomEpoch:
    def __init__(self, seed, stream_ids):
        self.seed = seed
        self.stream_ids = stream_ids
        self.reset()

    def reset(self):
        self.stamp = None
        # Fixed keys keep these streams stable as effects are toggled or added.
        self.rngs = tuple(
            np.random.default_rng(np.random.SeedSequence(self.seed, spawn_key=(key,)))
            for key in self.stream_ids
        )

    def advance(self, stamp_ns):
        if self.stamp is not None and stamp_ns < self.stamp:
            self.reset()
        dt = (stamp_ns - self.stamp) * 1e-9 if self.stamp is not None else 0.0
        self.stamp = stamp_ns
        return dt


def add_white_covariance(covariance, sigma):
    """Add independent white variance while respecting ROS IMU sentinels."""
    if covariance[0] == -1.0 or not any(sigma):
        return covariance
    matrix = np.array(covariance, dtype=np.float64).reshape(3, 3)
    # All-zero (unknown) contributes no known variance.
    if np.any(matrix) and (
        not np.isfinite(matrix).all()
        or not np.allclose(matrix, matrix.T, rtol=0, atol=1e-12)
        or np.linalg.eigvalsh(matrix)[0] < -1e-12
    ):
        return covariance
    matrix += np.diag(np.square(sigma))
    return matrix.ravel().tolist()


class ImuNoise(_RandomEpoch):
    def __init__(self, gyro, accel, seed):
        self.gyro = gyro
        self.accel = accel
        self.gyro_active = any((*gyro.white_sigma, *gyro.initial_bias,
                                *gyro.initial_bias_sigma, *gyro.walk_intensity))
        self.accel_active = any((*accel.white_sigma, *accel.bias))
        super().__init__(seed, (0, 1, 2, 3))

    def reset(self):
        super().reset()
        initial_rng = self.rngs[0]
        self.bias = np.array(self.gyro.initial_bias)
        if any(self.gyro.initial_bias_sigma):
            self.bias += initial_rng.normal(scale=self.gyro.initial_bias_sigma)

    def measure(self, stamp_ns, rates, acceleration):
        dt = self.advance(stamp_ns)
        _, walk_rng, gyro_rng, accel_rng = self.rngs
        if self.gyro_active:
            if dt > 0 and any(self.gyro.walk_intensity):
                self.bias += walk_rng.normal(scale=np.sqrt(np.asarray(self.gyro.walk_intensity) * dt))
            rates = np.add(rates, self.bias)
            if any(self.gyro.white_sigma):
                rates += gyro_rng.normal(scale=self.gyro.white_sigma)
        if self.accel_active:
            acceleration = np.add(acceleration, self.accel.bias)
            if any(self.accel.white_sigma):
                acceleration += accel_rng.normal(scale=self.accel.white_sigma)
        return rates, acceleration


class LidarNoise(_RandomEpoch):
    def __init__(self, config, seed):
        self.config = config
        self.active = config.active
        super().__init__(seed, (4, 5, 6))

    def measure(self, stamp_ns, ranges, range_min, range_max):
        if not self.active:
            return ranges
        self.advance(stamp_ns)
        white_rng, dropout_rng, outlier_rng = self.rngs
        settings = self.config
        measured = np.array(ranges, dtype=np.float64)
        valid = self._valid_hits(measured, range_min, range_max)
        hits = measured[valid]
        hits += settings.range_bias
        if settings.range_sigma:
            hits += white_rng.normal(0, settings.range_sigma, len(hits))
        if settings.outlier_probability:
            outliers = outlier_rng.random(len(hits)) < settings.outlier_probability
            hits[outliers] = outlier_rng.uniform(range_min, range_max, outliers.sum())
        hits = hits.astype(np.float32)
        hits[~self._valid_hits(hits, range_min, range_max)] = np.nan
        if settings.dropout_probability:
            hits[dropout_rng.random(len(hits)) < settings.dropout_probability] = np.nan
        measured[valid] = hits
        return measured.tolist()

    @staticmethod
    def _valid_hits(ranges, range_min, range_max):
        at_max = np.abs(ranges.astype(np.float64) - range_max) <= SCAN_MAX_TOLERANCE_M
        return np.isfinite(ranges) & (ranges >= range_min) & (ranges > 0) & (ranges <= range_max) & ~at_max


class CameraNoise(_RandomEpoch):
    def __init__(self, config, seed):
        self.config = config
        self.active = bool(config.pixel_sigma or config.brightness_sigma or config.blur_width != 1)
        super().__init__(seed, (7, 8))

    def measure(self, stamp_ns, data, width, height, step, encoding, *, in_place=False):
        if not self.active:
            return data
        channels = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(encoding)
        if channels is None:
            raise ValueError(f"unsupported 8-bit image encoding: {encoding}")
        row_bytes = width * channels
        if width <= 0 or height <= 0 or step < row_bytes or len(data) != height * step:
            raise ValueError("invalid image dimensions, stride, or data length")

        self.advance(stamp_ns)
        pixel_rng, brightness_rng = self.rngs
        rows = np.frombuffer(data, dtype=np.uint8).reshape(height, step)
        if not in_place:
            rows = rows.copy()
        pixels = rows[:, :row_bytes].reshape(height, width, channels).astype(np.float32)
        if self.config.blur_width > 1:
            # A centered horizontal exposure smear with replicated image edges.
            length = self.config.blur_width
            pad = length // 2
            padded = np.pad(pixels, ((0, 0), (pad + 1, pad), (0, 0)), mode="edge")
            sums = np.cumsum(padded, axis=1)
            pixels = (sums[:, length:] - sums[:, :-length]) / length
        if self.config.brightness_sigma:
            pixels += brightness_rng.normal(0, self.config.brightness_sigma)
        if self.config.pixel_sigma:
            pixels += self.config.pixel_sigma * pixel_rng.standard_normal(pixels.shape, dtype=np.float32)
        np.rint(pixels, out=pixels)
        np.clip(pixels, 0, 255, out=pixels)
        rows[:, :row_bytes] = pixels.reshape(height, row_bytes)
        return data if in_place else rows.tobytes()
