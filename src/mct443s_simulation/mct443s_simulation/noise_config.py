"""Validated startup configuration for simulated measurements."""

from collections.abc import Mapping
from dataclasses import dataclass, field, fields
from math import isfinite

import yaml


ZERO_AXES = (0.0, 0.0, 0.0)
WHEEL_TOPICS = ("/joint_states", "/sim/joint_states/raw")
IMAGE_TOPICS = ("/camera/image_raw", "/sim/camera/image_raw")
CAMERA_INFO_TOPICS = ("/camera/camera_info", "/sim/camera/camera_info")


@dataclass(frozen=True)
class EncoderConfig:
    counts_per_revolution: int = 0


@dataclass(frozen=True)
class GyroConfig:
    white_sigma: tuple = ZERO_AXES
    initial_bias: tuple = ZERO_AXES
    initial_bias_sigma: tuple = ZERO_AXES
    walk_intensity: tuple = ZERO_AXES


@dataclass(frozen=True)
class AccelConfig:
    white_sigma: tuple = ZERO_AXES
    bias: tuple = ZERO_AXES


@dataclass(frozen=True)
class LidarConfig:
    range_sigma: float = 0.0
    range_bias: float = 0.0
    dropout_probability: float = 0.0
    outlier_probability: float = 0.0

    @property
    def active(self):
        return self != LidarConfig()


@dataclass(frozen=True)
class CameraConfig:
    pixel_sigma: float = 0.0
    brightness_sigma: float = 0.0
    blur_width: int = 1
    delivery_delay_s: float = 0.0

    @property
    def active(self):
        return self != CameraConfig()


SENSOR_CONFIGS = {
    "encoder": EncoderConfig,
    "gyro": GyroConfig,
    "accel": AccelConfig,
    "lidar": LidarConfig,
    "camera": CameraConfig,
}


def _mapping(value, known, name):
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be a mapping")
    unknown = value.keys() - known
    if unknown:
        raise ValueError(f"unknown {name} keys: {sorted(unknown, key=str)}")
    return value


def _number(value, name, minimum=None, maximum=None):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    if minimum is not None and value < minimum or maximum is not None and value > maximum:
        raise ValueError(f"{name} is out of range")
    return float(value)


def _sensor_values(sensor, config, values):
    _mapping(values, {item.name for item in fields(config)}, sensor)
    result = {}
    for key, value in values.items():
        path = f"{sensor}.{key}"
        if key == "counts_per_revolution":
            if type(value) is not int or value < 0:
                raise ValueError(f"{path} must be a nonnegative integer")
        elif key == "blur_width":
            if type(value) is not int or value < 1 or value % 2 == 0:
                raise ValueError(f"{path} must be a positive odd integer")
        elif isinstance(getattr(config, key), tuple):
            if not isinstance(value, (list, tuple)) or len(value) != 3:
                raise ValueError(f"{path} must contain three values in x, y, z order")
            minimum = None if key in ("bias", "initial_bias") else 0
            value = tuple(_number(axis, path, minimum) for axis in value)
        elif key == "delivery_delay_s":
            value = _number(value, path, 0, 1)
        elif key == "range_bias":
            value = _number(value, path)
        else:
            upper = 1 if key.endswith("_probability") else None
            value = _number(value, path, 0, upper)
        result[key] = value
    return result


@dataclass(frozen=True)
class NoiseConfig:
    encoder: EncoderConfig = field(default_factory=EncoderConfig)
    gyro: GyroConfig = field(default_factory=GyroConfig)
    accel: AccelConfig = field(default_factory=AccelConfig)
    lidar: LidarConfig = field(default_factory=LidarConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)

    @classmethod
    def from_layers(cls, *layers):
        values = {name: {} for name in SENSOR_CONFIGS}
        for layer in layers:
            for name, settings in _mapping(layer, SENSOR_CONFIGS.keys(), "sensor configuration").items():
                values[name].update(_sensor_values(name, SENSOR_CONFIGS[name](), settings))
        return cls(**{name: config(**values[name]) for name, config in SENSOR_CONFIGS.items()})

    def bridge_remappings(self):
        """Always sample wheels before quantization, even for clean operation."""
        remappings = [WHEEL_TOPICS]
        if self.camera.active:
            remappings.append(IMAGE_TOPICS)
        if self.camera.delivery_delay_s:
            remappings.append(CAMERA_INFO_TOPICS)
        return remappings


def load_profile(profiles_path, profile, overrides_path=None):
    with open(profiles_path, encoding="utf-8") as source:
        profiles = _mapping(yaml.safe_load(source), {"baseline", "nominal", "stress"}, "profiles")
    if profile not in profiles:
        raise ValueError(f"unknown sensor noise profile: {profile}")
    layers = [profiles[profile]]
    if overrides_path:
        with open(overrides_path, encoding="utf-8") as source:
            layers.append(yaml.safe_load(source))
    return NoiseConfig.from_layers(*layers)


def parse_seed(value):
    try:
        seed = int(value)
    except (TypeError, ValueError) as error:
        raise ValueError("sensor noise seed must be a nonnegative integer") from error
    if seed < 0 or isinstance(value, (float, bool)):
        raise ValueError("sensor noise seed must be a nonnegative integer")
    return seed
