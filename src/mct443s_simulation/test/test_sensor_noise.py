from dataclasses import replace
from math import tau
from pathlib import Path

import numpy as np
import pytest

from mct443s_simulation.camera_delay import CameraDelay
from mct443s_simulation.noise_config import (
    AccelConfig, CameraConfig, EncoderConfig, GyroConfig, LidarConfig, NoiseConfig,
    load_profile, parse_seed,
)
from mct443s_simulation.sensor_noise import (
    CameraNoise, EncoderNoise, ImuNoise, LidarNoise, add_white_covariance,
)


PROFILES = Path(__file__).resolve().parents[1] / "config" / "sensor_noise.yaml"
SEED = 443
WHEELS = ("Right_Wheel_Joint", "Left_Wheel_Joint", "Other_Joint")
GRAVITY = (0.0, 0.0, 9.80665)
ZERO = (0.0, 0.0, 0.0)
TIMESTEP_NS = 10_000_000


def test_baseline_identity():
    config = load_profile(PROFILES, "baseline")
    position, velocity = [1.23], [-2.34]
    rates, accel = ImuNoise(config.gyro, config.accel, SEED).measure(0, ZERO, GRAVITY)
    assert rates is ZERO and accel is GRAVITY
    actual = EncoderNoise(config.encoder).measure(0, WHEELS[:1], position, velocity)
    assert actual[0] is position and actual[1] is velocity
    scan = [float("nan"), float("inf"), 2.3]
    assert LidarNoise(config.lidar, SEED).measure(0, scan, .02, 12) is scan
    image = bytes([0, 101, 255])
    assert CameraNoise(config.camera, SEED).measure(0, image, 1, 1, 3, "rgb8") is image
    assert config.bridge_remappings() == [("/joint_states", "/sim/joint_states/raw")]


def test_profile_and_partial_overrides(tmp_path):
    overrides = tmp_path / "noise.yaml"
    overrides.write_text("camera:\n  pixel_sigma: 0\ngyro:\n  white_sigma: [0.0, 0.001, 0.0]\n",
                         encoding="utf-8")
    nominal = load_profile(PROFILES, "nominal", overrides)
    assert nominal.encoder.counts_per_revolution == 224
    assert nominal.gyro.initial_bias == (0, 0, .018)
    assert nominal.gyro.white_sigma == (0, .001, 0)
    assert nominal.bridge_remappings() == [("/joint_states", "/sim/joint_states/raw")]
    stress = load_profile(PROFILES, "stress")
    assert stress.gyro.walk_intensity == (1.5e-6,) * 3
    assert stress.accel.white_sigma == (.035,) * 3
    assert stress.gyro.initial_bias == (0., 0., .022)
    assert stress.gyro.white_sigma == (.012,) * 3
    assert stress.camera.pixel_sigma == 4
    assert stress.lidar.dropout_probability == .002
    assert len(stress.bridge_remappings()) == 2
    assert parse_seed("443") == SEED


@pytest.mark.parametrize("settings", [
    {"imu": {}}, {"camera": None}, {"lidar": {"sigam": 0.01}},
    {"lidar": {"dropout_probability": 1.01}}, {"lidar": {"outlier_probability": -.1}},
    {"encoder": {"counts_per_revolution": True}}, {"encoder": {"counts_per_revolution": -1}},
    {"camera": {"blur_width": 4}}, {"camera": {"brightness_sigma": -1}},
    {"gyro": {"white_sigma": [0, 0]}}, {"gyro": {"walk_intensity": [0, 0, -1]}},
    {"accel": {"bias": [0, 0, float("nan")]}},
])
def test_invalid_configuration(settings):
    with pytest.raises(ValueError):
        NoiseConfig.from_layers(settings)


@pytest.mark.parametrize("seed", ("-1", "one", 3.14, True))
def test_invalid_seeds(seed):
    with pytest.raises(ValueError):
        parse_seed(seed)


def test_encoder_continuous_signs_and_consistent_velocity():
    model = EncoderNoise(EncoderConfig(600))
    step = tau / 600
    clean = [(1200 + .4) * step, (-1800 - .4) * step, 212.]
    first, speed = model.measure(10_000_000, WHEELS, clean, [5., -10., 11.])
    assert first == pytest.approx([2 * tau, -3 * tau, 212.])
    assert speed == [0., 0., 11.]
    second, speed = model.measure(30_000_000, WHEELS, [clean[0] + step, clean[1] - step, 212.],
                                  [5., -10., 11.])
    assert speed == pytest.approx([step / .02, -step / .02, 11.])
    for stamp in (50_000_000, 50_000_000, 70_000_000, 1):
        angles, speed = model.measure(stamp, WHEELS, second, [5., -10., 11.])
        assert angles == second
        assert speed == [0., 0., 11.]
    assert model.measure(0, WHEELS, first, [5., -10., 11.])[1] == [0., 0., 11.]
    assert model.measure(2, WHEELS, first, [])[1] == []


def test_seed_reproducibility_and_independent_streams():
    profile = load_profile(PROFILES, "nominal")
    gyro_only = ImuNoise(profile.gyro, AccelConfig(), SEED)
    both = ImuNoise(profile.gyro, profile.accel, SEED)
    other_seed = ImuNoise(profile.gyro, profile.accel, SEED + 1)
    lidar = LidarNoise(profile.lidar, SEED)
    lidar_with_fault = LidarNoise(replace(profile.lidar, dropout_probability=.2), SEED)
    camera = CameraNoise(profile.camera, SEED)
    camera_peer = CameraNoise(profile.camera, SEED)
    image = bytes([128] * 64)
    for k in range(10):
        stamp = k * TIMESTEP_NS
        reference = gyro_only.measure(stamp, ZERO, GRAVITY)[0]
        assert np.array_equal(both.measure(stamp, ZERO, GRAVITY)[0], reference)
        assert not np.array_equal(other_seed.measure(stamp, ZERO, GRAVITY)[0], reference)
        first_scan = lidar.measure(stamp, [3.0] * 40, .02, 12.0)
        second_scan = lidar_with_fault.measure(stamp, [3.0] * 40, .02, 12.0)
        valid = np.isfinite(second_scan)
        assert np.array_equal(np.asarray(first_scan)[valid], np.asarray(second_scan)[valid])
        assert camera.measure(stamp, image, 8, 8, 8, "mono8") == camera_peer.measure(
            stamp, image, 8, 8, 8, "mono8"
        )


@pytest.mark.parametrize("profile_name", ("nominal", "stress"))
def test_white_noise_statistics(profile_name):
    profile = load_profile(PROFILES, profile_name)
    imu = ImuNoise(replace(profile.gyro, walk_intensity=ZERO), profile.accel, SEED)
    samples = [imu.measure(k * TIMESTEP_NS, ZERO, GRAVITY) for k in range(10_000)]
    gyro, accel = np.asarray(samples).transpose(1, 0, 2)
    for name, samples, center, sigma in (
        ("gyro", gyro, profile.gyro.initial_bias, profile.gyro.white_sigma),
        ("accel", accel, GRAVITY, profile.accel.white_sigma),
    ):
        errors = samples - center
        observed = errors.std(axis=0, ddof=1)
        print(profile_name, name, "mean", errors.mean(axis=0), "std", observed)
        np.testing.assert_allclose(errors.mean(axis=0), 0, atol=max(sigma) * .04)
        np.testing.assert_allclose(observed, sigma, rtol=.04)


def test_fixed_bias_and_gravity():
    settings = GyroConfig(initial_bias=(0.0, 0.0, .018))
    model = ImuNoise(settings, AccelConfig(bias=(.01, -.02, .03)), SEED)
    for stamp in (0, 15, 25_000_000, 3):
        rates, accel = model.measure(stamp, ZERO, GRAVITY)
        assert rates == pytest.approx(settings.initial_bias)
        assert accel == pytest.approx((.01, -.02, GRAVITY[2] + .03))


def test_walk_variance_uses_acquisition_time():
    intensity = 1e-5
    model = ImuNoise(GyroConfig(walk_intensity=(0.0, 0.0, intensity)), AccelConfig(), SEED)
    rng = np.random.default_rng(10)
    stamps = np.insert(np.cumsum(rng.choice([10_000_000, 40_000_000], 10_000)), 0, 0)
    bias = [model.measure(stamp, ZERO, GRAVITY)[0][2] for stamp in stamps]
    assert bias[0] == 0
    observed = np.var(np.diff(bias) / np.sqrt(np.diff(stamps) * 1e-9), ddof=1)
    print("gyro yaw walk intensity", observed)
    assert observed == pytest.approx(intensity, rel=.05)
    assert model.measure(stamps[-1], ZERO, GRAVITY)[0][2] == bias[-1]


def test_backward_stamps_and_explicit_reset_replay_epoch():
    config = load_profile(PROFILES, "nominal")
    gyro = replace(config.gyro, initial_bias_sigma=(0.01, 0.01, 0.01))
    imu = ImuNoise(gyro, config.accel, SEED)
    lidar = LidarNoise(config.lidar, SEED)
    camera = CameraNoise(config.camera, SEED)
    image = bytes([128] * 16)

    def epoch(start):
        return [
            (np.asarray(imu.measure(t, ZERO, GRAVITY)).tolist(),
             lidar.measure(t, [2., 3.], .02, 12.),
             camera.measure(t, image, 4, 4, 4, "mono8"))
            for t in (start, start + TIMESTEP_NS, start + 2 * TIMESTEP_NS)
        ]

    reference = epoch(10_000_000_000)
    assert epoch(0) == reference
    for model in (imu, lidar, camera):
        model.reset()
    assert epoch(100_000_000_000) == reference
    initial_only = GyroConfig(initial_bias=gyro.initial_bias, initial_bias_sigma=gyro.initial_bias_sigma)
    rng_bias = ImuNoise(initial_only, AccelConfig(), SEED)
    first = rng_bias.measure(0, ZERO, GRAVITY)[0]
    assert not np.array_equal(first, gyro.initial_bias)
    assert np.array_equal(first, rng_bias.measure(TIMESTEP_NS, ZERO, GRAVITY)[0])


def test_imu_covariance_preserves_correlations_and_ignores_bias():
    prior = [.3, .02, 0., .02, .2, 0., 0., 0., .1]
    gyro = GyroConfig(white_sigma=(.01, .02, .03), initial_bias=(0.0, 0.0, .05),
                      walk_intensity=(.01, .01, .01))
    expected = np.asarray(prior).reshape(3, 3) + np.diag([.0001, .0004, .0009])
    assert add_white_covariance(prior, gyro.white_sigma) == pytest.approx(expected.ravel())
    assert add_white_covariance([0.] * 9, (.025,) * 3) == pytest.approx(
        np.diag([.025 ** 2] * 3).ravel()
    )
    unavailable = [-1.] + [0.] * 8
    invalid = [-2.] + [0.] * 8
    assert add_white_covariance(unavailable, gyro.white_sigma) is unavailable
    assert add_white_covariance(invalid, gyro.white_sigma) is invalid
    assert add_white_covariance(prior, ZERO) is prior


def test_lidar_preserves_source_invalid_values_and_marks_faults_unknown():
    raw = [float("nan"), float("-inf"), float("inf"), .01, 12.1, 12.0, 11.9999995, 4.0]
    model = LidarNoise(LidarConfig(dropout_probability=1), SEED)
    result = model.measure(0, raw, .02, 12.0)
    np.testing.assert_array_equal(result[:-1], raw[:-1])
    assert np.isnan(result[-1])
    assert np.isnan(LidarNoise(LidarConfig(range_bias=-.02), SEED).measure(0, [.03], .02, 12.)[0])
    assert np.isnan(LidarNoise(LidarConfig(range_bias=.02), SEED).measure(0, [11.99], .02, 12.)[0])
    outlier = LidarNoise(LidarConfig(outlier_probability=1), SEED).measure(0, [4.], .02, 12.)[0]
    assert .02 <= outlier < 12 and outlier != 4


@pytest.mark.parametrize("profile_name", ("nominal", "stress"))
def test_lidar_statistics(profile_name):
    settings = load_profile(PROFILES, profile_name).lidar
    model = LidarNoise(settings, SEED)
    scans = [model.measure(k * 100_000_000, [4.] * 450, .02, 12.) for k in range(200)]
    errors = np.asarray(scans) - 4.
    observed, dropout = np.nanstd(errors, ddof=1), np.isnan(errors).mean()
    print(profile_name, "LiDAR mean", np.nanmean(errors), "std", observed, "dropout", dropout)
    assert abs(np.nanmean(errors)) < .0005
    assert observed == pytest.approx(settings.range_sigma, rel=.02)
    assert dropout == pytest.approx(settings.dropout_probability, abs=.003)


@pytest.mark.parametrize("encoding,channels", (("mono8", 1), ("rgb8", 3), ("bgr8", 3)))
def test_camera_clipping_encoding_dimensions_and_row_padding(encoding, channels):
    width, height = 200, 60
    step = width * channels + 2
    row = bytes([0, 255] * (width * channels // 2) + [31, 37])
    raw = row * height
    model = CameraNoise(CameraConfig(pixel_sigma=80), SEED)
    result = model.measure(0, raw, width, height, step, encoding)
    pixels = np.frombuffer(result, dtype=np.uint8).reshape(height, step)
    assert result != raw and len(result) == len(raw)
    assert (pixels[:, -2:] == [31, 37]).all()
    assert pixels.min() == 0 and pixels.max() == 255
    with pytest.raises(ValueError, match="stride"):
        model.measure(1, raw, width, height, step - 1, encoding)
    with pytest.raises(ValueError, match="encoding"):
        model.measure(1, raw, width, height, step, "mono16")


def test_camera_blur_and_brightness_can_run_independently():
    image = bytes([0, 120, 0, 0])
    blur = CameraNoise(CameraConfig(blur_width=3), SEED)
    assert blur.measure(0, image, 4, 1, 4, "mono8") == bytes([40, 40, 40, 0])
    brightness = CameraNoise(CameraConfig(brightness_sigma=40), SEED)
    frame = bytes([120] * 9)
    frames = [brightness.measure(k, frame, 3, 3, 3, "mono8") for k in range(5)]
    assert all(len(set(result)) == 1 for result in frames)
    assert len(set(frames)) > 1


def test_camera_can_reuse_ros_message_buffer():
    config = CameraConfig(pixel_sigma=3)
    original = bytes([128, 90, 22, 38, 19, 0, 56, 255] * 2)
    expected = CameraNoise(config, SEED).measure(0, original, 2, 2, 8, "rgb8")
    mutable = bytearray(original)
    result = CameraNoise(config, SEED).measure(0, mutable, 2, 2, 8, "rgb8", in_place=True)
    assert result is mutable and result == expected


@pytest.mark.parametrize("profile_name", ("nominal", "stress"))
def test_camera_noise_statistics(profile_name):
    settings = load_profile(PROFILES, profile_name).camera
    model = CameraNoise(settings, SEED)
    frame = bytes([128] * (640 * 480 * 3))
    result = model.measure(0, frame, 640, 480, 640 * 3, "rgb8")
    error = np.frombuffer(result, dtype=np.uint8).astype(float) - 128
    print(profile_name, "camera mean", error.mean(), "std", error.std(ddof=1))
    assert abs(error.mean()) < .05
    assert error.std(ddof=1) == pytest.approx(settings.pixel_sigma, rel=.02)


def test_wheel_sampling():
    from mct443s_simulation.sensor_noise import WheelSampler

    sampler = WheelSampler()
    expected = list(range(0, 1_000_000_000, 20_000_000))
    for step in (1_000_000, 20_000_000):
        sampler.reset()
        assert [t for t in range(0, 1_000_000_000, step) if sampler.accept(t)] == expected
        assert not sampler.accept(expected[-1])
        assert sampler.accept(1_103_000_000)
        assert not sampler.accept(1_104_000_000)
        assert sampler.accept(1_120_000_000)


def test_camera_delay_holds_pairs_back():
    config = NoiseConfig.from_layers({"camera": {"delivery_delay_s": .05}})
    assert ("/camera/camera_info", "/sim/camera/camera_info") in config.bridge_remappings()
    delay = CameraDelay(config.camera.delivery_delay_s)
    delay.receive(1_000_000_000, "image", "picture")
    assert delay.release(1_100_000_000) == []
    delay.receive(1_000_000_000, "info", "calibration")
    assert delay.release(1_049_999_999) == []
    assert delay.release(1_050_000_000) == [("picture", "calibration")]
    assert delay.release(1_060_000_000) == []


@pytest.mark.parametrize("value", [-.1, 1.001])
def test_invalid_camera_delay(value):
    with pytest.raises(ValueError):
        NoiseConfig.from_layers({"camera": {"delivery_delay_s": value}})
