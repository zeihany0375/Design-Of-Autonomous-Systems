"""Compare stationary calibration under the former and revised stress profiles."""
import json
from pathlib import Path

import numpy as np

from mct443s_navigation.core.inertial import BiasCalibration, Imu
from mct443s_simulation.noise_config import load_profile
from mct443s_simulation.sensor_noise import ImuNoise

PROFILES = Path(__file__).resolve().parents[1] / "src/mct443s_simulation/config"


def calibrate(noise, seed):
    model = ImuNoise(noise.gyro, noise.accel, seed)
    calibration = BiasCalibration()
    samples = []
    for index in range(1001):
        stamp = index * .01
        rates, accel = model.measure(index * 10_000_000, [0., 0., 0.], [0., 0., 9.80665])
        samples.append(Imu(stamp, float(rates[2]), accel, noise.gyro.white_sigma[2]**2))
        if index >= 2 and index % 2 == 0:
            calibration.observe([0., 0.], samples[-3:], .02)
            if calibration.valid:
                return float(calibration.completed)
    return None


def main():
    results = {}
    for label, override in (("original", PROFILES / "stress_original.yaml"), ("revised", None)):
        noise = load_profile(PROFILES / "sensor_noise.yaml", "stress", override)
        times = [calibrate(noise, seed) for seed in range(443, 507)]
        valid = [stamp for stamp in times if stamp is not None]
        results[label] = dict(seeds=[443, 506], calibrated=len(valid), total=len(times),
                              median_seconds=float(np.median(valid)) if valid else None,
                              latest_seconds=max(valid) if valid else None, completion_seconds=times)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
