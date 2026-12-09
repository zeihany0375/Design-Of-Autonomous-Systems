"""Generate independent analytic motion truth and encoder/IMU samples."""

import numpy as np

from .model import Rig


JOINTS = ("Left_Wheel_Joint", "Right_Wheel_Joint")
# Duration seconds, axle speed m/s, yaw rate rad/s.
SCENES = {
    "stationary": (2., 0., 0.),
    "straight": (2., 0.5, 0.),
    "rotation": (2., 0., np.pi / 4),
    "curve": (2., np.pi / 4, np.pi / 4),
}


def trajectory(scene, time, rig=Rig()):
    _, speed, rate = SCENES[scene]
    time = np.asarray(time)
    yaw = rate * time
    arc = (np.stack((np.sin(yaw), 1 - np.cos(yaw)), axis=-1) * (speed / rate)
           if rate else np.stack((speed * time, np.zeros_like(time)), axis=-1))
    axle = arc - [rig.axle_offset, 0]
    base = axle + rig.axle_offset * np.stack((np.cos(yaw), np.sin(yaw)), axis=-1)
    return dict(time_s=time, axle_m=axle, base_m=base, yaw_rad=yaw,
                speed_mps=np.full_like(yaw, speed), rate_radps=np.full_like(yaw, rate))


def wheel_samples(scene, times, rig=Rig()):
    _, speed, rate = SCENES[scene]
    speeds = speed + np.array([-1, 1]) * rate * rig.track / 2
    rates = speeds * np.asarray(rig.wheel_signs) / rig.radii
    positions = np.asarray(times)[..., None] * rates
    if rig.ticks_per_turn:
        step = 2 * np.pi / rig.ticks_per_turn
        positions = np.rint(positions / step) * step
    if rig.wrap_wheels:
        positions = (positions + np.pi) % (2 * np.pi) - np.pi
    return positions


def imu_samples(scene, times, rig=Rig(), seed=443):
    _, speed, rate = SCENES[scene]
    shape = np.asarray(times).shape + (3,)
    rng = np.random.default_rng(seed)
    gyro = np.broadcast_to([0., 0., rate], shape) + np.asarray(rig.gyro_bias)
    x, y, _ = rig.imu_xyz
    # Level aligned mount: lateral acceleration at axle plus centripetal
    # acceleration from the lever arm, and +g specific force at rest.
    accel = np.broadcast_to([-rate**2 * (x + rig.axle_offset),
                             speed * rate - rate**2 * y, 9.80665], shape)
    return (gyro + rng.normal(0, rig.gyro_noise, shape),
            accel + rig.accel_bias + rng.normal(0, rig.accel_noise, shape))


def measurements(scene, rig=Rig(), seed=443):
    duration, _, _ = SCENES[scene]
    wheel_time = np.arange(round(duration * rig.wheel_hz) + 1) / rig.wheel_hz
    imu_time = np.arange(round(duration * rig.imu_hz) + 1) / rig.imu_hz
    gyro, accel = imu_samples(scene, imu_time, rig, seed)
    return dict(wheel_time_s=wheel_time, joint_rad=wheel_samples(scene, wheel_time, rig),
                imu_time_s=imu_time, gyro_radps=gyro, accel_mps2=accel)
