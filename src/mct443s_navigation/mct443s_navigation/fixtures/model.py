"""Synthetic rig settings. Positions are in metres and angles in radians."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Rig:
    # Exported URDF geometry (radius measured from the meshes).
    axle_offset: float = 0.057226
    track: float = 0.18850
    radii: tuple = (0.034, 0.034)
    wheel_signs: tuple = (-1, 1)
    camera_xyz: tuple = (0.10125, 0, 0.044742)
    camera_pitch: float = 0.32412
    lidar_xyz: tuple = (0.07822, 0, 0.1003)
    imu_xyz: tuple = (-0.00057449, 0.00023966, 0.07543)

    # Nominal LD06 settings. Sample count can be changed independently.
    scan_size: int = 450
    scan_hz: float = 10
    scan_min: float = 0.02
    scan_max: float = 12

    # Provisional bench settings.
    width: int = 640
    height: int = 480
    hfov_deg: float = 60
    camera_hz: float = 30
    base_height: float = 0.0155
    lane_width: float = 0.40
    tape_width: float = 0.019
    lane_width_convention: str = "center_to_center"
    front: float = 0.15
    rear: float = -0.12
    footprint_width: float = 0.23
    margin: float = 0.04
    horizon: float = 4
    wheel_hz: float = 50
    imu_hz: float = 100
    ticks_per_turn: int = 0
    wrap_wheels: bool = False
    gyro_bias: tuple = (0., 0., 0.)
    accel_bias: tuple = (0., 0., 0.)
    gyro_noise: float = 0.
    accel_noise: float = 0.
