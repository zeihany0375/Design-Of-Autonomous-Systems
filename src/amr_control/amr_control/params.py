"""Robot parameters for controller C1 (port of amrSim parameter setup / MATLAB amrParams.m).

Reads ``config/robot_params.yaml`` and derives every model constant the controller needs:

* chassis with the added load (amrSim ``massAdd``): mass m [kg], COM offset d [m], yaw inertia I_A [kg m^2]
* equivalent mass m_eq [kg] and yaw inertia J_eq [kg m^2] including the wheels
* DC motor constants seen at the wheel: R_a [ohm], k_t [N m/A], k_e [V s/rad], friction current I_0 [A]
* rolling resistance per wheel T_rr [N m], top wheel speed w_max [rad/s], top speed v_top [m/s]
* LQR weights and the gain-scheduling speeds v_grid [m/s]

Values measured with the hardware kit (``identified_*`` keys) replace the datasheet values.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

KGF_CM_TO_NM = 0.0980665  # 1 kgf cm in N m


@dataclass(frozen=True)
class RobotParams:
    """Derived constants of the robot model (SI units, values at the wheel)."""

    m: float  # mass with added load [kg]
    d: float  # COM ahead of the axle [m]
    I_A: float  # yaw inertia about the COM [kg m^2]
    b: float  # track width [m]
    r: float  # wheel radius [m]
    I_w: float  # wheel inertia [kg m^2]
    Lw: float  # axle to caster [m]
    m_eq: float  # equivalent mass m + 2 I_w / r^2 [kg]
    J_eq: float  # equivalent yaw inertia about the axle [kg m^2]
    R_a: float  # winding resistance [ohm]
    k_t: float  # torque constant at the wheel [N m/A]
    k_e: float  # back-EMF constant at the wheel [V s/rad]
    I_0: float  # friction (no-load) current [A]
    T_rr: float  # rolling resistance torque per wheel [N m]
    I_stall: float  # stall current = driver current limit [A]
    G: float  # extra gear stage 21.3 / N [-]
    V_bat: float  # usable battery voltage [V]
    w_max: float  # top wheel speed at full battery voltage [rad/s]
    v_max: float  # cruise speed cap [m/s]
    v_top: float  # top speed min(v_max, w_max r) [m/s]
    a_max: float  # acceleration / braking limit [m/s^2]
    a_lat: float  # lateral acceleration limit [m/s^2]
    Ts: float  # controller sample time [s]
    Q_diag: tuple[float, ...]  # Bryson state weights 1/allowed^2 (before x Ts)
    R_diag: tuple[float, float]  # Bryson input weights 1/allowed^2 (before x Ts)
    v_grid: tuple[float, ...]  # gain-scheduling speeds [m/s]


def load_yaml(path: str | Path) -> dict:
    """Read a YAML file into a dict; raises a readable error if the file is missing."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"Parameter file not found: {path}. Check the launch file paths.")
    with path.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def _identified(raw: dict, key: str, datasheet_value: float) -> float:
    """Use the measured value when robot_params.yaml has one, else the datasheet value."""
    value = raw.get(key)
    return datasheet_value if value is None else float(value)


def build_params(raw: dict) -> RobotParams:
    """Derive all constants exactly as amrSim / amrParams.m do (same order of operations)."""
    m0, d0, b = raw["mass_base"], raw["com_offset_base"], raw["track_width"]
    # Added load sits at the axle, spread over b/2: shifts the COM back, adds yaw inertia.
    J_ax = raw["yaw_inertia_base"] + m0 * d0**2 + raw["mass_added"] * (b / 2) ** 2
    m = m0 + raw["mass_added"]
    d = m0 * d0 / m
    I_A = J_ax - m * d**2
    r, I_w, g = raw["wheel_radius"], raw["wheel_inertia"], raw["gravity"]

    T_stall = raw["motor_stall_torque_kgcm"] * KGF_CM_TO_NM
    V_rated, I_stall, I_nl = raw["motor_rated_voltage"], raw["motor_stall_current"], raw["motor_noload_current"]
    R_a = V_rated / I_stall
    k_t = T_stall / (I_stall - I_nl)
    k_e = (V_rated - R_a * I_nl) / (raw["motor_noload_speed_rpm"] * 2 * math.pi / 60)
    G = raw["motor_gear_ratio"] / raw["total_gear_ratio"]  # speed-up stage: speed x G, torque / G
    k_t, k_e = k_t / G, k_e / G
    T_rr = r * raw["rolling_coefficient"] * m * g * (1 - d / raw["axle_to_caster"]) / 2

    R_a = _identified(raw, "identified_R_a", R_a)
    k_t = _identified(raw, "identified_k_t", k_t)
    k_e = _identified(raw, "identified_k_e", k_e)
    I_0 = _identified(raw, "identified_I_0", I_nl)
    T_rr = _identified(raw, "identified_T_rr", T_rr)

    V_bat = raw["battery_voltage"]
    w_max = raw["speed_margin"] * (V_bat - R_a * (I_0 + T_rr / k_t)) / k_e
    v_top = min(raw["v_max"], w_max * r)
    v_grid = np.linspace(raw["schedule_v_min"], max(v_top, raw["schedule_v_floor"]), int(raw["schedule_points"]))
    allowed = (raw["allowed_e_y"], raw["allowed_e_psi_deg"] * math.pi / 180, raw["allowed_e_v"], raw["allowed_e_omega"])
    return RobotParams(
        m=m, d=d, I_A=I_A, b=b, r=r, I_w=I_w, Lw=raw["axle_to_caster"],
        m_eq=m + 2 * I_w / r**2, J_eq=I_A + m * d**2 + I_w * b**2 / (2 * r**2),
        R_a=R_a, k_t=k_t, k_e=k_e, I_0=I_0, T_rr=T_rr, I_stall=I_stall, G=G, V_bat=V_bat,
        w_max=w_max, v_max=raw["v_max"], v_top=v_top, a_max=raw["a_max"], a_lat=raw["a_lat_max"],
        Ts=raw["sample_time"], Q_diag=tuple(1.0 / np.array(allowed) ** 2),
        R_diag=(1.0 / raw["allowed_voltage"] ** 2, 1.0 / raw["allowed_voltage"] ** 2),
        v_grid=tuple(float(v) for v in v_grid),
    )


def load_params(path: str | Path) -> RobotParams:
    """Load robot_params.yaml and derive the model constants."""
    return build_params(load_yaml(path))


def default_config_dir() -> Path:
    """Folder with the package YAML files (source tree or installed share directory)."""
    source = Path(__file__).resolve().parent.parent / "config"
    if source.is_dir():
        return source
    from ament_index_python.packages import get_package_share_directory  # only when installed

    return Path(get_package_share_directory("amr_control")) / "config"


def load_core(config_dir: str | Path | None = None, lane_centres: tuple[float, ...] | None = None,
              actuation_delay: float | None = None):
    """Build a ready ControllerCore from robot_params.yaml, lqr_gains.yaml and controller.yaml.

    lane_centres / actuation_delay override controller.yaml (the simulator sets them per run).
    Returns (core, params).
    """
    from .core import ControllerCore, CoreConfig  # local import: core imports this module
    from .gains import load_gains

    folder = Path(config_dir) if config_dir else default_config_dir()
    P = load_params(folder / "robot_params.yaml")
    v_grid, K_sched = load_gains(folder / "lqr_gains.yaml")
    cfg = core_config(load_yaml(folder / "controller.yaml"), lane_centres, actuation_delay)
    return ControllerCore(P, v_grid, K_sched, cfg), P


def core_config(raw: dict, lane_centres: tuple[float, ...] | None = None, actuation_delay: float | None = None):
    """CoreConfig from the controller.yaml dict (task selects the lane centres)."""
    from .core import CoreConfig

    if lane_centres is None:
        lane_centres = tuple(raw["lane_centres_task1"] if int(raw["task"]) == 1 else raw["lane_centres_task2"])
    return CoreConfig(
        actuation_delay=raw["actuation_delay"] if actuation_delay is None else actuation_delay,
        cam_timeout_dr=raw["cam_timeout_dr"], cam_timeout_stop=raw["cam_timeout_stop"],
        sensor_timeout=raw["sensor_timeout"], overrun_limit=int(raw["overrun_limit"]),
        path_ds=raw["path_ds"], lane_centres=tuple(float(c) for c in lane_centres),
    )
