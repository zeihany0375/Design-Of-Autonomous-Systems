#!/usr/bin/env python3
"""Fit the motor model to step-test logs (hardware kit step 1). Prints values for robot_params.yaml.

Model (amrSim robot(), values at the wheel):
  steady state, wheel on blocks:  V = k_e w + R_a I_0 tanh(w / 0.5)
  steady state, robot on floor:   V = k_e w + R_a (I_0 + T_rr / k_t) tanh(w / 0.5)
  speed step on the floor:        time constant tau = r^2 m_eq R_a / (2 k_t k_e)   ->  k_t / R_a
R_a cannot be separated from k_t by speed data alone: measure it with a multimeter at the motor
terminals (rotor blocked, several positions) and pass --R-a; otherwise the datasheet value is used.

Usage:
    python3 tools/hw/fit_motor.py --blocks blocks.csv --floor floor.csv [--R-a 9.1] [--vbat 10.6]
    python3 tools/hw/fit_motor.py --demo        # synthetic data from the model: checks the fit itself
Outputs: a readable table (datasheet vs fitted, left/right mismatch), YAML lines to paste, and
WP4/results/plots/motor_fit.png.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from amr_control.params import load_params  # noqa: E402

CONFIG = Path(__file__).resolve().parents[2] / "config" / "robot_params.yaml"
PLOT = Path(__file__).resolve().parents[4] / "WP4" / "results" / "plots" / "motor_fit.png"


def load_log(path: Path, vbat: float | None) -> np.ndarray:
    """CSV from motor_step_test.py -> columns t, V_R, V_L, w_R, w_L (V = duty x V_bat)."""
    d = np.genfromtxt(path, delimiter=",", names=True)
    V_bat = d["V_bat_V"] if vbat is None else np.full(len(d), vbat)
    if np.all(np.isnan(V_bat)):
        raise SystemExit(f"{path}: no battery voltage logged. Pass --vbat <loaded battery voltage>.")
    V_bat = np.where(np.isnan(V_bat), np.nanmedian(V_bat), V_bat)
    return np.column_stack([d["time_s"], d["duty_R"] * V_bat, d["duty_L"] * V_bat, d["w_R_radps"], d["w_L_radps"]])


def steady_points(log: np.ndarray, wheel: int) -> tuple[np.ndarray, np.ndarray]:
    """Mean (V, w) over the last 40 % of every constant-voltage segment of one wheel (0 = R, 1 = L)."""
    V, w = log[:, 1 + wheel], log[:, 3 + wheel]
    edges = np.nonzero(np.abs(np.diff(V)) > 1e-6)[0] + 1
    points = []
    for start, end in zip(np.r_[0, edges], np.r_[edges, len(V)]):
        if end - start > 10:
            tail = slice(start + int(0.6 * (end - start)), end)
            points.append((np.mean(V[tail]), np.mean(w[tail])))
    p = np.array(points)
    return p[:, 0], p[:, 1]


def fit_steady(V: np.ndarray, w: np.ndarray) -> tuple[float, float]:
    """Least squares V = k_e w + c tanh(w / 0.5) over moving points: returns (k_e, c)."""
    moving = np.abs(w) > 1.0
    A = np.column_stack([w[moving], np.tanh(w[moving] / 0.5)])
    (k_e, c), *_ = np.linalg.lstsq(A, V[moving], rcond=None)
    return float(k_e), float(c)


def floor_steps(log: np.ndarray, wheel: int) -> list[tuple[float, float, float]]:
    """Fit w(t) = w_inf (1 - exp(-t / tau)) to every floor step from rest of one wheel.

    The steps are too short to settle, so the final speed w_inf is fitted instead of averaged.
    Returns (V [V], w_inf [rad/s], tau [s]) per step.
    """
    from scipy.optimize import curve_fit

    t, V, w = log[:, 0], log[:, 1 + wheel], log[:, 3 + wheel]
    starts = np.nonzero((np.abs(V[1:]) > 0.1) & (np.abs(V[:-1]) < 1e-6))[0] + 1
    out = []
    for s in starts:
        change = np.nonzero(np.abs(V[s:] - V[s]) > 1e-6)[0]
        end = s + (change[0] if len(change) else len(V) - s)
        tt, ww = t[s:end] - t[s], w[s:end]
        if len(tt) < 20 or abs(ww[-1]) < 2.0:
            continue
        (w_inf, tau), _ = curve_fit(lambda x, a, b: a * (1 - np.exp(-x / b)), tt, ww, p0=(ww[-1], 0.3))
        out.append((float(np.mean(V[s:end])), float(w_inf), float(tau)))
    if not out:
        raise SystemExit("No usable floor step found (need steps from rest with |w| > 2 rad/s).")
    return out


def demo_logs(P) -> tuple[np.ndarray, np.ndarray]:
    """Synthetic blocks and floor logs from the model (rotor inertia guessed), with encoder noise."""
    rng = np.random.default_rng(3)

    def run(floor: bool) -> np.ndarray:
        duties = [0.2, 0.35, 0.5, 0.6] if floor else [0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0, -0.3, -0.6, -1.0]
        rows, w, t, h = [], 0.0, 0.0, 0.001
        J_block = 2e-4  # wheel + gearbox + rotor inertia seen at the wheel [kg m^2], unknown on real hardware
        for duty in duties:
            for d, dur in ((0.0, 1.5), (duty, 2.5 if floor else 3.0)):
                V = d * P.V_bat
                for _ in range(int(dur / h)):
                    f = math.tanh(w / 0.5)
                    torque = P.k_t * ((V - P.k_e * w) / P.R_a - P.I_0 * f)
                    if floor:  # robot driving straight: both wheels move the equivalent mass
                        w += h * 2 * (torque - P.T_rr * f) / (P.r**2 * P.m_eq)
                    else:
                        w += h * torque / J_block
                    t += h
                    if round(t / h) % 10 == 0:
                        rows.append([t, d * P.V_bat, d * P.V_bat * 0.97, w + 0.05 * rng.standard_normal(),
                                     0.97 * w + 0.05 * rng.standard_normal()])
        return np.array(rows)

    return run(False), run(True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Fit k_e, k_t, I_0, T_rr from motor step logs.")
    parser.add_argument("--blocks", type=Path)
    parser.add_argument("--floor", type=Path)
    parser.add_argument("--R-a", type=float, help="measured winding resistance [ohm]")
    parser.add_argument("--vbat", type=float, help="battery voltage if /battery/state was not logged [V]")
    parser.add_argument("--demo", action="store_true", help="fit synthetic data from the model")
    args = parser.parse_args()
    P = load_params(CONFIG)
    if args.demo:
        blocks, floor = demo_logs(P)
    elif args.blocks and args.floor:
        blocks, floor = load_log(args.blocks, args.vbat), load_log(args.floor, args.vbat)
    else:
        raise SystemExit("Give --blocks and --floor CSV files (from motor_step_test.py), or --demo.")
    R_a = args.R_a or P.R_a
    fits = {}
    for wheel, name in ((0, "right"), (1, "left")):
        k_e, c_blocks = fit_steady(*steady_points(blocks, wheel))
        steps = np.array(floor_steps(floor, wheel))
        c_floor = float(np.mean(steps[:, 0] - k_e * steps[:, 1]))  # V - k_e w_inf = R_a (I_0 + T_rr / k_t)
        fits[name] = (k_e, c_blocks, c_floor, float(np.median(steps[:, 2])))
    k_e = np.mean([f[0] for f in fits.values()])
    c_blocks = np.mean([f[1] for f in fits.values()])
    c_floor = np.mean([f[2] for f in fits.values()])
    tau = np.mean([f[3] for f in fits.values()])
    k_t = P.r**2 * P.m_eq / (2 * k_e * tau) * R_a
    I_0 = c_blocks / R_a
    T_rr = (c_floor - c_blocks) * k_t / R_a
    mismatch = 100 * (fits["right"][0] - fits["left"][0]) / k_e

    print(f"\nMotor fit {'(DEMO: synthetic data)' if args.demo else ''}")
    print(f"{'quantity':<34}{'datasheet':>12}{'fitted':>12}  unit")
    for label, sheet, fitted, unit in [
        ("back-EMF constant k_e (at wheel)", P.k_e, k_e, "V s/rad"),
        ("torque constant k_t (at wheel)", P.k_t, k_t, "N m/A"),
        ("winding resistance R_a", P.R_a, R_a, "ohm"),
        ("friction current I_0", P.I_0, I_0, "A"),
        ("rolling resistance T_rr", P.T_rr, T_rr, "N m"),
        ("deadband voltage R_a I_0", P.R_a * P.I_0, c_blocks, "V"),
        ("speed time constant on floor", P.r**2 * P.m_eq * P.R_a / (2 * P.k_t * P.k_e), tau, "s"),
    ]:
        print(f"{label:<34}{sheet:>12.5g}{fitted:>12.5g}  {unit}")
    status = "PASS" if abs(mismatch) < 5 else "CHECK (> 5 %: wheels or motors differ)"
    print(f"{'left/right k_e mismatch':<34}{'':>12}{mismatch:>11.1f}%  {status}")
    if not args.R_a:
        print("R_a not measured: datasheet value used (k_t scales with it). Measure it and pass --R-a.")
    print("\nPaste into config/robot_params.yaml, then run generate_gains.py:")
    for key, value in (("identified_R_a", R_a), ("identified_k_t", k_t), ("identified_k_e", k_e),
                       ("identified_I_0", I_0), ("identified_T_rr", T_rr)):
        print(f"{key}: {value:.6g}")
    save_plot(blocks, fits, k_e, demo=args.demo)


def save_plot(blocks: np.ndarray, fits: dict, k_e: float, demo: bool = False) -> None:
    """Steady-state voltage vs speed with the fitted lines (one per wheel); --demo goes to motor_fit_demo.png."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 4.5))
    for wheel, (name, colour) in enumerate((("right", "#2ca02c"), ("left", "#9467bd"))):
        V, w = steady_points(blocks, wheel)
        ax.plot(w, V, "o", color=colour, label=f"{name} wheel, {'synthetic' if demo else 'measured'}")
        ws = np.linspace(w.min(), w.max(), 200)
        ax.plot(ws, fits[name][0] * ws + fits[name][1] * np.tanh(ws / 0.5), "--", color=colour, label=f"{name} fit")
    ax.set(xlabel="wheel speed w [rad/s]", ylabel="motor voltage V [V]",
           title=("DEMO (synthetic data). " if demo else "") + "Steady state on blocks: "
           f"V = k_e w + R_a I_0 tanh(w/0.5), k_e = {k_e:.4f} V s/rad")
    ax.grid(True)
    ax.legend(loc="best")
    fig.tight_layout()
    PLOT.parent.mkdir(parents=True, exist_ok=True)
    out = PLOT.with_name("motor_fit_demo.png") if demo else PLOT
    fig.savefig(out, dpi=150)
    print(f"plot saved to {out}")


if __name__ == "__main__":
    main()
