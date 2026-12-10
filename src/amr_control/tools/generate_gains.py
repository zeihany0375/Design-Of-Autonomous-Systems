#!/usr/bin/env python3
"""Regenerate config/lqr_gains.yaml from config/robot_params.yaml (one command).

Builds the parameters exactly as amrSim, computes the scheduling speeds v_grid and the discrete
LQR gains K at each speed, writes the commented YAML with a generation header and prints a
readable gain table. Twin of MATLAB WP4/matlab/wp04_generateGains.m (gains equal to 1e-9).

Usage:
    ros2 run amr_control generate_gains.py         # writes into the source config folder
    python tools/generate_gains.py [--params FILE] [--out FILE]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_control.gains import gain_schedule, lin_model, write_gains, zoh  # noqa: E402
from amr_control.params import load_params  # noqa: E402

# Source config folder (also found through the symlink of a --symlink-install build).
SOURCE_CONFIG = Path(__file__).resolve().parents[1] / "config"
if not (SOURCE_CONFIG / "robot_params.yaml").is_file():  # plain install: use the share folder copy
    from amr_control.params import default_config_dir

    SOURCE_CONFIG = default_config_dir()


def print_gain_table(P, v_grid: np.ndarray, K_sched: np.ndarray) -> None:
    """Aligned table: derived constants, then gains and closed-loop stability per speed."""
    print("\nDerived robot and motor constants")
    for name, value, unit in [("m (with load)", P.m, "kg"), ("d (COM ahead of axle)", P.d, "m"),
                              ("m_eq", P.m_eq, "kg"), ("J_eq", P.J_eq, "kg m^2"), ("R_a", P.R_a, "ohm"),
                              ("k_t (at wheel)", P.k_t, "N m/A"), ("k_e (at wheel)", P.k_e, "V s/rad"),
                              ("T_rr", P.T_rr, "N m"), ("w_max", P.w_max, "rad/s"), ("v_top", P.v_top, "m/s")]:
        print(f"  {name:<24}{value:>12.6g}  {unit}")
    print("\nLQR gains K(v): U = U_ff - K e   (row R / row L)")
    print(f"  {'v [m/s]':>8}{'e_y [V/m]':>12}{'e_psi [V/rad]':>15}{'e_v [V/(m/s)]':>15}"
          f"{'e_Om [V/(rad/s)]':>18}{'max |pole|':>12}  stable")
    for v, K in zip(v_grid, K_sched):
        Ad, Bd = zoh(*lin_model(P, v), P.Ts)
        radius = max(abs(np.linalg.eigvals(Ad - Bd @ K)))
        for row, side in ((0, "R"), (1, "L")):
            tail = f"{radius:>12.4f}  {'PASS' if radius < 1 else 'FAIL'}" if row == 0 else ""
            label = f"{v:>8.3f}" if row == 0 else f"{'':>8}"
            print(f"  {label}{K[row, 0]:>12.2f}{K[row, 1]:>15.3f}{K[row, 2]:>15.3f}{K[row, 3]:>18.4f}{tail}  {side}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Regenerate lqr_gains.yaml from robot_params.yaml.")
    parser.add_argument("--params", type=Path, default=SOURCE_CONFIG / "robot_params.yaml")
    parser.add_argument("--out", type=Path, default=SOURCE_CONFIG / "lqr_gains.yaml")
    args = parser.parse_args()
    P = load_params(args.params)
    v_grid, K_sched = gain_schedule(P)
    write_gains(args.out, v_grid, K_sched, "tools/generate_gains.py (Python)", f"parameters {args.params.name}")
    print_gain_table(P, v_grid, K_sched)
    print(f"\nWrote {args.out}")


if __name__ == "__main__":
    main()
