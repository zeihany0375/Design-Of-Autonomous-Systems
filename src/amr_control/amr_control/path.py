"""Reference path (ports of amrSim ``buildPath``, ``lcSegs`` and the nearest-point/error code).

Segment format (also the /planning/path_segments message):
``[x0, y0, psi0, type, length, p1, p2, type, length, p1, p2, ...]`` (m, m, rad, then rows of 4):

=====  ====================  ===========================================
type   segment               parameters
=====  ====================  ===========================================
1      straight              length [m]
2      arc                   p1 = curvature [1/m]
3      clothoid              curvature p1 -> p2 [1/m] over the length
4      quintic lane change   length along the start heading, p1 = shift [m]
=====  ====================  ===========================================

Curvature kappa [1/m] and dkappa/ds [1/m^2] are analytic, so no noisy derivatives are needed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

SEARCH_BACK = 30  # nearest-point window behind the last index [samples]
SEARCH_AHEAD = 150  # nearest-point window ahead of the last index [samples]
SPEED_LOOKAHEAD = 2  # speed is read 2 samples (1 cm) ahead so the robot starts from rest


@dataclass
class Path:
    """Sampled path: position x, y [m], heading psi [rad], kappa [1/m], dkds [1/m^2], arc length s [m]."""

    x: np.ndarray
    y: np.ndarray
    psi: np.ndarray
    kappa: np.ndarray
    dkds: np.ndarray
    s: np.ndarray


def build_path(segments: np.ndarray, ds: float) -> Path:
    """Sample the segments every ds [m] (amrSim buildPath)."""
    segments = np.asarray(segments, dtype=float)
    xs, ys, psis, kappas, dks = [segments[0]], [segments[1]], [segments[2]], [0.0], [0.0]
    for typ, length, p1, p2 in segments[3:].reshape(-1, 4):
        n = max(1, math.ceil(length / ds - 1e-9))
        h = length / n
        j = np.arange(1, n + 1, dtype=float)
        x0, y0, psi0 = _last(xs), _last(ys), _last(psis)
        if int(typ) == 4:
            X_local = j * h
            xi = X_local / length
            Y_local = p1 * (10 * xi**3 - 15 * xi**4 + 6 * xi**5)
            y1 = p1 * (30 * xi**2 - 60 * xi**3 + 30 * xi**4) / length
            y2 = p1 * (60 * xi - 180 * xi**2 + 120 * xi**3) / length**2
            y3 = p1 * (60 - 360 * xi + 360 * xi**2) / length**3
            q = 1 + y1**2
            seg_x = x0 + X_local * math.cos(psi0) - Y_local * math.sin(psi0)
            seg_y = y0 + X_local * math.sin(psi0) + Y_local * math.cos(psi0)
            seg_psi = psi0 + np.arctan(y1)
            seg_kappa = y2 / q**1.5
            seg_dk = (y3 * q - 3 * y1 * y2**2) / q**3  # d(kappa)/ds, not d/dx
        else:
            k0 = 0.0 if int(typ) == 1 else p1
            c = (p2 - p1) / length if int(typ) == 3 else 0.0
            s_j = j * h
            seg_psi = psi0 + k0 * s_j + c * s_j**2 / 2
            psi_mid = psi0 + k0 * (s_j - h / 2) + c * (s_j - h / 2) ** 2 / 2  # heading mid-step
            seg_x = x0 + np.cumsum(h * np.cos(psi_mid))
            seg_y = y0 + np.cumsum(h * np.sin(psi_mid))
            seg_kappa = k0 + c * s_j
            seg_dk = c * np.ones(n)
        xs.append(seg_x)
        ys.append(seg_y)
        psis.append(seg_psi)
        kappas.append(seg_kappa)
        dks.append(seg_dk)
    x, y = np.hstack(xs), np.hstack(ys)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    return Path(x, y, np.hstack(psis), np.hstack(kappas), np.hstack(dks), s)


def _last(parts: list) -> float:
    """Last value of a list of scalars / arrays."""
    last = parts[-1]
    return float(last) if np.ndim(last) == 0 else float(last[-1])


def lane_change_segments(x0: float, y0: float, lane_changes: np.ndarray, x_end: float) -> np.ndarray:
    """Straight road along +x with quintic lane changes [x_start, length, shift] (amrSim lcSegs)."""
    segments = [x0, y0, 0.0]
    x = x0
    for x_start, length, shift in np.reshape(lane_changes, (-1, 3)):
        if x_start - x > 1e-9:
            segments += [1, x_start - x, 0, 0]
        segments += [4, length, shift, 0]
        x = x_start + length
    if x_end - x > 1e-9:
        segments += [1, x_end - x, 0, 0]
    return np.array(segments, dtype=float)


def global_nearest(path: Path, x: float, y: float) -> int:
    """Index of the path sample nearest to (x, y) over the whole path (used after a replan)."""
    return int(np.argmin((path.x - x) ** 2 + (path.y - y) ** 2))


def path_reference(
    path: Path, v: np.ndarray, dvds: np.ndarray, index: int, X: np.ndarray
) -> tuple[int, np.ndarray, np.ndarray]:
    """Nearest point in the window, reference and errors (amrSim main loop).

    X = [x, y, psi, v, Omega]. Returns (index, ref, e) with ref = [v_r, a_r, Omega_r, alpha_r]
    (m/s, m/s^2, rad/s, rad/s^2) and e = [e_y, e_psi, e_v, e_Omega] (m, rad, m/s, rad/s).
    """
    n = len(path.x)
    lo, hi = max(0, index - SEARCH_BACK), min(n, index + SEARCH_AHEAD + 1)
    index = lo + int(np.argmin((path.x[lo:hi] - X[0]) ** 2 + (path.y[lo:hi] - X[1]) ** 2))
    j_speed = min(index + SPEED_LOOKAHEAD, n - 1)
    psi_r, kappa, v_r = path.psi[index], path.kappa[index], v[j_speed]
    a_r = v_r * dvds[j_speed]
    omega_r = v_r * kappa
    alpha_r = a_r * kappa + v_r**2 * path.dkds[index]
    e_y = -math.sin(psi_r) * (X[0] - path.x[index]) + math.cos(psi_r) * (X[1] - path.y[index])
    e_psi = math.atan2(math.sin(X[2] - psi_r), math.cos(X[2] - psi_r))
    return index, np.array([v_r, a_r, omega_r, alpha_r]), np.array([e_y, e_psi, X[3] - v_r, X[4] - omega_r])
