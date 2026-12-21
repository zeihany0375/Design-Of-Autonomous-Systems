"""Batch 3 signed wheel residuals, identification, and paired B4 replay."""

import argparse
from dataclasses import asdict, replace
import json
from math import log
from pathlib import Path

import numpy as np

from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.kinematics import Geometry, wrap
from mct443s_navigation.fixtures.estimation_cases import recording
from mct443s_navigation.fixtures.motion import trajectory
from run import replay, rms, write


POSITION_95 = -2 * log(.05)
HEADING_95 = 1.959963984540054
NEES_95 = (.215795, 9.348404)  # Equal-tail marginal interval for three degrees of freedom.
PROVISIONAL = 1e-5
METHODS = ("M1", "M2", "M6")
GEOMETRY = Geometry(ticks=600)
ID_SEEDS = {1.: tuple(range(443, 448)), 2.: tuple(range(448, 453))}
HELD_OUT_SEEDS = tuple(range(901, 906))
SENSOR = dict(ticks=600, bias=.018, gyro_noise=.01, accel_noise=.025,
              jitter=.0005, delivery=.003)
SLIP = (.06, .02)


def rotate(xy, angle):
    x, y = np.asarray(xy).T
    c, s = np.cos(angle), np.sin(angle)
    return np.stack((c * x - s * y, s * x + c * y), axis=-1)


def signed_arc(start, end):
    """Invert the planar exponential into longitudinal, lateral and yaw increments."""
    angle = wrap(end[:, 2] - start[:, 2])
    local = rotate(end[:, :2] - start[:, :2], -start[:, 2] - angle / 2)
    return local / np.sinc(angle[:, None] / (2 * np.pi)), angle


def align_truth(stamps, poses, requested, *, shift_m=0., max_gap=.10):
    """Interpolate only supported stamps, shift the body point, and express in local odom."""
    stamps, poses, requested = map(np.asarray, (stamps, poses, requested))
    if (stamps.ndim != 1 or requested.ndim != 1 or not len(stamps) or not len(requested)
            or poses.shape != (len(stamps), 3) or not np.isfinite(poses).all()
            or not np.isfinite(stamps).all() or not np.isfinite(requested).all()
            or np.any(np.diff(stamps) <= 0) or np.any(np.diff(requested) <= 0)
            or not np.isfinite([shift_m, max_gap]).all() or max_gap <= 0):
        raise ValueError("invalid ground-truth alignment inputs")
    right = np.searchsorted(stamps, requested)
    inside = (right > 0) & (right < len(stamps))
    nearest = np.minimum(right, len(stamps) - 1)
    exact = stamps[nearest] == requested
    result = np.full((len(requested), 3), np.nan)
    result[exact] = poses[nearest[exact]]

    candidate = np.flatnonzero(inside & ~exact)
    step = stamps[right[candidate]] - stamps[right[candidate] - 1]
    candidate = candidate[step <= max_gap + 1e-12]
    hi = right[candidate]
    fraction = (requested[candidate] - stamps[hi - 1]) / (stamps[hi] - stamps[hi - 1])
    a, b = poses[hi - 1], poses[hi]
    travel, angle = signed_arc(a, b)
    turn = angle * fraction
    xy = travel * (fraction * np.sinc(turn / (2 * np.pi)))[:, None]
    result[candidate, :2] = a[:, :2] + rotate(xy, a[:, 2] + turn / 2)
    result[candidate, 2] = a[:, 2] + turn
    if not np.isfinite(result[0]).all():
        raise ValueError("ground truth must bracket the first wheel acquisition")

    result[:, :2] += rotate(np.array([shift_m, 0.]), result[:, 2])
    origin = result[0].copy()
    result[:, :2] = rotate(result[:, :2] - origin[:2], -origin[2])
    result[:, 2] = wrap(result[:, 2] - origin[2])
    return result


def wheel_residuals(axle, joint_positions, geometry):
    """Return signed terminal residual, absolute measured travel, and lateral travel."""
    axle = np.asarray(axle)
    joints = np.asarray(joint_positions)
    if (len(axle) < 2 or axle.shape != (len(joints), 3) or joints.shape != (len(axle), 2)
            or not np.isfinite(axle).all() or not np.isfinite(joints).all()):
        raise ValueError("identification requires complete matched wheel and axle samples")
    travel, yaw = signed_arc(axle[:-1], axle[1:])
    equivalent = travel[:, :1] + yaw[:, None] * (geometry.track / 2) * [-1, 1]
    delta = np.diff(joints, axis=0)
    if geometry.wrapped:
        delta = wrap(delta)
    measured = delta * [geometry.radius_left * geometry.left_sign,
                        geometry.radius_right * geometry.right_sign]
    return (equivalent - measured).sum(axis=0), np.abs(measured).sum(axis=0), np.abs(travel[:, 1]).sum()


def fit_coefficient(distance, excess_variance):
    distance, excess_variance = map(lambda x: np.asarray(x, dtype=float), (distance, excess_variance))
    if (distance.shape != excess_variance.shape or not np.isfinite(distance).all()
            or not np.isfinite(excess_variance).all() or np.any(distance < 0) or not np.any(distance > 0)):
        raise ValueError("fit requires finite variances and positive travel exposure")
    return max(0., float(np.sum(distance * excess_variance) / np.sum(distance ** 2)))


def identify(groups, study):
    """Fit reference-subtracted variances. Each array is paired trials × wheels × [residual, travel]."""
    rows = []
    for distance, (reference, disturbed) in groups.items():
        for wheel, name in enumerate(("left", "right")):
            ref_error, ref_travel = reference[:, wheel].T
            error, travel = disturbed[:, wheel].T
            rows.append(dict(study=study, target_m=distance, wheel=name, repetitions=len(error),
                             reference_mean_m=ref_error.mean(), disturbed_mean_m=error.mean(),
                             reference_variance_m2=ref_error.var(ddof=1), disturbed_variance_m2=error.var(ddof=1),
                             reference_travel_m=ref_travel.mean(), disturbed_travel_m=travel.mean(),
                             excess_variance_m2=error.var(ddof=1) - ref_error.var(ddof=1)))
    fitted = fit_coefficient([r["disturbed_travel_m"] for r in rows], [r["excess_variance_m2"] for r in rows])
    rng = np.random.default_rng(1703)
    # Resample entire reference/disturbed pairs within each independent distance group.
    exposure, excess = [], []
    for reference, disturbed in groups.values():
        indices = rng.integers(len(reference), size=(1000, len(reference)))
        exposure.append(disturbed[indices, :, 1].mean(axis=1))
        excess.append(disturbed[indices, :, 0].var(axis=1, ddof=1) - reference[indices, :, 0].var(axis=1, ddof=1))
    d, v = np.concatenate(exposure, axis=1), np.concatenate(excess, axis=1)
    bootstrap = np.maximum(0., (d * v).sum(axis=1) / (d * d).sum(axis=1))
    return rows, dict(coefficient_m=fitted, paired_bootstrap_95_m=np.quantile(bootstrap, [.025, .975]).tolist())


def controlled_groups(repetitions=1024, coefficient=PROVISIONAL):
    rng = np.random.default_rng(441)
    groups = {}
    for distance in (1., 2.):
        time = np.linspace(0., distance / .5, round(distance / .5 * 50) + 1)
        truth = trajectory("straight", time)["axle_m"]
        ideal = np.repeat(np.diff(truth[:, :1], axis=0), 2, axis=1)
        shape = (repetitions, len(time), 2)
        reference = ideal + np.diff(rng.normal(0., GEOMETRY.wheel_sigma_m, shape), axis=1)
        disturbed = reference + rng.normal(size=reference.shape) * np.sqrt(coefficient * np.abs(ideal))
        groups[distance] = tuple(np.stack(((ideal - measured).sum(axis=1),
                                           np.abs(measured).sum(axis=1)), axis=-1)
                                 for measured in (reference, disturbed))
    return groups


def slip_groups():
    groups, rows = {}, []
    for distance in (1., 2.):
        stop = 2.4 + distance / .5
        count = round(stop * 50) + 1
        conditions = []
        for condition, slip in (("reference", (0., 0.)), ("disturbed", SLIP)):
            samples = []
            for seed in ID_SEEDS[distance]:
                data = recording("straight", seed, slip=slip, slip_span=(2.4, stop), **SENSOR)
                times = data.wheels[:count]
                axle = align_truth(times, data.targets[:count, :3], times, shift_m=-GEOMETRY.offset)
                joints = [values for _, kind, stamp, values, _ in data.events
                          if kind == "wheel" and stamp <= times[-1]]
                # At the configured delivery jitter, wheel delivery order is source order.
                residual, exposure, lateral = wheel_residuals(axle, joints, GEOMETRY)
                samples.append(np.stack((residual, exposure), axis=-1))
                rows.append(dict(target_m=distance, condition=condition, seed=seed,
                                 left_residual_m=residual[0], right_residual_m=residual[1],
                                 left_travel_m=exposure[0], right_travel_m=exposure[1], lateral_m=lateral))
            conditions.append(np.array(samples))
        groups[distance] = tuple(conditions)
    return groups, rows


def squared_distance(error, covariance):
    """Use a positive-definite solve; singular, asymmetric and invalid inputs are excluded."""
    if (not np.isfinite(error).all() or not np.isfinite(covariance).all()
            or not np.allclose(covariance, covariance.T, rtol=1e-8, atol=1e-14)):
        return np.nan
    try:
        factor = np.linalg.cholesky(covariance)
        whitened = np.linalg.solve(factor, error)
    except np.linalg.LinAlgError:
        return np.nan
    return float(whitened @ whitened)


def consistency(errors, covariances):
    return np.array([(squared_distance(e[:2], p[:2, :2]), squared_distance(e[2:], p[2:, 2:]),
                      squared_distance(e, p)) for e, p in zip(errors, covariances)]).reshape(-1, 3)


def matched_metrics(data, settings, geometry, truth, *, wait=.02, wheel_stale=.10, imu_stale=.05):
    _, _, rows, _, _ = replay(data, settings, geometry, wait, initial_yaw=0.,
                              wheel_stale=wheel_stale, imu_stale=imu_stale)
    valid = [i for i, t in enumerate(data.wheels) if t in rows and rows[t][0].valid]
    matched = [i for i in valid if np.isfinite(truth[i]).all()]
    motions = [rows[data.wheels[i]][0] for i in matched]
    estimates = np.asarray([m.pose for m in motions]).reshape(-1, 3)
    covariance = np.asarray([m.pose_cov for m in motions]).reshape(-1, 3, 3)
    errors = estimates - truth[matched]
    errors[:, 2] = wrap(errors[:, 2])
    position = np.linalg.norm(errors[:, :2], axis=1) * 1000
    heading = np.rad2deg(errors[:, 2])
    values = consistency(errors, covariance)
    pos, yaw, nees = (column[np.isfinite(column)] for column in values.T)
    terminal = bool(matched and matched[-1] == len(data.wheels) - 1)
    report = dict(seed=data.seed, method=settings.method, coefficient_m=geometry.motion_noise_per_m,
                  frames=len(data.wheels) - 1, valid_poses=len(valid), matched_poses=len(matched),
                  missing_truth=len(valid) - len(matched),
                  valid_pct=100 * len(valid) / (len(data.wheels) - 1),
                  position_rmse_mm=rms(position), heading_rmse_deg=rms(heading),
                  final_position_mm=float(position[-1]) if terminal else None,
                  final_heading_deg=float(abs(heading[-1])) if terminal else None,
                  horizontal_coverage_pct=100 * float(np.mean(pos <= POSITION_95)) if len(pos) else None,
                  heading_coverage_pct=100 * float(np.mean(yaw <= HEADING_95 ** 2)) if len(yaw) else None,
                  mean_nees_3=float(nees.mean()) if len(nees) else None,
                  terminal_nees_3=float(values[-1, 2]) if terminal and np.isfinite(values[-1, 2]) else None,
                  horizontal_cov_excluded=len(matched) - len(pos),
                  heading_cov_excluded=len(matched) - len(yaw), nees_cov_excluded=len(matched) - len(nees),
                  terminal_status=rows[data.wheels[-1]][0].status if data.wheels[-1] in rows else "MISSING")
    trace = (data.wheels[matched] - data.wheels[0], truth[matched], estimates, errors, covariance)
    return report, trace


def compare(recordings, geometry, coefficient, settings=Settings(), **alignment):
    results, representative = [], {}
    for index, (data, truth) in enumerate(recordings):
        for method in METHODS:
            for model, value in (("original", 0.), ("extended", coefficient)):
                row, trace = matched_metrics(data, replace(settings, method=method),
                                             replace(geometry, motion_noise_per_m=value), truth, **alignment)
                results.append(dict(model=model, **row))
                if index == 0:
                    representative[method, model] = trace
    return results, representative


def summarize(results):
    groups = {}
    for row in results:
        groups.setdefault((row["method"], row["model"]), []).append(row)
    columns = ("position_rmse_mm", "heading_rmse_deg", "final_position_mm", "final_heading_deg", "valid_pct",
               "horizontal_coverage_pct", "heading_coverage_pct", "mean_nees_3", "terminal_nees_3")
    output = []
    for (method, model), rows in groups.items():
        summary = dict(method=method, model=model, coefficient_m=rows[0]["coefficient_m"], trials=len(rows))
        for column in columns:
            values = [r[column] for r in rows if r[column] is not None]
            summary[column] = float(np.mean(values)) if values else None
        terminal = [r["terminal_nees_3"] for r in rows if r["terminal_nees_3"] is not None]
        summary["terminal_nees_evaluable"] = len(terminal)
        summary["terminal_nees_inside_95"] = sum(NEES_95[0] <= x <= NEES_95[1] for x in terminal)
        for column in ("horizontal_cov_excluded", "heading_cov_excluded", "nees_cov_excluded", "missing_truth"):
            summary[column] = sum(r[column] for r in rows)
        output.append(summary)
    return output


def main(out):
    from figures import motion_noise_figures

    out.mkdir(parents=True, exist_ok=True)
    controlled, known_fit = identify(controlled_groups(), "known_independent_errors")
    groups, residuals = slip_groups()
    slip, slip_fit = identify(groups, "systematic_slip_fixture")
    data = (recording("motion_noise", seed, slip=SLIP, slip_span=(2.4, 9.4), **SENSOR)
            for seed in HELD_OUT_SEEDS)
    results, representative = compare(((d, d.targets[:, :3]) for d in data), GEOMETRY, PROVISIONAL)
    write(out / "identification.csv", controlled + slip)
    write(out / "identification_trials.csv", residuals)
    write(out / "replays.csv", results)
    write(out / "comparison.csv", summarize(results))
    config = dict(known_injected_coefficient_m=PROVISIONAL, known_fit=known_fit, systematic_fit=slip_fit,
                  comparison_coefficient_m=PROVISIONAL, comparison_type="provisional_sensitivity",
                  geometry=asdict(GEOMETRY), settings=asdict(Settings()), sensor=SENSOR,
                  controlled_seed=441, controlled_repetitions_per_distance=1024, bootstrap_seed=1703,
                  bootstrap_repetitions=1000, identification_seeds=ID_SEEDS, held_out_seeds=HELD_OUT_SEEDS,
                  slip=SLIP, identification_trajectory="straight", held_out_trajectory="motion_noise",
                  wheel_hz=50, imu_hz=100, time_origin_s=1., position_chi2_95=POSITION_95,
                  heading_z_95=HEADING_95, nees_chi2_equal_tail_95=NEES_95)
    (out / "configuration.json").write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")
    motion_noise_figures(out, controlled, slip, known_fit, slip_fit, representative)
    print(json.dumps({"known_fit": known_fit, "systematic_fit": slip_fit, "comparison": summarize(results)}, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
