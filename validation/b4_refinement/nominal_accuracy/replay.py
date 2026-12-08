"""Offline candidate replay through the B4 alignment and estimator."""

from dataclasses import replace
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.estimation import Estimator, Settings
from mct443s_navigation.core.inertial import Imu, ImuBuffer
from mct443s_navigation.core.kinematics import Geometry, relative, wrap
from mct443s_navigation.core.sensor_alignment import Alignment


def pieces(times, start, end):
    """Clipped time pieces within the same bracketing support as B4."""
    return np.maximum(0., np.minimum(times[1:], end)-np.maximum(times[:-1], start))


class CandidateBuffer(ImuBuffer):
    def __init__(self, method, reference=None):
        super().__init__()
        self.method = method
        self.reference = reference

    def interval(self, start, end, gap=.025):
        if self.method == "trap" and self.reference is None:
            return super().interval(start, end, gap)
        while len(self.samples) > 2 and self.samples[1].stamp <= start:
            self.samples.popleft()
        samples = list(self.samples)
        times = np.array([s.stamp for s in samples])
        if not len(times) or times[0] > start or times[-1] < end or end <= start:
            return None
        stop = np.searchsorted(times, end)+1
        times, samples = times[:stop], samples[:stop]
        if np.diff(times).max(initial=0.) > gap:
            return None
        if self.reference is not None:
            return self.reference(start, end), 1e-12, samples
        weights = np.pad(pieces(times, start, end), (0, 1) if self.method == "left" else (1, 0))
        return float(weights @ [s.yaw_rate for s in samples]), float(
            weights**2 @ np.array([s.variance for s in samples])), samples


class TracedEstimator(Estimator):
    def __init__(self, geometry, settings, oracle_bias):
        super().__init__(geometry, settings)
        self.oracle_bias = oracle_bias
        self.trace = {}

    def step(self, stamp, wheel, aligned=None):
        previous = self.previous
        if self.oracle_bias is not None:
            self.cal.valid = True
            self.cal.bias = self.oracle_bias
        motion = super().step(stamp, wheel, aligned)
        if motion is not None and motion.valid:
            start, wheels = previous
            (_, dyaw), _ = self.geometry.increment(wheels, wheel, stamp-start)
            self.trace[stamp] = (dyaw, aligned, self.cal.bias if self.cal.valid else None)
        return motion


def replay(data, reference, *, method="M2", integration="trap", window=2., ticks=600,
           oracle_bias=None, exact=False, geometry=None):
    geometry = geometry or Geometry(ticks=ticks)
    settings = replace(Settings(method), calibration_s=window,
                       bias_policy="fixed" if oracle_bias is not None else "stationary")
    estimator = TracedEstimator(geometry, settings, oracle_bias)
    alignment = Alignment(estimator)
    yaw = data.targets[0, 2]
    estimator.pose[:] = [-geometry.offset*np.cos(yaw), -geometry.offset*np.sin(yaw), yaw]
    if integration != "trap" or exact:
        def oracle(a, b):
            y = reference(np.array([a, b])-1)[0][:, 2]
            return y[1]-y[0]+oracle_bias*(b-a)
        estimator.imu = CandidateBuffer(integration, oracle if exact else None)
    saved, durations, history = {}, [], {}

    def flush(now):
        start = perf_counter_ns()
        outputs = alignment.drain(now)
        elapsed = (perf_counter_ns()-start)/1e6
        if outputs:
            durations.append(elapsed/len(outputs))
        for motion, delay in outputs:
            if motion.valid:
                saved[motion.stamp] = motion, delay
                earlier = estimator.history.query(motion.stamp-.1)
                if earlier is not None:
                    history[motion.stamp] = earlier

    last = 1.
    for now, kind, stamp, value, variance in data.events:
        while alignment.pending and alignment.pending[0][2]+alignment.wait < now-1e-8:
            last = max(last, alignment.pending[0][2]+alignment.wait+1e-8)
            flush(last)
        if kind == "wheel":
            alignment.wheel(stamp, value, now)
        else:
            alignment.imu(Imu(stamp, float(value[0]), value[1], variance), now)
        flush(now)
        last = now
    flush(last+alignment.wait+1e-8)

    indices = np.array([i for i, t in enumerate(data.wheels) if t in saved], dtype=int)
    time = data.wheels[indices]
    motions = [saved[t][0] for t in time]
    poses = np.asarray([m.pose for m in motions])
    truth = data.targets[indices, :3]
    error = poses-truth
    error[:, 2] = wrap(error[:, 2])
    dt = np.diff(data.wheels)
    _, travel = reference(data.wheels-1)
    velocity = np.column_stack((np.diff(travel.mean(axis=1))/dt, np.diff(data.targets[:, 2])/dt))
    velocity_error = np.array([m.twist[[0, 2]] for m in motions])-velocity[indices-1]
    nominal_yaw_rate = velocity[:, 1]
    response_indices = np.flatnonzero(np.abs(np.diff(nominal_yaw_rate)) > .2)+2
    responses = []
    for i in response_indices:
        for j in range(i, min(i+12, len(data.wheels))):
            row = saved.get(data.wheels[j])
            if row and (row[0].twist[2]-nominal_yaw_rate[i-2])/(nominal_yaw_rate[i-1]-nominal_yaw_rate[i-2]) >= .9:
                responses.append(1000*(data.wheels[j]-data.wheels[i]))
                break
    near = []
    for k, t in enumerate(time):
        i = int(np.searchsorted(time, t-.1))
        j = min((max(0, i-1), min(k, i)), key=lambda z: abs(time[z]-(t-.1)))
        if j >= k or abs(t-time[j]-.1) > .011 or max(np.diff(time[j:k+1]), default=0.) > .04000001:
            continue
        a, b = relative(poses[j], poses[k]), relative(truth[j], truth[k])
        near.append((time[j], t, np.rad2deg(b[2]), np.rad2deg(a[2]),
                     np.rad2deg(wrap(a[2]-b[2])), 1000*np.linalg.norm(a[:2]-b[:2])))
    exact_times = np.array(list(history))
    exact_truth = reference(exact_times-1.1)[0][:, 2]
    exact_error = [np.rad2deg(wrap((saved[t][0].pose[2]-history[t][2])-
                                  (data.targets[indices[k], 2]-y)))
                   for t, y, k in zip(exact_times, exact_truth, np.searchsorted(time, exact_times))]
    used = [estimator.trace[t][1] for t in time if estimator.trace[t][1]]
    bias_errors = [estimator.trace[t][2]-data.bias[i] for i, t in zip(indices, time)
                   if estimator.trace[t][2] is not None]
    increments = np.array([saved[t][0].twist[2]*dt[i-1]-np.diff(data.targets[i-1:i+1, 2])[0]
                           for i, t in zip(indices, time)])
    completed = estimator.cal.completed
    eligible = np.count_nonzero(data.wheels[1:] >= completed) if completed is not None else 0
    valid_after = sum(m.status=="VALID" and m.stamp>=completed for m in motions) if eligible else 0
    stats = dict(trajectory=data.trajectory, seed=data.seed, method=method, integration=integration,
                 window_s=window, pose_count=len(time), valid_retention=sum(m.status=="VALID" for m in motions)/len(dt),
                 post_calibration_valid_retention=valid_after/eligible if eligible else None,
                 aligned=len(used), sample_uses=sum(len(x[2]) for x in used),
                 imu_count=sum(e[1]=="imu" for e in data.events),
                 position_mm=rms(np.linalg.norm(error[:, :2], axis=1))*1000,
                 endpoint_mm=np.linalg.norm(error[-1, :2])*1000, heading_deg=rms(np.rad2deg(error[:, 2])),
                 endpoint_heading_deg=np.rad2deg(error[-1, 2]), increment_rmse_deg=rms(np.rad2deg(increments)),
                 speed_rmse=rms(velocity_error[:, 0]), rate_rmse=rms(velocity_error[:, 1]),
                 response_max_ms=max(responses,default=None), response_steps=len(response_indices),
                 response_measured=len(responses),
                 near_rmse_deg=rms([r[4] for r in near]), near_max_deg=max(abs(r[4]) for r in near),
                 near_rmse_mm=rms([r[5] for r in near]), near_max_mm=max(r[5] for r in near),
                 exact_count=len(exact_error), exact_rmse_deg=rms(exact_error),
                 exact_max_deg=max(map(abs, exact_error), default=None),
                 bias_rmse=rms(bias_errors),
                 bias_first=next((estimator.trace[t][2] for t in time if estimator.trace[t][2] is not None), None),
                 bias_at_end=estimator.cal.bias if estimator.cal.valid else None,
                 initializing_intervals=sum(m.status=="INITIALIZING" for m in motions),
                 calibration_s=estimator.cal.completed-1 if estimator.cal.completed is not None else None,
                 wheel_fallback=len(time)-sum(m.status=="VALID" for m in motions),
                 sync_p95_ms=1000*np.percentile([saved[t][1] for t in time],95))
    timing = dict(mean_ms=np.mean(durations), median_ms=np.median(durations),
                  p95_ms=np.percentile(durations,95), max_ms=max(durations))
    return stats, timing, saved, estimator.trace, near


def rms(values):
    return float(np.sqrt(np.mean(np.square(values)))) if len(values) else None
