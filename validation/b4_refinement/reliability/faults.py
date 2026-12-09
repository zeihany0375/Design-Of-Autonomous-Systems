"""Synthetic fault definitions and independent labels for scoring."""

from dataclasses import dataclass, replace

import numpy as np

from mct443s_navigation.fixtures.estimation_cases import analytic, recording
from scenes import phased


@dataclass(frozen=True)
class Fault:
    kind: str
    start: float
    end: float
    amplitude: float

    def active(self, time):
        return self.start <= time < self.end

    @property
    def category(self):
        if self.kind.startswith("gyro_"):
            return "gyro"
        if self.kind.startswith("wheel_"):
            return "wheel"
        return "accel"


def fixture(name, seed, faults=(), *, smooth=False, bias=.018, jitter=.001, rest=2.4):
    if smooth:
        data, ref = phased(name,seed,phase=.23 if seed%2 else .71,bias=bias,rest=rest)
    else:
        data = recording(name,seed,bias=bias,jitter=jitter,delivery=.005)
        def ref(t):
            return analytic(name,t)
    events = []
    wheel_at = [e for e in data.events if e[1]=="wheel"]
    imu_at = [e for e in data.events if e[1]=="imu"]
    references = {}
    for fault in faults:
        if fault.kind.startswith("wheel_"):
            start,end = ref(np.array([fault.start,fault.end]))[1]
            references[fault] = start,end, min(wheel_at,key=lambda e:abs(e[2]-1-fault.start))[3]
        if fault.kind=="gyro_freeze":
            references[fault] = min(imu_at,key=lambda e:abs(e[2]-1-fault.start))[3][0]

    for now, kind, stamp, value, variance in data.events:
        t = stamp-1.
        sample = np.copy(value) if kind=="wheel" else (value[0],value[1].copy())
        for fault in faults:
            mode, a = fault.kind, fault.amplitude
            applies = fault.active(t)
            if kind=="wheel" and mode in ("wheel_left","wheel_right","wheel_common"):
                origin,end,_ = references[fault]
                travel = ref(np.array([t]))[1][0] if applies else end if t>=fault.end else origin
                sides = {"wheel_left": (-1.,0.),"wheel_right": (0.,1.),"wheel_common": (-1.,1.)}
                sample += a*(travel-origin)*np.asarray(sides[mode])/.034
            if not applies:
                continue
            if mode==kind.replace("imu","gyro")+"_missing":
                sample = None
                break
            if mode==kind.replace("imu","gyro")+"_delay":
                now += a
            if kind=="wheel":
                if mode=="wheel_freeze":
                    sample = references[fault][2].copy()
                if mode in ("wheel_jump","wheel_spike"):
                    sample[0] += a
                if mode=="wheel_quantize":
                    sample = np.round(sample/a)*a
            else:
                rate,accel = sample
                if mode in ("gyro_step","gyro_spike"):
                    rate += a
                if mode=="gyro_drift":
                    rate += a*(t-fault.start)
                if mode=="gyro_scale":
                    rate += a*(rate-bias)
                if mode=="gyro_freeze":
                    rate = references[fault]
                if mode=="gyro_clip":
                    rate = np.clip(rate,-a,a)
                if mode=="gyro_noise":
                    rate += a*np.sin(173*t+seed)
                    variance += a*a/2
                if mode=="gyro_invalid":
                    rate = np.nan
                if mode in ("accel_offset","accel_spike"):
                    accel[0] += a
                if mode in ("accel_vibration","accel_noise"):
                    accel[0] += a*np.sin((163 if mode=="accel_noise" else 119)*t+seed)
                if mode=="accel_tilt":
                    accel = accel + [9.80665*np.sin(a),0.,9.80665*(np.cos(a)-1.)]
                sample = (rate,accel)
        if sample is not None:
            events.append((now,kind,stamp,sample,variance))
    events.sort(key=lambda e: (e[0],e[1]))
    bias_truth = data.bias.copy()
    times = data.wheels-1.
    for f in faults:
        active = (times>=f.start)&(times<f.end)
        if f.kind=="gyro_step":
            bias_truth[active] += f.amplitude
        if f.kind=="gyro_drift":
            bias_truth[active] += f.amplitude*(times[active]-f.start)
    return replace(data,events=tuple(events),bias=bias_truth),ref


def external_rotation(seed, rate):
    """Stationary encoders, independent rotation about the axle after startup."""
    data = recording("stationary",seed,bias=.018)
    def ref(times):
        t = np.asarray(times)
        pose, travel = analytic("stationary",t)
        yaw = rate*np.clip(t-2.5,0.,2.6)
        pose[:, 0] = .057226*(np.cos(yaw)-1.)
        pose[:, 1] = .057226*np.sin(yaw)
        pose[:, 2] = yaw
        pose[:, 4] = rate*((t>=2.5)&(t<5.1))
        return pose,travel
    events = []
    for now,kind,stamp,val,var in data.events:
        if kind=="imu" and 2.5<=stamp-1<5.1:
            val = (val[0]+rate,val[1])
        events.append((now,kind,stamp,val,var))
    return replace(data,events=tuple(events),targets=ref(data.wheels-1)[0]),ref
