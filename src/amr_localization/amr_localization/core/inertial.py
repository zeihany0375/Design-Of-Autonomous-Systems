"""Source-time IMU alignment and stationary gyroscope calibration."""

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Imu:
    stamp: float
    yaw_rate: float
    acceleration: np.ndarray
    variance: float


def imu_sample(stamp, gyro, accel, covariance, rotation, fallback_variance=.0001):
    r=np.asarray(rotation,float)
    cov=np.asarray(covariance,float).reshape(3,3)
    gyro,accel=np.asarray(gyro,float),np.asarray(accel,float)
    if (gyro.shape!=(3,) or accel.shape!=(3,) or not np.isfinite([*gyro,*accel,stamp]).all()
            or np.linalg.norm(gyro)>8 or np.linalg.norm(accel)>40 or
            r.shape!=(3,3) or not np.allclose(r.T@r,np.eye(3),atol=1e-6) or
            not np.isclose(np.linalg.det(r),1) or cov[0,0]==-1 or not np.isfinite(cov).all()):
        raise ValueError("invalid IMU sample, availability or transform")
    if not np.allclose(cov,cov.T) or np.linalg.eigvalsh(cov)[0]<-1e-12:
        raise ValueError("invalid IMU covariance")
    variance=(r@cov@r.T)[2,2] if cov.any() else fallback_variance
    return Imu(stamp,float((r@gyro)[2]),r@accel,max(float(variance),1e-8))


class ImuBuffer:
    def __init__(self):
        self.samples=deque(maxlen=64)

    def add(self, sample):
        if (not np.isfinite(sample.stamp) or self.samples and
                sample.stamp<=self.samples[-1].stamp):
            return False
        self.samples.append(sample)
        return True

    def interval(self, start, end, gap=.025):
        # Retain the left bracketing sample for subsequent intervals.
        while len(self.samples)>2 and self.samples[1].stamp<=start:
            self.samples.popleft()
        samples=list(self.samples)
        if not samples or end<=start or samples[0].stamp>start or samples[-1].stamp<end:
            return None
        stop=next(i for i,s in enumerate(samples) if s.stamp>=end)
        samples=samples[:stop+1]
        times=np.array([s.stamp for s in samples])
        if np.diff(times).max(initial=0)>gap:
            return None
        # Accumulate trapezoidal weights after linear interpolation at both edges.
        weights=np.zeros(len(times))
        for i,(a,b) in enumerate(zip(times,times[1:])):
            lo,hi=max(a,start),min(b,end)
            if lo<hi:
                right=(hi-lo)*((lo-a)+(hi-a))/(2*(b-a))
                weights[i]+=hi-lo-right
                weights[i+1]+=right
        variance=np.array([s.variance for s in samples])
        return (float(weights@[s.yaw_rate for s in samples]),
                float((weights**2)@variance), samples)


class BiasCalibration:
    MAX_GAP=.3  # s. The wheels show that the robot stood still, so short data gaps do no harm

    def __init__(self,duration=2.,policy="stationary"):
        self.duration=duration
        self.policy=policy
        self.bias=0.
        self.variance=.01
        self.noise=.0001
        self.valid=False
        self.stationary=False
        self.window=deque(maxlen=max(32,int(duration*600)))
        self.last_sample=None
        self.completed=None

    def observe(self,wheel_rate,samples,dt):
        self.stationary=False
        if (np.max(np.abs(wheel_rate))>.025 or not samples or
                any(abs(s.yaw_rate-self.bias)>.09 or abs(np.linalg.norm(s.acceleration)-9.80665)>.35
                    for s in samples)):
            self.window.clear()
            return
        for s in samples:
            if self.last_sample is None or s.stamp>self.last_sample:
                if self.last_sample is not None and s.stamp-self.last_sample>self.MAX_GAP:
                    self.window.clear()
                self.window.append(s)
                self.last_sample=s.stamp
        if not self.window:
            return
        while len(self.window)>2 and self.window[-1].stamp-self.window[1].stamp>=self.duration:
            self.window.popleft()
        if self.window[-1].stamp-self.window[0].stamp<self.duration-1e-9:
            return
        gyro=np.array([s.yaw_rate for s in self.window])
        accel=np.array([s.acceleration for s in self.window])
        self.stationary=bool(np.std(gyro,ddof=1)<=.035 and np.max(np.std(accel,axis=0))<=.12)
        if not self.stationary:
            self.window.clear()
            return
        if not self.valid:
            self.bias=float(gyro.mean())
            self.noise=max(float(gyro.var(ddof=1)),1e-6)
            self.variance=max(self.noise/len(gyro),1e-6)
            self.valid=True
            self.completed=self.window[-1].stamp
        elif self.policy=="stationary":
            self.bias+=float(np.clip(gyro.mean()-self.bias,-.002*dt,.002*dt))
