"""Bounded causal encoder-driven synchronization."""

from collections import deque

import numpy as np


class Alignment:
    def __init__(self, estimator, wait=.020, wheel_stale=.10, imu_stale=.05):
        if not np.isfinite([wait,wheel_stale,imu_stale]).all() or not 0<=wait<=.1 or min(wheel_stale,imu_stale)<=0:
            raise ValueError("invalid synchronization settings")
        self.estimator=estimator
        self.wait,self.wheel_stale,self.imu_stale=wait,wheel_stale,imu_stale
        self.reset()

    def reset(self):
        self.estimator.reset()
        self.pending=deque(maxlen=16)
        self.last_wheel=self.last_imu=None
        self.rejected_wheels=self.rejected_imu=0

    @staticmethod
    def fresh(stamp, now, limit):
        return np.isfinite([stamp,now]).all() and stamp>0 and -1e-9<=now-stamp<=limit+1e-9

    def wheel(self,stamp,positions,now):
        if (not self.fresh(stamp,now,self.wheel_stale) or
                self.last_wheel is not None and stamp<=self.last_wheel):
            self.rejected_wheels+=1
            return False
        if len(self.pending)==self.pending.maxlen:
            self.pending.clear()
            self.estimator.invalidate_wheels("encoder queue overflow")
        self.last_wheel=stamp
        self.pending.append((stamp,positions,now))
        return True

    def imu(self,sample,now):
        if not self.fresh(sample.stamp,now,self.imu_stale) or not self.estimator.imu.add(sample):
            self.rejected_imu+=1
            return False
        self.last_imu=sample.stamp
        return True

    def drain(self,now):
        outputs=[]
        while self.pending:
            stamp,wheel,arrived=self.pending[0]
            prev=self.estimator.previous
            timed_out=now-arrived>=self.wait-1e-9
            aligned=None
            if prev and self.estimator.settings.method!="M1":
                if self.last_imu is not None and self.fresh(self.last_imu,now,self.imu_stale):
                    aligned=self.estimator.imu.interval(prev[0],stamp,self.estimator.settings.gyro_gap)
                if aligned is None and not timed_out and stamp-prev[0]<=self.wheel_stale:
                    break
            self.pending.popleft()
            if not self.fresh(stamp,now,self.wheel_stale):
                self.estimator.invalidate_wheels("encoder sample expired in alignment queue")
                continue
            # False explicitly disables the direct-core alignment convenience.
            motion=self.estimator.step(stamp,wheel,aligned or False)
            if motion:
                outputs.append((motion,now-arrived))
        if self.last_wheel is not None and now-self.last_wheel>self.wheel_stale+1e-9:
            self.estimator.invalidate_wheels("stale encoder stream")
        return outputs
