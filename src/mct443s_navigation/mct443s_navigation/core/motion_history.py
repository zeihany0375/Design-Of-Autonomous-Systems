"""Bounded local poses with interpolation confined to continuous SE(2) intervals."""

from collections import deque
from dataclasses import dataclass

import numpy as np

from .kinematics import relative


@dataclass(frozen=True)
class Motion:
    stamp: float
    pose: np.ndarray
    twist: np.ndarray
    pose_cov: np.ndarray
    twist_cov: np.ndarray
    status: str
    method: str
    valid: bool


class History:
    def __init__(self,duration=2.,max_gap=.040):
        self.duration=duration
        self.max_gap=max_gap
        self.entries=deque(maxlen=1024)

    def add(self,motion):
        if not motion.valid or self.entries and motion.stamp<=self.entries[-1].stamp:
            self.entries.clear()
        if not motion.valid:
            return
        self.entries.append(motion)
        while self.entries[0].stamp<motion.stamp-self.duration:
            self.entries.popleft()

    def query(self,stamp):
        if not self.entries or not np.isfinite(stamp) or stamp<self.entries[0].stamp or stamp>self.entries[-1].stamp:
            return None
        previous=self.entries[0]
        for current in self.entries:
            if current.stamp==stamp:
                return current.pose.copy()
            if current.stamp>stamp:
                dt=current.stamp-previous.stamp
                if dt>self.max_gap+1e-9:
                    return None
                fraction=(stamp-previous.stamp)/dt
                transform=relative(previous.pose,current.pose)
                angle=transform[2]
                # SE(2) exponential interpolation of the relative constant body twist.
                def jacobian(theta):
                    a=np.sinc(theta/np.pi)
                    b=theta/2*np.sinc(theta/(2*np.pi))**2
                    return np.array([[a,-b],[b,a]])
                velocity=np.linalg.solve(jacobian(angle),transform[:2])
                local=jacobian(angle*fraction)@velocity*fraction
                yaw=previous.pose[2]
                c,s=np.cos(yaw),np.sin(yaw)
                return previous.pose+[* (np.array([[c,-s],[s,c]])@local),angle*fraction]
            previous=current
        return None

    def between(self,start,end):
        a,b=self.query(start),self.query(end)
        if a is None or b is None or end<start:
            return None
        stamps=[x.stamp for x in self.entries if start<x.stamp<end]
        if max(np.diff([start,*stamps,end]),default=0.)>self.max_gap+1e-9:
            return None
        return relative(a,b)
