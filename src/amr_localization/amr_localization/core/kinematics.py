"""Planar differential drive at the axle and its offset body origin."""

from dataclasses import dataclass

import numpy as np


def wrap(angle):
    return (angle+np.pi) % (2*np.pi)-np.pi


@dataclass(frozen=True)
class Geometry:
    radius_left: float = .034
    radius_right: float = .034
    track: float = .18850
    offset: float = .057226
    left_sign: int = -1
    right_sign: int = 1
    wrapped: bool = False
    max_wheel_rate: float = 40.
    max_interval: float = .10
    wheel_sigma_m: float = .00015
    ticks: int = 0
    motion_noise_per_m: float = 0.0

    def __post_init__(self):
        values = (self.radius_left,self.radius_right,self.track,self.offset,self.max_wheel_rate,
                  self.max_interval,self.wheel_sigma_m,self.motion_noise_per_m)
        if (not np.isfinite(values).all() or min(self.radius_left,self.radius_right,self.track,
                self.max_interval,self.max_wheel_rate,self.wheel_sigma_m) <= 0 or
                {self.left_sign,self.right_sign} - {-1,1} or self.ticks < 0 or self.motion_noise_per_m < 0):
            raise ValueError("invalid wheel geometry or measurement settings")

    def increment(self, previous, current, dt, max_interval=None):
        delta=np.asarray(current)-previous
        if delta.shape != (2,) or not np.isfinite(delta).all() or not 0 < dt <= (max_interval or self.max_interval):
            raise ValueError("missing or invalid wheel interval")
        if self.wrapped:
            if dt*self.max_wheel_rate >= np.pi:
                raise ValueError("ambiguous wrapped interval")
            delta=wrap(delta)
        if np.any(np.abs(delta)>self.max_wheel_rate*dt):
            raise ValueError("implausible wheel increment")
        scale=np.array([self.radius_left*self.left_sign,self.radius_right*self.right_sign])
        displacement = scale * delta
        j=np.array([[.5,.5],[-1/self.track,1/self.track]])
        variance=np.full(2,self.wheel_sigma_m**2)
        if self.ticks:
            variance+=(scale*2*np.pi/self.ticks)**2/6
        variance += self.motion_noise_per_m * np.abs(displacement)
        return j@displacement, (j*variance)@j.T


def wheel_positions(names, positions, left="Left_Wheel_Joint", right="Right_Wheel_Joint"):
    if len(names)!=len(positions) or len(set(names))!=len(names) or left==right:
        raise ValueError("invalid joint arrays")
    mapping=dict(zip(names,positions))
    try:
        pair=np.array([mapping[left],mapping[right]],float)
    except KeyError as error:
        raise ValueError("missing driven joint") from error
    if not np.isfinite(pair).all():
        raise ValueError("invalid wheel position")
    return pair


def arc(pose, ds, angle):
    """Return pose and analytic Jacobians with respect to pose and [ds, angle]."""
    half=angle/2
    sinc=np.sinc(half/np.pi)
    derivative=(-half/3+half**3/30)/2 if abs(half)<1e-4 else (
        (half*np.cos(half)-np.sin(half))/half**2/2)
    mid=pose[2]+half
    direction=np.array([np.cos(mid),np.sin(mid)])
    normal=np.array([-direction[1],direction[0]])
    xy=ds*sinc*direction
    f=np.eye(3)
    f[:2,2]=ds*sinc*normal
    g=np.zeros((3,2))
    g[:2,0]=sinc*direction
    g[:2,1]=ds*(derivative*direction+sinc*normal/2)
    g[2,1]=1.
    return np.asarray(pose)+[*xy,angle],f,g


def base_pose(axle, offset):
    c,s=np.cos(axle[2]),np.sin(axle[2])
    j=np.eye(3)
    j[:2,2]=offset*np.array([-s,c])
    return np.asarray(axle)+[offset*c,offset*s,0.],j


def base_twist(speed, rate, offset):
    j=np.array([[1.,0.],[0.,offset],[0.,1.]])
    return j@[speed,rate],j


def relative(start,end):
    c,s=np.cos(start[2]),np.sin(start[2])
    x,y=np.asarray(end[:2])-start[:2]
    return np.array([c*x+s*y,-s*x+c*y,wrap(end[2]-start[2])])


def quaternion(yaw):
    return 0.,0.,float(np.sin(yaw/2)),float(np.cos(yaw/2))
