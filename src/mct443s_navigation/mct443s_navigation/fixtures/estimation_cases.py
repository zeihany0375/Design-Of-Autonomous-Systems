"""Analytic piecewise trajectories with independent sensor and delivery errors."""

from dataclasses import dataclass

import numpy as np

from .model import Rig


# Segment duration, axle speed, yaw rate. Stationary prefixes allow bias calibration.
REST=(2.4,0.,0.)
LANE=((1.,.5,.8),(1.,.5,-.8),(1.,.5,-.8),(1.,.5,.8))
TRAJECTORIES={
    "stationary": ((6.,0.,0.),),
    "straight": (REST,(20.,.5,0.)),
    "reverse": (REST,(3.,-.25,0.)),
    "left": (REST,(2.,0.,np.pi/4)),
    "right": (REST,(2.,0.,-np.pi/4)),
    "rotations": (REST,(8.,0.,np.pi)),
    "curve": (REST,(5.,.5,.7)),
    "near_zero": (REST,(4.,.25,1e-12)),
    "figure8": (REST,(5.,.5,1.),(5.,.5,-1.)),
    "s_curve": (REST,(2.,.65,.4),(3.,.65,-.45),(1.8,.65,.5)),
    "square": (REST,)+((2.,.5,0.),(2.,0.,np.pi/4))*4,
    "lane_change": (REST,(1.,.1,0.),(1.,.25,0.),*LANE,(2.,.65,0.),(2.4,0.,0.),(1.,1.,0.)),
    "two_changes": (REST,*LANE,(3.,.5,0.),*((t,v,-w) for t,v,w in LANE),(3.,.65,0.)),
    "slow": (REST,(6.,.10,0.),(2.,.10,.25)),
    "moving_start": ((3.,0.,.30),(3.,0.,0.),(2.,.25,0.)),
    "bench": (REST,(8.,.50,0.),(6.,.4,.35),(6.,.4,-.35),(3.,0.,0.))*3,
    "motion_noise": (REST,(2.,.50,0.),(2.,0.,np.pi/4),(3.,.4,.50)),
}


@dataclass(frozen=True)
class Recording:
    events: tuple
    wheels: np.ndarray
    targets: np.ndarray
    bias: np.ndarray
    trajectory: str
    duration: float
    seed: int


def analytic(name,times,heading=0.,rig=Rig()):
    """Closed-form center-of-curvature construction, independent of runtime sinc."""
    times=np.asarray(times)
    angle=np.full(len(times),heading)
    axle=np.tile([-rig.axle_offset*np.cos(heading),-rig.axle_offset*np.sin(heading)],(len(times),1))
    wheel=np.zeros((len(times),2))
    speeds,rates=np.zeros(len(times)),np.zeros(len(times))
    elapsed=0.
    for duration,speed,rate in TRAJECTORIES[name]:
        dt=np.clip(times-elapsed,0,duration)
        end=angle+dt*rate
        if abs(rate)<1e-9:
            axle+=np.column_stack((np.cos(angle),np.sin(angle)))*(dt*speed)[:,None]
        else:
            axle+=speed/rate*np.column_stack((np.sin(end)-np.sin(angle),np.cos(angle)-np.cos(end)))
        angle=end
        wheel+=dt[:,None]*(speed+np.array([-1,1])*rate*rig.track/2)
        within=(times>=elapsed-1e-10)&(times<elapsed+duration-1e-10)
        speeds[within],rates[within]=speed,rate
        elapsed+=duration
    base=axle+rig.axle_offset*np.column_stack((np.cos(angle),np.sin(angle)))
    return np.column_stack((base,angle,speeds,rates)),wheel


def recording(name,seed=443,ticks=600,gyro_noise=.01,bias=.02,jitter=0.,delivery=.0,
              slip=(0.,0.),slip_span=(4.,6.),gyro_fault=0.,drift=0.,bias_step=0.,
              outage=None,wrapped=False,heading=0.,imu_hz=100,wheel_hz=50,accel_noise=.025,
              imu_delay=None,wheel_delay=None,vibration=0.):
    rng=np.random.default_rng(seed)
    duration=sum(s[0] for s in TRAJECTORIES[name])
    tw=np.arange(int(round(duration*wheel_hz))+1)/wheel_hz
    ti=np.arange(int(round(duration*imu_hz))+1)/imu_hz
    ii=np.clip(ti+rng.uniform(-jitter,jitter,len(ti)),0,duration)
    ww=np.clip(tw+rng.uniform(-jitter,jitter,len(tw)),0,duration)
    ww[[0,-1]]=tw[[0,-1]]
    ii[[0,-1]]=ti[[0,-1]]
    truth,travel=analytic(name,ww,heading)
    _,extra=analytic(name,np.clip(ww,*slip_span),heading)
    recorded=travel+(extra-extra[0])*np.array(slip)
    wheels=recorded*np.array([-1.,1.])/.034
    if ticks:
        unit=2*np.pi/ticks
        wheels=np.round(wheels/unit)*unit
    if wrapped:
        wheels=(wheels+np.pi)%(2*np.pi)-np.pi
    imu_truth,_=analytic(name,ii,heading)
    biases=bias+drift*ii + bias_step*(ii>=duration/2)
    fault=np.where((ii>=slip_span[0])&(ii<slip_span[1]),gyro_fault,0.)
    # Midpoint-free sampling at exact step boundaries uses the right-hand rate.
    gyro=imu_truth[:,4]+biases+fault+rng.normal(0,gyro_noise,len(ii))
    specific=np.column_stack((-.05665151*imu_truth[:,4]**2,
                               imu_truth[:,3]*imu_truth[:,4]-.00023966*imu_truth[:,4]**2,
                               np.full(len(ii),9.80665)))
    specific+=rng.normal(0,accel_noise,specific.shape)
    specific[:,0]+=vibration*np.sin(ii*2*np.pi*23)
    events=[]
    for kind,times,values in (("imu",ii,list(zip(gyro,specific))),("wheel",ww,wheels)):
        delay=(imu_delay if kind=="imu" else wheel_delay)
        for index,(t,x) in enumerate(zip(times,values)):
            if outage and kind in outage[0] and outage[1]<=t<outage[2]:
                continue
            arrival=t+rng.uniform(0,delivery if delay is None else delay)
            events.append((arrival+1.,kind,t+1.,x,max(gyro_noise**2,1e-6)))
    events.sort(key=lambda row: (row[0],row[1]))
    return Recording(tuple(events),ww+1,truth,bias+drift*ww+bias_step*(ww>=duration/2),name,duration,seed)
