"""Offline exact-time motion history tools."""
from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.inertial import Imu
from mct443s_navigation.core.kinematics import Geometry, arc, base_pose, relative, wrap
from mct443s_navigation.core.motion_history import History, Motion
from mct443s_navigation.core.sensor_alignment import Alignment
from experiment import Experiment, Tuning

GEOMETRY = Geometry(ticks=600)


@dataclass
class State:
    motion: Motion
    arrival: float
    flags: dict


def replay(data):
    est = Experiment(GEOMETRY, Settings(), "diagnostic", Tuning(6.,.08,.16))
    align = Alignment(est)
    yaw = data.targets[0,2]
    est.pose[:] = [-GEOMETRY.offset*np.cos(yaw),-GEOMETRY.offset*np.sin(yaw),yaw]
    timeline, costs = [], []
    last = 1.

    def flush(now):
        before = perf_counter_ns()
        before_continuous = est.continuous
        outputs = align.drain(now)
        timeline.extend(State(m,now,est.reliability.copy()) for m,_ in outputs)
        if before_continuous and not est.continuous and not any(not m.valid for m,_ in outputs):
            invalid = Motion(now,np.zeros(3),np.zeros(3),np.eye(3),np.eye(3),"INVALID","M2",False)
            timeline.append(State(invalid,now,{}))
        if outputs:
            costs.append((perf_counter_ns()-before)/len(outputs)/1e6)

    for now,kind,stamp,value,variance in data.events:
        while align.pending and align.pending[0][2]+align.wait < now-1e-8:
            last = max(last,align.pending[0][2]+align.wait+1e-8)
            flush(last)
        if kind=="wheel":
            align.wheel(stamp,value,now)
        else:
            align.imu(Imu(stamp,float(value[0]),value[1],variance),now)
        flush(now)
        last = now
    flush(last+align.wait+1e-8)
    return timeline, costs


def reference_states(ref, stamps):
    pose = ref(stamps-1)[0][:,:3]
    return [State(Motion(t,p,np.zeros(3),np.eye(3),np.eye(3),"VALID","truth",True),t,{})
            for t,p in zip(stamps,pose)]


class Snapshot:
    """Batch bracket lookup in one continuous history epoch."""
    def __init__(self, states):
        self.time = np.array([s.motion.stamp for s in states])
        self.pose = np.array([s.motion.pose for s in states]).reshape(-1,3)
        self.states = states

    def query(self, times, linear=False):
        times = np.asarray(times,float)
        output = np.full((len(times),3),np.nan)
        if not len(self.time):
            return output
        right = np.searchsorted(self.time,times).clip(0,len(self.time)-1)
        exact = np.isfinite(times)&(self.time[right]==times)
        output[exact] = self.pose[right[exact]]
        left = (right-1).clip(0)
        gap = self.time[right]-self.time[left]
        valid = (~exact)&(times>=self.time[0])&(times<=self.time[-1])&(gap>0)&(gap<=.040000001)
        a,b = self.pose[left[valid]],self.pose[right[valid]]
        f = ((times[valid]-self.time[left[valid]])/gap[valid])
        yaw = wrap(b[:,2]-a[:,2])
        delta = b[:,:2]-a[:,:2]
        if linear:
            xy = a[:,:2]+f[:,None]*delta
        else:
            # J(f theta) J(theta)^-1 is a scaled rotation by (f-1) theta/2.
            angle = (f-1)*yaw/2
            c,s = np.cos(angle),np.sin(angle)
            ratio = f*np.sinc(f*yaw/(2*np.pi))/np.sinc(yaw/(2*np.pi))
            xy = a[:,:2]+ratio[:,None]*np.column_stack((c*delta[:,0]-s*delta[:,1],
                                                       s*delta[:,0]+c*delta[:,1]))
        output[valid] = np.column_stack((xy,a[:,2]+f*yaw))
        return output

    def support(self,start,end):
        if not len(self.time) or start<self.time[0] or end>self.time[-1] or start>end:
            return None
        left = max(0,np.searchsorted(self.time,start,side="right")-1)
        right = np.searchsorted(self.time,end)
        if np.any(np.diff(self.time[left:right+1])>.040000001):
            return None
        return self.states[left:right+1]


def snapshot(timeline, now, duration=2.):
    # Rebuild only the currently published epoch. Invalid outputs clear it.
    states = []
    for entry in timeline:
        if entry.arrival > now:
            break
        if not entry.motion.valid or states and entry.motion.stamp<=states[-1].motion.stamp:
            states.clear()
        if entry.motion.valid:
            states.append(entry)
    if states:
        limit = states[-1].motion.stamp-duration
        states = [s for s in states[-1024:] if s.motion.stamp>=limit]
    return Snapshot(states)


def pair(a,b):
    c,s = np.cos(a[...,2]),np.sin(a[...,2])
    d = b-a
    return np.stack((c*d[...,0]+s*d[...,1],-s*d[...,0]+c*d[...,1],wrap(d[...,2])),axis=-1)


def errors(estimate, truth):
    delta = pair(truth,estimate)
    return np.linalg.norm(delta[...,:2],axis=-1)*1000,np.abs(np.rad2deg(delta[...,2]))


def jacobians(a,b):
    x,y,_ = relative(a,b)
    c,s = np.cos(a[2]),np.sin(a[2])
    return np.array([[-c,-s,y],[s,-c,-x],[0.,0.,-1.]]),np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])


def endpoint_cov(a,b,pa,pb):
    j,k = jacobians(a,b)
    return j@pa@j.T+k@pb@k.T


def interpolate_cov(history, stamp):
    i = np.searchsorted(history.time,stamp)
    if history.time[i]==stamp:
        return history.states[i].motion.pose_cov
    f = (stamp-history.time[i-1])/(history.time[i]-history.time[i-1])
    return (1-f)*history.states[i-1].motion.pose_cov+f*history.states[i].motion.pose_cov


def increment_cov(history,start,end,correlated):
    """Linearized axle increments in start-body coordinates.

    Per-interval gyro noise approximates the three nominal trapezoid
    sample weights. Neighboring brackets share the boundary sample.
    Wheel endpoint quantization is represented by shared displacement noise.
    """
    support = history.support(start,end)
    if not support:
        return None
    pose = np.array([-GEOMETRY.offset,0.,0.])
    terms = {}
    for a,b in zip(support,support[1:]):
        t,u = a.motion.stamp,b.motion.stamp
        dt = u-t
        overlap = max(0.,min(u,end)-max(t,start))
        share = overlap/dt
        pose,f,g = arc(pose,b.motion.twist[0]*overlap,b.motion.twist[2]*overlap)
        terms = {key:f@value for key,value in terms.items()}
        tick = .034*2*np.pi/600
        wheel_sigma = np.sqrt(tick**2/24+.00015**2/4)
        gyro_sigma = .01
        bias_sigma = .001
        if correlated:
            # Same wheel position noise enters adjacent increments with opposite sign.
            additions = [(("wheel",t),-g[:,0]*share*wheel_sigma),
                         (("wheel",u),g[:,0]*share*wheel_sigma),
                         (("gyro",t),g[:,1]*overlap*gyro_sigma/4),
                         (("gyro",(t+u)/2),g[:,1]*overlap*gyro_sigma/2),
                         (("gyro",u),g[:,1]*overlap*gyro_sigma/4),
                         (("bias",0),-g[:,1]*overlap*bias_sigma)]
        else:
            additions = [(("wheel",u),g[:,0]*share*wheel_sigma*np.sqrt(2.)),
                         (("gyro",u),g[:,1]*overlap*gyro_sigma*np.sqrt(3/8)),
                         (("bias",0),-g[:,1]*overlap*bias_sigma)]
        for key,value in additions:
            terms[key] = terms.get(key,0.)+value
    _,j = base_pose(pose,GEOMETRY.offset)
    design = np.column_stack(list(terms.values())) if terms else np.zeros((3,0))
    return j@design@design.T@j.T


def production_history(states,duration=2.):
    history = History(duration)
    for s in states:
        history.add(s.motion)
    return history


def qualifies(support, rule):
    if support is None:
        return False
    if rule=="A":
        return True
    if not all(s.motion.valid for s in support):
        return False
    if rule=="B":
        return True
    if not all(s.motion.status=="VALID" for s in support):
        return False
    return rule=="C" or all(s.flags.get("rotation")=="NOMINAL" for s in support)


def rays(start,duration,count=450):
    return np.linspace(start,start+duration,count)
