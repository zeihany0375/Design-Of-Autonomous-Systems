"""Six planar estimators sharing encoder-driven intervals and validity."""

from dataclasses import dataclass

import numpy as np

from .inertial import BiasCalibration, ImuBuffer
from .kinematics import Geometry, arc, base_pose, base_twist
from .motion_history import History, Motion


@dataclass(frozen=True)
class Settings:
    method: str = "M2"
    alpha: float = .7
    calibration_s: float = 2.
    bias_policy: str = "stationary"
    gyro_gap: float = .025
    q_rate: float = 5.
    q_bias: float = 1e-6
    q_speed: float = 1.
    wheel_weight_variance: float = 1.
    gyro_weight_variance: float = 1.
    disagreement_gate: float = 9.
    adapt_limit: float = .95
    bridge_gap: float = 0.  # s. After a shorter data gap, continue from the total wheel angles

    def __post_init__(self):
        nums=[self.alpha,self.calibration_s,self.gyro_gap,self.q_rate,self.q_bias,self.q_speed,
              self.wheel_weight_variance,self.gyro_weight_variance,self.disagreement_gate,self.adapt_limit]
        if (self.method not in tuple(f"M{i}" for i in range(1,7)) or
                self.bias_policy not in ("fixed","stationary") or not np.isfinite(nums).all() or
                not 0<=self.alpha<=1 or not 0<self.adapt_limit<=1 or min(nums[1:5])<=0 or min(nums[5:])<=0 or
                not 0<=self.bridge_gap<=5):
            raise ValueError("invalid estimator settings")


def correct(x,p,z,h,r):
    """Linear correction and pre-adjustment innovation statistics."""
    innovation=z-h@x
    s=h@p@h.T+r
    k=np.linalg.solve(s,h@p).T
    residual=np.eye(len(x))-k@h
    corrected=residual@p@residual.T+k@r@k.T
    return x+k@innovation,(corrected+corrected.T)/2,innovation,float(innovation@np.linalg.solve(s,innovation)),k


def integrate_filter(state, dt, ds=None):
    model=state.copy()
    move=state[3]*dt if ds is None else ds
    model[:3],f,g=arc(state[:3],move,state[-2]*dt)
    jac=np.eye(len(state))
    jac[:3,:3]=f
    jac[:3,-2]=dt*g[:,1]
    if ds is None:
        jac[:3,3]=dt*g[:,0]
    return model,jac,g


class Estimator:
    def __init__(self, geometry=Geometry(), settings=Settings()):
        self.geometry,self.settings=geometry,settings
        self.reset()

    def reset(self):
        self.pose=np.array([-self.geometry.offset,0.,0.])
        self.p=np.diag([1e-8,1e-8,1e-8,.01])
        self.filter=None
        self.bias_augmented=False
        self.history=History()
        self.imu=ImuBuffer()
        self.cal=BiasCalibration(self.settings.calibration_s,self.settings.bias_policy)
        self.previous=None
        self.continuous=True
        self.lost=False  # wheel motion is missing, not only late
        self.latest=None
        self.status="INITIALIZING"
        self.reason="awaiting wheel positions"
        self.evidence={}
        self.discontinuities=0

    def invalidate_wheels(self, reason):
        if self.previous is not None and self.continuous:
            self.discontinuities+=1
            self.continuous=False
        self.history.entries.clear()
        self.latest=None
        self.status="INVALID"
        self.reason=reason

    def step(self, stamp, wheel, aligned=None):
        if not np.isfinite(stamp) or np.shape(wheel)!=(2,) or not np.isfinite(wheel).all():
            self.invalidate_wheels("invalid encoder sample")
            self.lost=True
            return None
        if self.previous is not None and stamp<=self.previous[0]:
            return None
        previous=self.previous
        self.previous=(stamp,np.asarray(wheel).copy())
        if previous is None:
            return None
        dt=stamp-previous[0]
        try:
            (ds, wheel_yaw),u=self.geometry.increment(
                previous[1],wheel,dt,max(self.settings.bridge_gap,self.geometry.max_interval))
        except ValueError as error:
            self.invalidate_wheels(str(error))
            self.lost=True
            return None
        if not self.continuous and not self.lost and dt<=self.settings.bridge_gap:
            self.continuous=True
        if aligned is None:
            aligned=self.imu.interval(previous[0],stamp,self.settings.gyro_gap)
        mode=self.settings.method
        if aligned and mode!="M1":
            dw=wheel_yaw*self.geometry.track/2
            self.cal.observe(np.array([ds-dw,ds+dw])/dt,aligned[2],dt)
        elif mode!="M1":
            if wheel_yaw or ds:
                self.cal.window.clear()
            self.cal.stationary=False
        fused=bool(aligned and self.cal.valid and mode!="M1")
        self.status=("VALID" if mode=="M1" or fused else
                     "DEGRADED" if self.cal.valid else "INITIALIZING")
        self.reason="" if self.status=="VALID" else "wheel fallback or gyroscope calibration"
        alpha=0.
        self.evidence={}
        if fused:
            raw,variance,_=aligned
            # Use the larger characterized sample variance without counting bias as white noise.
            sample_mean=np.mean([s.variance for s in aligned[2]])
            variance*=max(1.,self.cal.noise/sample_mean)
            gyro_yaw=raw-self.cal.bias*dt
            self.evidence["disagreement_rad"]=float(wheel_yaw-gyro_yaw)
            self.evidence["disagreement_normalized"]=float((wheel_yaw-gyro_yaw)**2/
                (u[1,1]+variance+self.cal.variance*dt**2))
            if mode=="M2":
                alpha=1.
            elif mode in ("M3","M4"):
                alpha=self.settings.alpha
                if mode=="M4":
                    # Adjust only for characterized relative precision. Disagreement
                    # alone does not identify the bad sensor.
                    precision_weight=u[1,1]/(u[1,1]+variance+self.cal.variance*dt**2)
                    alpha=float(np.clip((alpha+precision_weight)/2,1-self.settings.adapt_limit,
                                        self.settings.adapt_limit))
        if fused and mode in ("M5","M6"):
            speed,rate,twist_cov=self.filtered(ds,wheel_yaw,u,raw,variance,dt)
        else:
            self.filter=None
            angle=(1-alpha)*wheel_yaw+(alpha*gyro_yaw if fused else 0.)
            scale=np.diag([1.,1-alpha])
            motion=scale@u@scale
            if fused:
                motion[1,1]+=alpha**2*variance
            elif mode!="M1":
                motion[1,1]+=(.025*dt)**2
            if fused and not getattr(self,"bias_augmented",False):
                self.p[3,3]=self.cal.variance
            self.bias_augmented=fused or getattr(self,"bias_augmented",False)
            self.pose,f,g=arc(self.pose,ds,angle)
            j=np.eye(4)
            j[:3,:3]=f
            j[:3,3]=-alpha*dt*g[:,1]
            self.p=j@self.p@j.T
            self.p[:3,:3]+=g@motion@g.T
            self.p[3,3]+=self.settings.q_bias*dt
            speed,rate=ds/dt,angle/dt
            twist_cov=motion/dt**2
            twist_cov[1,1]+=alpha**2*self.p[3,3]
            self.evidence["gyro_weight"]=alpha
        if not self.continuous:
            self.status="INVALID"
            self.reason="wheel data was missing for too long; restart the launch"
        pose,j=base_pose(self.pose,self.geometry.offset)
        twist,t=base_twist(speed,rate,self.geometry.offset)
        p=j@self.p[:3,:3]@j.T
        motion=Motion(stamp,pose,twist,(p+p.T)/2,t@twist_cov@t.T,
                      self.status,mode,self.continuous)
        self.latest=motion
        self.history.add(motion)
        return motion

    def filtered(self,ds,wheel_yaw,u,raw,gyro_var,dt):
        cfg=self.settings
        full=cfg.method=="M6"
        if self.filter is None:
            x=np.r_[self.pose,[0.,0.] if full else [0.],self.cal.bias]
            p=np.diag([0.,0.,0.]+([.09,.25] if full else [.25])+[self.cal.variance])
            p[:3,:3]=self.p[:3,:3]
        else:
            x,p=self.filter
            p=p.copy()
        p[-2,-2]+=cfg.q_rate*dt
        p[-1,-1]+=cfg.q_bias*dt
        if full:
            p[3,3]+=cfg.q_speed*dt
        h=np.zeros((3 if full else 2,len(x)))
        if full:
            h[0,3]=1.
        h[-2,-2]=1.
        h[-1,-2:]=1.
        r=np.zeros((len(h),len(h)))
        r[:-1,:-1]=u/dt**2*cfg.wheel_weight_variance if full else u[1,1]/dt**2*cfg.wheel_weight_variance
        r[-1,-1]=gyro_var/dt**2*cfg.gyro_weight_variance
        measurements=np.array([ds/dt,wheel_yaw/dt,raw/dt] if full else [wheel_yaw/dt,raw/dt])
        innovation=measurements-h@x
        s=h@p@h.T+r
        nis=float(innovation@np.linalg.solve(s,innovation))
        disagreement=(wheel_yaw-raw+x[-1]*dt)**2/(u[1,1]+gyro_var+p[-1,-1]*dt**2)
        inflation=1.
        if disagreement>cfg.disagreement_gate:
            inflation=min(20.,disagreement/cfg.disagreement_gate)
            # Inflate both angular measurements symmetrically for unexplained disagreement.
            scales=np.ones(len(h))
            scales[-2:]=np.sqrt(inflation)
            r=r*scales[:,None]*scales[None,:]
        x,p,_,used_nis,k=correct(x,p,measurements,h,r)
        x,j,g=integrate_filter(x,dt,None if full else ds)
        p=j@p@j.T
        if not full:
            # M5 uses encoder distance directly. Cross-time dependence between
            # quantized increments is approximated; M6 carries the rate covariance.
            p[:3,:3]+=np.outer(g[:,0],g[:,0])*u[0,0]
        self.filter=x,(p+p.T)/2
        self.pose=x[:3].copy()
        self.p[:3,:3]=p[:3,:3]
        self.evidence.update(innovation=innovation.tolist(),nis=nis,accepted_nis=used_nis,
                             nis_dimension=len(h),inflation=inflation,bias=float(x[-1]),
                             bias_variance=float(p[-1,-1]),gain=k[-2].tolist())
        if full:
            return x[3],x[-2],p[np.ix_([3,4],[3,4])]
        cross=k[-2,0]*u[0,1]/dt**2
        bound=np.sqrt(u[0,0]/dt**2*p[-2,-2])
        cross=float(np.clip(cross,-.99*bound,.99*bound))
        return ds/dt,x[-2],np.array([[u[0,0]/dt**2,cross],[cross,p[-2,-2]]])
