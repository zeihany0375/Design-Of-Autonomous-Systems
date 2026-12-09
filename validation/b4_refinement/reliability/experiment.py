"""Offline sensor reliability and bias experiments. Inputs are measurements only."""

from dataclasses import dataclass, replace

import numpy as np

from mct443s_navigation.core.estimation import Estimator, integrate_filter
from mct443s_navigation.core.inertial import BiasCalibration
from mct443s_navigation.core.kinematics import arc, base_pose, base_twist
from mct443s_navigation.core.motion_history import Motion


@dataclass(frozen=True)
class Tuning:
    threshold: float = 9.
    persistence_s: float = .12
    recovery_s: float = .16
    timing_s: float = .003
    min_weight: float = .15
    slew_per_s: float = 4.


class Evidence:
    """Track specific signals and unresolved residuals without fault labels."""

    def __init__(self, config):
        self.config = config
        self.active = {}
        self.elapsed = {}
        self.gyro_value = None
        self.gyro_last_change = None

    def persist(self, key, condition, dt):
        state = self.active.get(key, False)
        elapsed = self.elapsed.get(key, 0.)+dt if condition != state else 0.
        limit = self.config.recovery_s if state else self.config.persistence_s
        if elapsed+1e-9 >= limit:
            state, elapsed = condition, 0.
        self.active[key], self.elapsed[key] = state, elapsed
        return state

    def measure(self, stamp, dt, ds, yaw, u, aligned, calibration):
        wheel = yaw/dt
        if not aligned or not calibration.valid:
            self.gyro_last_change = None
            for key in ("disagreement","gyro","wheel"):
                self.persist(key,False,dt)
            return dict(rotation="SUSPECT",
                        gyro="UNAVAILABLE" if not aligned else "SUSPECT",
                        wheel_rotation="NOMINAL", translation="NOMINAL", disagreement=False,
                        jump=False, frozen=False, vibration=False, wheel_freeze=False,
                        bias_valid=calibration.valid, stamp=stamp)
        raw, variance, samples = aligned
        gyro = raw/dt-calibration.bias
        values = np.array([s.yaw_rate for s in samples])
        accel = np.array([s.acceleration for s in samples])
        # Use the current endpoint's value and source stamp. Repeated reuse of an
        # overlapping bracket does not reset the clock for identical values.
        if self.gyro_last_change is None or abs(values[-1]-self.gyro_value)>1e-9:
            self.gyro_last_change = samples[-1].stamp
        self.gyro_value = values[-1]
        frozen = stamp-self.gyro_last_change>.07 and abs(gyro-wheel)>.12
        jump = np.max(np.abs(np.diff(values)),initial=0.)>2.5
        vibration = np.max(np.std(accel,axis=0))>.18
        wheel_freeze = abs(ds)<1e-10 and abs(wheel)<1e-10 and abs(gyro)>.14
        slopes = np.diff(values)/np.diff([s.stamp for s in samples])
        local_slope = min(float(np.max(np.abs(slopes),initial=0.)),35.)
        sigma = (u[1,1]+variance)/dt**2+calibration.variance+(local_slope*self.config.timing_s)**2
        disagreement = (wheel-gyro)**2/sigma
        ambiguous = self.persist("disagreement",disagreement>self.config.threshold,dt)
        specific = self.persist("gyro",frozen,dt) or jump
        wheel_suspect = self.persist("wheel",wheel_freeze,dt)
        return dict(rotation="SUSPECT" if specific else "AMBIGUOUS" if ambiguous else "NOMINAL",
                    gyro="SUSPECT" if specific else "NOMINAL",
                    wheel_rotation="AMBIGUOUS" if wheel_suspect else "NOMINAL",
                    translation="AMBIGUOUS" if wheel_suspect else "NOMINAL",
                    disagreement=ambiguous, normalized=disagreement, residual_radps=wheel-gyro,
                    jump=jump, frozen=frozen, vibration=vibration, wheel_freeze=wheel_freeze,
                    bias_valid=calibration.valid, stamp=stamp)


class QualifiedBias(BiasCalibration):
    """Preserve startup, then qualify stationary windows before bounded updates."""

    def __init__(self, policy):
        super().__init__(duration=2.,policy="fixed")
        self.rule = policy
        self.change = 0.

    def observe(self, wheel_rate, samples, dt):
        self.change = 0.
        if not self.valid:
            super().observe(wheel_rate,samples,dt)
            return
        if (max(abs(wheel_rate))>.012 or not samples or any(
                abs(s.yaw_rate-self.bias)>.045 or
                abs(np.linalg.norm(s.acceleration)-9.80665)>.20 or
                np.linalg.norm(s.acceleration[:2])>.22 for s in samples)):
            self.window.clear()
            self.stationary = False
            return
        super().observe(wheel_rate,samples,dt)
        if self.stationary:
            values = np.array([s.yaw_rate for s in self.window])
            acceleration = np.array([s.acceleration for s in self.window])
            self.stationary = np.std(values)<=.022 and np.max(np.std(acceleration,axis=0))<=.075
            if self.stationary:
                beta = {"qualified":20., "gradual":1., "gradual_cov":1., "gradual_fast":4.}[self.rule]
                # Time-scaled fractional correction, limited to 0.002 rad/s per second.
                self.change = float(np.clip(-np.expm1(-beta*dt)*(values.mean()-self.bias),-.002*dt,.002*dt))
                self.bias += self.change


class Experiment(Estimator):
    def __init__(self, geometry, settings, policy, config=Tuning()):
        self.policy,self.config = policy,config
        super().__init__(geometry,settings)

    def reset(self):
        super().reset()
        self.detector = Evidence(self.config)
        self.reliability = {}
        self.weight = 1.
        if self.policy in ("qualified","gradual","gradual_cov","gradual_fast"):
            self.cal = QualifiedBias(self.policy)

    def invalidate_wheels(self, reason):
        super().invalidate_wheels(reason)
        self.reliability = dict(rotation="UNAVAILABLE",translation="UNAVAILABLE",stamp=None,
                                reason=reason)

    def step(self, stamp, wheel, aligned=None):
        previous = self.previous
        if previous is None or stamp<=previous[0]:
            return super().step(stamp,wheel,aligned)
        dt = stamp-previous[0]
        try:
            (ds,yaw),u = self.geometry.increment(previous[1],wheel,dt)
        except ValueError:
            return super().step(stamp,wheel,aligned)
        # Alignment provides its already-waited interval, with False for a miss.
        if aligned is None:
            aligned = self.imu.interval(previous[0],stamp,self.settings.gyro_gap) or False
        self.reliability = self.detector.measure(stamp,dt,ds,yaw,u,aligned,self.cal)
        if self.policy not in ("weighted","fallback"):
            motion = super().step(stamp,wheel,aligned)
            if self.policy=="gradual_cov" and self.cal.change:
                # The rolling window reuses gyro measurements. Treat bias
                # correction magnitude as an omitted process disturbance and
                # preserve historical pose and pose/bias coupling.
                self.p[3,3] += self.cal.change**2
            return motion
        if not aligned or not self.cal.valid:
            self.weight = 1.
            return super().step(stamp,wheel,aligned)
        suspicious = self.reliability["gyro"]=="SUSPECT"
        target = self.config.min_weight if suspicious else 1.
        self.weight += float(np.clip(target-self.weight,-self.config.slew_per_s*dt,self.config.slew_per_s*dt))
        alpha = (0. if suspicious else 1.) if self.policy=="fallback" else self.weight
        return self.weighted_step(stamp,wheel,aligned,dt,ds,yaw,u,alpha)

    def weighted_step(self,stamp,wheel,aligned,dt,ds,yaw,u,alpha):
        raw,variance,samples = aligned
        side = yaw*self.geometry.track/2
        if self.reliability["gyro"]=="SUSPECT":
            self.cal.window.clear()
            self.cal.stationary = False
        else:
            self.cal.observe(np.array([ds-side,ds+side])/dt,samples,dt)
        variance *= max(1.,self.cal.noise/np.mean([s.variance for s in samples]))
        gyro = raw-self.cal.bias*dt
        scaling = np.diag([1.,1.-alpha])
        measurement = scaling@u@scaling
        measurement[1,1] += alpha**2*variance+(1.-alpha)**2*(.025*dt)**2
        # These are plug-in weights; covariance does not model the switching decision.
        self.previous = (stamp,np.asarray(wheel).copy())
        if not self.bias_augmented:
            self.p[3,3] = self.cal.variance
            self.bias_augmented = True
        angle = (1.-alpha)*yaw+alpha*gyro
        self.pose,f,g = arc(self.pose,ds,angle)
        j = np.eye(4)
        j[:3,:3] = f
        j[:3,3] = -alpha*dt*g[:,1]
        self.p = j@self.p@j.T
        self.p[:3,:3] += g@measurement@g.T
        self.p[3,3] += self.settings.q_bias*dt
        self.status = ("VALID" if alpha==1. else "DEGRADED") if self.continuous else "INVALID"
        self.evidence = dict(gyro_weight=alpha)
        self.reason = "experimental gyroscope downweight" if alpha<1. else ""
        pose,j = base_pose(self.pose,self.geometry.offset)
        twist,t = base_twist(ds/dt,angle/dt,self.geometry.offset)
        covariance = measurement/dt**2
        covariance[1,1] += alpha**2*self.p[3,3]
        p = j@self.p[:3,:3]@j.T
        motion = Motion(stamp,pose,twist,(p+p.T)/2,t@covariance@t.T,self.status,
                        self.settings.method,self.continuous)
        self.latest = motion
        self.history.add(motion)
        return motion

    def filtered(self,ds,wheel_yaw,u,raw,gyro_var,dt):
        if self.policy!="guarded_m5":
            return super().filtered(ds,wheel_yaw,u,raw,gyro_var,dt)
        if self.filter is None:
            x = np.r_[self.pose,0.,self.cal.bias]
            p = np.diag([0.,0.,0.,.25,self.cal.variance])
            p[:3,:3] = self.p[:3,:3]
        else:
            x,p = self.filter
            p = p.copy()
        p[3,3] += self.settings.q_rate*dt
        p[4,4] += self.settings.q_bias*dt
        h = np.array([[0.,0.,0.,1.,0.],[0.,0.,0.,1.,1.]])
        z = np.array([wheel_yaw,raw])/dt
        r = np.diag([u[1,1],gyro_var])/dt**2
        residual = z-h@x
        s = h@p@h.T+r
        nis = float(residual@np.linalg.solve(s,residual))
        if self.reliability["disagreement"]:
            r *= 4.
        if self.reliability["gyro"]=="SUSPECT":
            r[1,1] *= 20.
        s = h@p@h.T+r
        k = np.linalg.solve(s,h@p).T
        if not self.cal.stationary or self.reliability["rotation"]!="NOMINAL":
            k[-1] = 0.
        x = x+k@residual
        sensitivity = np.eye(5)-k@h
        p = sensitivity@p@sensitivity.T+k@r@k.T
        x,j,g = integrate_filter(x,dt,ds)
        p = j@p@j.T
        p[:3,:3] += np.outer(g[:,0],g[:,0])*u[0,0]
        self.filter = x,(p+p.T)/2
        self.pose = x[:3].copy()
        self.p[:3,:3] = p[:3,:3]
        cross = k[-2,0]*u[0,1]/dt**2
        bound = np.sqrt(u[0,0]/dt**2*p[-2,-2])
        cross = np.clip(cross,-.99*bound,.99*bound)
        self.evidence.update(nis=nis,accepted_nis=float(residual@np.linalg.solve(s,residual)),
                             nis_dimension=2,bias=float(x[-1]),bias_variance=float(p[-1,-1]))
        return ds/dt,x[-2],np.array([[u[0,0]/dt**2,cross],[cross,p[-2,-2]]])
