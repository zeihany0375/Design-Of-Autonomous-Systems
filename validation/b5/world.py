"""Shared, deterministic synthetic world and independent vehicle trajectory."""
from dataclasses import replace

import cv2
import numpy as np

from mct443s_navigation.fixtures.camera import optical_rotation, intrinsics
from mct443s_navigation.fixtures.model import Rig
from mct443s_navigation.fixtures.motion import JOINTS
from mct443s_navigation.fixtures.obstacle_cases import Shape
from scan_fixtures import cast

RIG = replace(Rig(),ticks_per_turn=600,gyro_noise=.008,accel_noise=.025)
RATES = {"camera":30,"scan":10,"wheel":50,"imu":100}
FRAMES = {name:f"b5_demo/{name}" for name in ("base_link","odom","camera_optical","lidar","imu")}
KINDS = {"camera":("camera/image_raw","camera/camera_info"),"scan":("scan",),
         "wheel":("joint_states",),"imu":("imu/data",)}
SCENARIOS = dict(S01=6.,S02=26.,S03=8.,S04=28.,S05=10.,S06=14.,S07=65.)
CALIBRATION = intrinsics(RIG)
ROTATION = optical_rotation(RIG)


def profile(t,start,end):
    u = np.clip((t-start)/(end-start),0.,1.)
    return u**3*(10+u*(-15+6*u)),30*u*u*(1-u)**2/(end-start)


def cumulative(values,t):
    return np.r_[0.,np.cumsum((values[:-1]+values[1:])*.5*np.diff(t))]


class World:
    def __init__(self,scenario,seconds,seed=443):
        self.scenario,self.seed = scenario,seed
        self.grid = np.arange(0.,seconds+4.,.001)
        t = self.grid
        moving = scenario in ("S02","S04","S06","S07")
        speed = .5*profile(t,2.6,4.6)[0] if moving else np.zeros_like(t)
        if scenario=="S02":
            speed *= 1.-profile(t,22.6,24.6)[0]
        x = cumulative(speed,t)
        shift,ydot = np.zeros_like(t),np.zeros_like(t)
        if scenario=="S04":
            for sign,start,end in ((1.,5.,8.),(-1.,14.,17.)):
                p,d = profile(t,start,end)
                shift += sign*.4*p
                ydot += sign*.4*d
        speed_body = np.hypot(speed,ydot)
        yaw = np.arctan2(ydot,speed)
        if scenario=="S03":
            yaw[:] = .08
            shift[:] = -.075
        yaw_rate = np.gradient(yaw,t)
        c,s = np.cos(yaw),np.sin(yaw)
        base = np.column_stack((x+RIG.axle_offset*(c-c[0]),shift+RIG.axle_offset*(s-s[0]),yaw))
        travel = np.column_stack([cumulative(speed_body+side*RIG.track/2*yaw_rate,t) for side in (-1,1)])
        self.data = np.ascontiguousarray(np.column_stack((base,speed_body,yaw_rate,travel,
                                                          np.gradient(speed_body,t),np.gradient(yaw_rate,t))).T)
        self.tape = (-.2,.2,.6) if scenario=="S04" else (-.2,.2)
        self.fixed_obstacles = ((Shape(4.,0.,.16),Shape(8.,.40,.16)) if scenario=="S04" else
                                (Shape(1.4,.0,.18),) if scenario=="S01" else
                                (Shape(7.,.8,.20),) if scenario=="S07" else ())
        self.angles = -np.pi+np.arange(RIG.scan_size)*2*np.pi/RIG.scan_size

    def at(self,times):
        return np.column_stack([np.interp(times,self.grid,x) for x in self.data])

    def obstacles(self,t):
        if self.scenario=="S05":
            if 1.<=t<3.:
                return (Shape(.85,0.,.2),)
            if 3.<=t<3.1:
                return (Shape(.85,0.,.020),Shape(1.4,-.08,.20))
            if 4.<=t<6.:
                return (Shape(.85,0.,.020),)
            return ()
        return self.fixed_obstacles

    def image(self,t,stress=False):
        pose = self.at([t])[0]
        c,s = np.cos(pose[2]),np.sin(pose[2])
        image = np.full((RIG.height,RIG.width,3),235,np.uint8)
        tape = self.tape[1:] if stress and 6.5 <= t < 7.2 else self.tape
        for wall in tape:
            # Transform a long world tape strip and clip it in optical depth.
            x = np.array([pose[0]-.6,pose[0]+6,pose[0]+6,pose[0]-.6])-pose[0]
            y = np.array([wall-.0095,wall-.0095,wall+.0095,wall+.0095])-pose[1]
            points = np.column_stack((c*x+s*y,-s*x+c*y,np.full(4,-RIG.base_height)))
            camera = (points-RIG.camera_xyz)@ROTATION
            clipped = []
            for a,b in zip(camera,np.roll(camera,-1,axis=0)):
                if a[2]>=.06:
                    clipped.append(a)
                if (a[2]>=.06)!=(b[2]>=.06):
                    clipped.append(a+(.06-a[2])/(b[2]-a[2])*(b-a))
            if clipped:
                pixels = np.asarray(clipped)@CALIBRATION.T
                pixels = np.rint(pixels[:,:2]/pixels[:,2:]).astype(np.int32)
                cv2.fillConvexPoly(image,pixels,(18,18,18))
        if stress and 3.5 <= t < 4.2:
            image //= 3
        if stress and 5. <= t < 5.7:
            image[340:405] = 235
        return image

    def scan(self,t,rolling=True):
        capture = t+np.arange(RIG.scan_size)*(.1/RIG.scan_size if rolling else 0.)
        ranges,_,_ = cast(self.obstacles(t),self.angles,self.at(capture)[:,:3])
        if self.scenario == "S05" and 8. <= t < 9.:
            ranges[:] = np.nan
        return ranges

    def wheel(self,t,stress=False):
        travel = self.at([t])[0,5:7]
        if stress:
            # Under-report travel on one wheel, then on both, without moving the reference.
            travel -= .05*np.clip(t-12., 0., 1.)*np.array([1., 0.])
            travel -= .10*np.clip(t-14., 0., 1.)
        q = travel*np.asarray(RIG.wheel_signs)/RIG.radii
        if stress and 17. <= t < 17.25:
            q[0] += 2.
        unit = 2*np.pi/RIG.ticks_per_turn
        return np.round(q/unit)*unit

    def imu(self,t,index,stress=False):
        p = self.at([t])[0]
        rng = np.random.default_rng(self.seed+index)
        w = p[4]
        arm_x,arm_y = RIG.imu_xyz[0]+RIG.axle_offset,RIG.imu_xyz[1]
        acceleration = np.array([p[7]-p[8]*arm_y-w*w*arm_x,
                                 p[3]*w+p[8]*arm_x-w*w*arm_y,9.80665])
        bias = .018 + (.08 if stress and 10. <= t < 11. else 0.)
        return (np.array([0.,0.,w+bias])+rng.normal(0.,RIG.gyro_noise,3),
                acceleration+rng.normal(0.,RIG.accel_noise,3))


def source_ns(index, stream):
    return index*1_000_000_000//RATES[stream]


def paused(scenario,stream,t):
    if scenario!="S06":
        return False
    intervals = {"camera":((3.5,4.2),(10.,10.7)),"scan":((5.,5.7),(10.,10.7)),
                 "imu":((6.5,7.2),),"wheel":((8.,8.65),)}
    return any(a<=t<b for a,b in intervals[stream])
