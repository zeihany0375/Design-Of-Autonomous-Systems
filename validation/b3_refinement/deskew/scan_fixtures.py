"""Independent world ray casting and continuous reference truth."""

from dataclasses import replace

import numpy as np

from mct443s_navigation.core.obstacle import Scan
from mct443s_navigation.fixtures.estimation_cases import Recording
from mct443s_navigation.fixtures.obstacle_cases import ORIGIN, rotate, clearance


def constant(speed,yaw,*,offset=0.057226):
    def truth(times):
        t = np.maximum(0.,np.asarray(times)-3.)
        heading = yaw*t
        x,y = (speed*np.sin(heading)/yaw,speed*(1.-np.cos(heading))/yaw) if yaw else (speed*t,t*0.)
        pose = np.column_stack((x+offset*(np.cos(heading)-1),y+offset*np.sin(heading),heading,
                                speed*(t>0.),yaw*(t>0.)))
        travelled = np.column_stack((speed*t-.09425*heading,speed*t+.09425*heading))
        return pose,travelled
    return truth


def sensors(truth,seed,*,duration=7.,bias=.018,ticks=600,geometry=(.034,.034),drift=0.):
    rng = np.random.default_rng(seed)
    w = np.arange(round(duration*50)+1)/50
    g = np.arange(round(duration*100)+1)/100
    pose,travel = truth(w)
    joint = travel*np.array([-1.,1.])/geometry
    if ticks:
        quantum = 2*np.pi/ticks
        joint = np.round(joint/quantum)*quantum
    gyro = truth(g)[0][:,4]+bias+drift*g+rng.normal(0.,.01,len(g))
    acc = rng.normal(0.,.025,(len(g),3))+[0.,0.,9.80665]
    events = [(t+1+d,"wheel",t+1,x,.0001) for t,d,x in zip(w,rng.uniform(0.,.005,len(w)),joint)]
    events += [(t+1+d,"imu",t+1,(z,a),.0001) for t,d,z,a in zip(g,rng.uniform(0.,.005,len(g)),gyro,acc)]
    return Recording(tuple(sorted(events,key=lambda x:(x[0],x[1]))),w+1,pose,bias+drift*w,"constant",duration,seed)


def cast(shapes, angles, poses, mount=ORIGIN, mount_yaw=0.):
    c,s = np.cos(poses[:,2]),np.sin(poses[:,2])
    ox,oy = mount[:2]
    origins = poses[:,:2]+np.column_stack((c*ox-s*oy,s*ox+c*oy))
    yaw = poses[:,2]+angles+mount_yaw
    directions = np.column_stack((np.cos(yaw),np.sin(yaw)))
    ranges = np.full(len(yaw),np.inf)
    hit_id = np.full(len(yaw),-1)
    for j,shape in enumerate(shapes):
        origin = origins-[shape.x,shape.y]
        if shape.depth:
            matrix = rotate(shape.yaw)
            o,d = origin@matrix,directions@matrix
            half = np.array([shape.depth,shape.width])/2
            parallel = np.abs(d)<1e-12
            safe = np.where(parallel,1.,d)
            a,b = (-half-o)/safe,(half-o)/safe
            lo = np.where(parallel,-np.inf,np.minimum(a,b)).max(axis=1)
            hi = np.where(parallel,np.inf,np.maximum(a,b)).min(axis=1)
            valid = (hi>=np.maximum(0.,lo))&~np.any(parallel&(np.abs(o)>half),axis=1)
        else:
            projection = np.sum(origin*directions,axis=1)
            discriminant = projection**2-np.sum(origin**2,axis=1)+(shape.width/2)**2
            root = np.sqrt(np.maximum(0.,discriminant))
            lo,hi = -projection-root,-projection+root
            valid = discriminant>=0.
        r = np.where(lo>=0.,lo,hi)
        take = valid&(r>=.02)&(r<=12.)&(r<ranges)
        ranges[take],hit_id[take] = r[take],j
    xyz = np.full((len(yaw),2),np.nan)
    valid = np.isfinite(ranges)
    xyz[valid] = origins[valid]+directions[valid]*ranges[valid,None]
    return ranges,hit_id,xyz


def scan_record(shapes,truth,start,duration=.1,phase=0.,count=450,missing=(),sign=1.,partial=False):
    step = sign*2*np.pi/count
    a = -np.pi+phase+step*np.arange(count)
    if partial:
        a = a[count//4:3*count//4]
    dt = duration/(len(a)-1)
    time = start+np.arange(len(a))*dt
    ranges,labels,world = cast(shapes,a,truth(time-1)[0])
    ranges[list(missing)] = np.nan
    return Scan(ranges,a[0],a[-1],step,.02,12.,duration,dt),time,labels,world


def reference_truth(shapes,world,pose):
    rotation = rotate(pose[2])
    local = (world-pose[:2])@rotation
    targets = [replace(s,x=xy[0],y=xy[1],yaw=s.yaw-pose[2]) for s in shapes
               for xy in [(np.array([s.x,s.y])-pose[:2])@rotation]]
    return clearance(targets),local


def place(shape,pose):
    xy = rotate(pose[2])@np.array([shape.x,shape.y])+pose[:2]
    return replace(shape,x=xy[0],y=xy[1],yaw=shape.yaw+pose[2])
