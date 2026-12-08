"""Independent reference curves and phased sensor recordings."""

import numpy as np

from mct443s_navigation.fixtures.estimation_cases import Recording, TRAJECTORIES, analytic


SMOOTH = ("smooth_single", "smooth_pair", "smooth_turn", "smooth_s", "smooth_stop", "smooth_straight")


def duration(name, rest=2.4):
    if name in SMOOTH:
        return rest + (22. if name == "smooth_straight" else 12.)
    return rest-2.4+sum(row[0] for row in TRAJECTORIES[name])


def profile(name, t, scale=1.):
    def bump(start, width):
        q = np.clip((t-start)/width, 0., 1.)
        return np.sin(np.pi*q)**2

    def ramp(start, width):
        q = np.clip((t-start)/width, 0., 1.)
        return .5-.5*np.cos(np.pi*q)

    speed = .5*(ramp(0.,1.)-ramp(11.,1.))
    if name == "smooth_straight":
        speed = .5*(ramp(0.,2.)-ramp(20.,2.))
    if name == "smooth_stop":
        speed = .5*(ramp(0.,1.)-ramp(4.,1.)+ramp(7.,1.)-ramp(11.,1.))
    lane = bump(1.,2.)-bump(3.,2.)
    yaw = {
        "smooth_single": .44*lane,
        "smooth_pair": .44*(lane-bump(6.,2.)+bump(8.,2.)),
        "smooth_s": .43*(bump(1.,2.)-bump(3.,3.)+bump(6.,2.)),
        "smooth_turn": .6*bump(2.,4.),
        "smooth_stop": .3*bump(2.,2.),
        "smooth_straight": np.zeros_like(t),
    }[name]
    return speed, scale*yaw


def reference(name, rest=2.4, heading=0., scale=1., step=.00025):
    if name not in SMOOTH:
        def piecewise(t):
            t = np.asarray(t)
            truth, travel = analytic(name, np.maximum(t-rest+2.4, 0.), heading)
            truth[t < rest, 3:] = 0.
            return truth, travel
        return piecewise
    grid = np.arange(0., duration(name, rest)+step, step)
    v, w = profile(name, grid-rest, scale)

    def integral(a):
        return np.r_[0., np.cumsum((a[:-1]+a[1:])*(step/2))]

    yaw = heading+integral(w)
    x = integral(v*np.cos(yaw))+.057226*(np.cos(yaw)-np.cos(heading))
    y = integral(v*np.sin(yaw))+.057226*(np.sin(yaw)-np.sin(heading))
    d = integral(v)
    columns = (x, y, yaw, v, w, d-.09425*(yaw-heading), d+.09425*(yaw-heading))

    def evaluate(t):
        result = np.column_stack([np.interp(t, grid, col) for col in columns])
        return result[:, :5], result[:, 5:]
    return evaluate


def phased(name, seed, *, hz=100, phase=.25, rest=2.4, heading=0., scale=1., bias=.018,
           drift=0., noise=.01, contamination=0., delivery=.005):
    ref = reference(name, rest, heading, scale)
    rng = np.random.default_rng(seed)
    end = duration(name, rest)
    wheel_time = np.arange(round(end*50)+1)/50
    imu_time = np.r_[0., (np.arange(round(end*hz))+phase)/hz, end]
    imu_time = np.unique(imu_time[(imu_time>=0.) & (imu_time<=end)])
    truth, travel = ref(wheel_time)
    imu_truth, _ = ref(imu_time)
    gyro = imu_truth[:, 4]+bias+drift*imu_time+rng.normal(0.,noise,len(imu_time))
    accel = rng.normal(0.,.025,(len(imu_time),3))+[0.,0.,9.80665]
    accel[:, 0] += contamination*np.sin(2*np.pi*19*imu_time)*(imu_time<rest)
    unit = 2*np.pi/600
    joint = unit*np.round(travel*[-1.,1.]/(.034*unit))
    scale_variance = max(noise**2, 1e-6)
    events = [(t+1+delta, "wheel", t+1, pos, scale_variance)
              for t, pos, delta in zip(wheel_time,joint,rng.uniform(0.,delivery,len(wheel_time)))]
    events += [(t+1+delta, "imu", t+1, (w,a), scale_variance)
               for t,w,a,delta in zip(imu_time,gyro,accel,rng.uniform(0.,delivery,len(imu_time)))]
    events.sort(key=lambda row: (row[0],row[1]))
    return Recording(tuple(events),wheel_time+1,truth,bias+drift*wheel_time,name,end,seed), ref
