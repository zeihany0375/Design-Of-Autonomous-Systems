"""Causal offline replay and paired metrics with separate evaluation labels."""

from dataclasses import replace
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.estimation import Estimator, Settings
from mct443s_navigation.core.inertial import imu_sample
from mct443s_navigation.core.kinematics import Geometry, relative, wrap
from mct443s_navigation.core.sensor_alignment import Alignment

from experiment import Experiment, Tuning


def rms(values):
    return float(np.sqrt(np.mean(np.square(values)))) if len(values) else None


def replay(data, reference, candidate, faults=(), config=Tuning(), geometry=Geometry(ticks=600),
           q_bias=1e-6):
    method = {"M1":"M1","M4":"M4","M5":"M5","M6":"M6","guarded_m5":"M5"}.get(candidate,"M2")
    settings = replace(Settings(method),q_bias=q_bias,
                       bias_policy="fixed" if candidate=="fixed" else "stationary")
    core = Estimator(geometry,settings) if candidate=="M2" else Experiment(geometry,settings,candidate,config)
    align = Alignment(core)
    heading = data.targets[0,2]
    core.pose[:] = [-geometry.offset*np.cos(heading),-geometry.offset*np.sin(heading),heading]
    trace, durations = {}, []
    last = 1.
    last_valid_gyro = None
    rate_covariance = np.eye(3)

    def flush(now):
        start = perf_counter_ns()
        outputs = align.drain(now)
        elapsed = (perf_counter_ns()-start)/1e6
        if outputs:
            durations.append(elapsed/len(outputs))
        for motion,delay in outputs:
            evidence = core.evidence
            gyro_bias = evidence.get("bias",core.cal.bias) if core.cal.valid else None
            covariance = evidence.get("bias_variance",core.p[3,3])
            cross = core.filter[1][2,-1] if core.filter is not None else core.p[2,3]
            quality = getattr(core,"reliability",{}) if motion.valid else {}
            trace[motion.stamp] = (motion,delay,gyro_bias,covariance,cross,core.cal.stationary,
                                   quality.copy(),evidence.copy())

    for now,kind,stamp,value,variance in data.events:
        while align.pending and align.pending[0][2]+align.wait<now-1e-8:
            last = max(last,align.pending[0][2]+align.wait+1e-8)
            flush(last)
        if kind=="wheel":
            align.wheel(stamp,value,now)
        else:
            try:
                sample = imu_sample(stamp,[0.,0.,value[0]],value[1],variance*rate_covariance,rate_covariance)
            except ValueError:
                align.rejected_imu += 1
                core.imu.samples.clear()
                last_valid_gyro = None
            else:
                if align.imu(sample,now):
                    last_valid_gyro = stamp
        flush(now)
        last = now
    flush(last+align.wait+1e-8)

    metrics, rows = summarize(data,reference,candidate,trace,faults)
    t = np.asarray(durations)
    metrics.update(rejected_wheels=align.rejected_wheels,rejected_imu=align.rejected_imu,
                   discontinuities=core.discontinuities,calibration_s=core.cal.completed-1 if core.cal.valid else None,
                   history_available=bool(core.history.entries),
                   angular_tail_available=bool(core.cal.valid and last_valid_gyro is not None and
                                              Alignment.fresh(last_valid_gyro,last,align.imu_stale)))
    timing = dict(mean_ms=t.mean(),median_ms=np.median(t),p95_ms=np.percentile(t,95),max_ms=t.max())
    return metrics, rows, timing


def summarize(data, reference, candidate, trace, faults):
    true_pose = data.targets
    valid = [i for i,t in enumerate(data.wheels) if t in trace and trace[t][0].valid]
    stamps = data.wheels[valid]
    values = [trace[t] for t in stamps]
    poses = np.array([v[0].pose for v in values])
    error = poses-true_pose[valid,:3]
    error[:,2] = wrap(error[:,2])
    position = np.linalg.norm(error[:,:2],axis=1)*1000
    heading = np.rad2deg(error[:,2])
    _,travel = reference(data.wheels-1)
    dt = np.diff(data.wheels)
    targets = np.column_stack((np.diff(travel.mean(axis=1))/dt,np.diff(true_pose[:,2])/dt))
    rate_error = np.array([v[0].twist[[0,2]] for v in values])-targets[np.asarray(valid)-1]
    relative_errors = []
    for k,t in enumerate(stamps):
        i = np.searchsorted(stamps,t-.1)
        j = min((max(0,i-1),min(k,i)),key=lambda index:abs(stamps[index]-(t-.1)))
        if j>=k or abs(t-stamps[j]-.1)>.011 or max(np.diff(stamps[j:k+1]),default=0.)>.04000001:
            continue
        a,b = relative(poses[j],poses[k]),relative(true_pose[valid[j],:3],true_pose[valid[k],:3])
        relative_errors.append((1000*np.linalg.norm(a[:2]-b[:2]),abs(np.rad2deg(wrap(a[2]-b[2])))))
    rel = np.array(relative_errors)
    rows = []
    for i,t in enumerate(data.wheels[1:],1):
        entry = trace.get(t)
        if entry:
            motion,delay,bias,bvar,cross,stationary,quality,evidence = entry
        else:
            motion,delay,bias,bvar,cross,stationary,quality,evidence = None,None,None,None,None,False,{},{}
        time = t-1.
        labels = [f for f in faults if f.active(time)]
        stationary_true = abs(true_pose[i,3])<.002 and abs(true_pose[i,4])<.005
        observed = quality.get("rotation","UNAVAILABLE")
        actual_gyro = any(f.category=="gyro" for f in labels)
        wheel_fault = any(f.category=="wheel" for f in labels)
        reference_rate = targets[i-1,1]
        severe = motion is not None and abs(motion.twist[2]-reference_rate)>.10
        rows.append(dict(t_s=time,status=motion.status if motion else "MISSING",
                         pose_valid=bool(motion and motion.valid),estimate_yaw_deg=np.rad2deg(motion.pose[2]) if motion else None,
                         truth_yaw_deg=np.rad2deg(true_pose[i,2]),x=motion.pose[0] if motion else None,
                         y=motion.pose[1] if motion else None,truth_x=true_pose[i,0],truth_y=true_pose[i,1],
                         bias=bias,bias_truth=data.bias[i],bias_variance=bvar,cross_yaw_bias=cross,
                         heading_variance=motion.pose_cov[2,2] if motion else None,
                         angular_variance=motion.twist_cov[2,2] if motion else None,
                         stationary=stationary,stationary_truth=stationary_true,rotation=observed,
                         gyro=quality.get("gyro","UNAVAILABLE"),translation=quality.get("translation","UNAVAILABLE"),
                         wheel_rotation=quality.get("wheel_rotation","UNAVAILABLE"),bias_valid=bias is not None,
                         rotation_source=("KF" if "nis" in evidence else "GYRO" if evidence.get("gyro_weight")==1.
                                          else "BLEND" if evidence.get("gyro_weight",0.)>0. else "WHEEL") if motion else None,
                         continuous_interval=bool(motion and motion.valid), delay_ms=1000*delay if delay is not None else None,
                         normalized=quality.get("normalized"),residual=quality.get("residual_radps"),
                         gyro_weight=evidence.get("gyro_weight"),ambiguous=quality.get("disagreement",False),
                         jump=quality.get("jump",False),frozen=quality.get("frozen",False),
                         wheel_freeze=quality.get("wheel_freeze",False),vibration=quality.get("vibration",False),
                         nis=evidence.get("nis"),accepted_nis=evidence.get("accepted_nis"),
                         truth_indicator=bool(labels),truth_gyro=actual_gyro,truth_wheel=wheel_fault,
                         truth_force=any(f.category=="accel" for f in labels),
                         severe=severe,valid_rotation=observed=="NOMINAL",
                         error_rate=motion.twist[2]-reference_rate if motion else None))
    bias_error = [r["bias"]-r["bias_truth"] for r in rows if r["bias"] is not None]
    last_motion = values[-1][0]
    pre = [v[7]["nis"] for v in values if "nis" in v[7]]
    post = [v[7]["accepted_nis"] for v in values if "accepted_nis" in v[7]]
    dof = next((v[7]["nis_dimension"] for v in values if "nis_dimension" in v[7]),None)
    stationary_matches = sum(r["stationary"] and r["stationary_truth"] for r in rows)
    stationary_flags = sum(r["stationary"] for r in rows)
    true_stationary = sum(r["stationary_truth"] for r in rows)
    calibrated = [r for r in rows if r["bias"] is not None]
    end = rows[valid[-1]-1]
    steps = np.flatnonzero(np.abs(np.diff(targets[:,1]))>.2)+2
    response = []
    for i in steps:
        initial,target = targets[i-2:i,1]
        for j in range(i,min(len(data.wheels),i+12)):
            sample = trace.get(data.wheels[j])
            if sample and (sample[0].twist[2]-initial)/(target-initial)>=.9:
                response.append(1000*(data.wheels[j]-data.wheels[i]))
                break
    metrics = dict(candidate=candidate,frames=len(rows),pose_frames=len(valid),
                   valid_frames=sum(r["status"]=="VALID" for r in rows),
                   degraded_frames=sum(r["status"]=="DEGRADED" for r in rows),
                   missing_frames=sum(r["status"] in ("MISSING","INVALID") for r in rows),
                   initializing_frames=sum(r["status"]=="INITIALIZING" for r in rows),
                   linear_velocity_frames=len(trace),interval_angular_frames=len(trace),rotation_nominal_frames=sum(r["valid_rotation"] for r in rows),
                   severe_nominal_frames=sum(r["severe"] and r["valid_rotation"] for r in rows),
                   position_rmse_mm=rms(position),heading_rmse_deg=rms(heading),final_mm=position[-1],
                   final_yaw_deg=heading[-1],speed_rmse=rms(rate_error[:,0]),rate_rmse=rms(rate_error[:,1]),
                   response_max_ms=max(response,default=None), response_steps=len(steps), response_measured=len(response),
                   near_count=len(rel),near_translation_rmse_mm=rms(rel[:,0]),near_yaw_rmse_deg=rms(rel[:,1]),
                   near_translation_max_mm=max(rel[:,0]),near_yaw_max_deg=max(rel[:,1]),
                   bias_rmse=rms(bias_error),bias_max=max(map(abs,bias_error),default=None),
                   bias_covered=abs(end["bias"]-end["bias_truth"])<=1.96*np.sqrt(end["bias_variance"])
                       if end["bias"] is not None else None,
                   yaw_covered=abs(error[-1,2])<=1.96*np.sqrt(last_motion.pose_cov[2,2]),
                   nees=float(error[-1]@np.linalg.solve(last_motion.pose_cov,error[-1])),
                   minimum_cov_eigen=min(np.linalg.eigvalsh(v[0].pose_cov).min() for v in values),
                   nis_mean=np.mean(pre) if pre else None,accepted_nis_mean=np.mean(post) if post else None,
                   nis_count=len(pre),nis_dof=dof,
                   nis_above95=sum(x>(7.815 if dof==3 else 5.991) for x in pre),
                   accepted_nis_above95=sum(x>(7.815 if dof==3 else 5.991) for x in post),
                   stationary_precision=stationary_matches/stationary_flags if stationary_flags else None,
                   stationary_recall=stationary_matches/true_stationary if true_stationary else None,
                   false_stationary_s=sum(dt[i] for i,r in enumerate(rows) if r["stationary"] and not r["stationary_truth"]),
                   bias_first_within_s=next((r["t_s"] for r in calibrated if abs(r["bias"]-r["bias_truth"])<.005),None),
                   bias_recovery_s=next((r["t_s"] for r in calibrated if r["t_s"]>=5. and abs(r["bias"]-r["bias_truth"])<.005),None))
    return metrics,rows
