"""Measure recorded course and motion runs. No data from this script feeds control."""
import csv
import json
from collections import Counter, defaultdict
from pathlib import Path
import re
import sys

import numpy as np
import rosbag2_py as rb
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message

sys.path.insert(0, str(Path(__file__).parent/'b4'))
from gazebo_motion import trial, readiness, stamp_ns
from motion_noise import signed_arc, wheel_residuals
from run import rms

OUT = Path('evidence')


def messages(dst):
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(dst/'bag')), rb.ConverterOptions('cdr','cdr'))
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, b, t = reader.read_next()
        if topic != '/clock':
            yield topic, t, deserialize_message(b, types[topic])


def delivery(dst):
    streams = defaultdict(list)
    with (dst/'delivery.csv').open() as f:
        for row in csv.DictReader(f):
            streams[row['topic']].append((int(row['stamp_ns']), int(row['wall_ns'])))
    with (dst/'images.csv').open() as f:
        streams['/camera/image_raw'] = [(int(r['stamp_ns']), int(r['wall_ns'])) for r in csv.DictReader(f)]
    rates = {}
    for key, rows in streams.items():
        if len(rows) < 2 or key.startswith('/perception/dev'):
            continue
        sim, wall = np.asarray(rows).T
        rates[key] = dict(samples=len(sim), sim_hz=(len(sim)-1)*1e9/(sim[-1]-sim[0]),
                          wall_hz=(len(wall)-1)*1e9/(wall[-1]-wall[0]),
                          max_gap_ms=float(max(np.diff(sim)))/1e6,
                          non_increasing=int(sum(np.diff(sim)<=0)))
    images = {r[0] for r in streams['/camera/image_raw']}
    info = {r[0] for r in streams['/camera/camera_info']}
    return rates, len(images & info)


def clearance(x, y, yaw, ox, oy):
    # Distance between the two oriented rectangles, using corners in each local frame.
    # Separating-axis check also handles edge crossings without a contained corner.
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = x+.072226*c-ox, y+.072226*s-oy
    bx, by = c*dx+s*dy, c*dy-s*dx
    a, b, h = .135, .115, .1
    overlap = ((abs(dx)<=h+a*abs(c)+b*abs(s)) & (abs(dy)<=h+a*abs(s)+b*abs(c))
               & (abs(bx)<=a+h*(abs(c)+abs(s))) & (abs(by)<=b+h*(abs(c)+abs(s))))
    if np.any(overlap):
        return 0.
    def gap(u, v, hw, hh):
        return np.min(np.hypot(np.maximum(abs(u)-hw,0), np.maximum(abs(v)-hh,0)))
    return min(min(gap(dx+i*a*c-j*b*s, dy+i*a*s+j*b*c, h, h),
                   gap(bx+h*(i*c+j*s), by+h*(j*c-i*s), a, b))
               for i in (-1,1) for j in (-1,1))


def analyze(dst):
    meta, geom, _, _, data, truth, joints = trial(dst)
    residual, exposure, lateral = wheel_residuals(truth, joints, geom)
    delta = np.diff(np.array(joints), axis=0).sum(axis=0)*.034
    travel, turn = signed_arc(truth[:-1], truth[1:])
    rates, pairs = delivery(dst)
    raw = np.loadtxt(dst/'truth.csv', delimiter=',', skiprows=1, usecols=(0,2,3,4,5))
    report = dict(profile=meta["profile"], seed=meta["seed"], motion_noise_per_m=geom.motion_noise_per_m,
                  rates=rates, paired_images=pairs, truth_samples=len(raw),
                  truth_hz=(len(raw)-1)*1e9/(raw[-1,0]-raw[0,0]), truth_max_gap_ms=np.diff(raw[:,0]).max()/1e6,
                  truth_travel_m=travel[:,0].sum(), truth_yaw_rad=turn.sum(), lateral_travel_m=lateral,
                  wheel_travel_m=delta.tolist(), encoder_travel_m=delta.mean(),
                  encoder_yaw_rad=(delta[1]-delta[0])/geom.track, residual_m=residual.tolist(),
                  readiness=readiness(dst/'bag',meta['encoder_counts'],geom.ticks,True))
    diag, cmd, odom, lane, imu = [], [], [], [], []
    calibration = set()
    for name, t, msg in messages(dst):
        if name == '/perception/diagnostics':
            for status in msg.status:
                diag.append((t, {v.key:json.loads(v.value) for v in status.values}))
        elif name == '/cmd_vel':
            cmd.append((t,msg.linear.x,msg.angular.z))
        elif name == '/odom':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            cov = np.array(msg.pose.covariance).reshape(6,6)[np.ix_([0,1,5],[0,1,5])]
            assert np.isfinite(cov).all() and np.linalg.eigvalsh(cov).min() >= -1e-10
            odom.append((stamp_ns(msg.header.stamp),p.x,p.y,2*np.arctan2(q.z,q.w),
                         msg.twist.twist.linear.x,msg.twist.twist.angular.z,*cov.diagonal()))
        elif name == '/perception/dev/lane_info':
            lane.append((t,json.loads(msg.data)['valid']))
        elif name == '/camera/camera_info':
            calibration.add((msg.width,msg.height,*msg.k))
        elif name == '/imu/data':
            a = msg.linear_acceleration
            imu.append((msg.angular_velocity.z,np.linalg.norm([a.x,a.y,a.z])))
    report['intrinsics'] = list(calibration)
    report['final_diagnostic'] = diag[-1][1]
    report['queue_overflow'] = sum('overflow' in v['reason'] for t,v in diag)
    report['peak_pending'] = max(v['alignment_pending'] for t,v in diag)
    report['lane_valid_total'] = [sum(v for _,v in lane),len(lane)]
    o = np.array(odom)
    assert np.isfinite(o).all()
    report['final_pose_variances'] = o[-1,6:].tolist()
    if meta['trajectory']=='stationary':
        gyro, acc = np.asarray(imu).T
        report['stationary_gate'] = dict(samples=len(gyro), gyro_outside=int(sum(abs(gyro)>.09)),
                                        accel_outside=int(sum(abs(acc-9.80665)>.35)),
                                        longest_pass_s=max(map(len, ''.join('1' if v else '0' for v in
                                            (abs(gyro)<=.09)&(abs(acc-9.80665)<=.35)).split('0')))*.01)
    if cmd:
        c = np.asarray(cmd)
        active = np.flatnonzero(np.any(c[:,1:]!=0, axis=1))
        start, end = c[active[0],0], c[active[-1],0]
        report['zero_commands_during_motion'] = int(active[-1]-active[0]+1-len(active))
        report['final_zero'] = bool((c[-1,1:]==0).all())
        report['motion_states'] = dict(Counter(v['status'] for t,v in diag if start<=t<=end))
        report['motion_full_pose_invalid'] = sum(not v['full_pose_valid'] for t,v in diag if start<=t<=end)
        report['motion_lane_valid_total'] = [sum(v for t,v in lane if start<=t<=end),sum(start<=t<=end for t,v in lane)]
    if meta['trajectory'] in ('task1','task2'):
        second = meta['trajectory']=='task2'
        y0 = -.2 if second else 0.
        t,x,y,yaw,z = raw[raw[:,0]>=start].T
        x = x+5
        est = o[o[:,0]>=start]
        t_est = est[:,0]
        gx,gy,ga = [np.interp(t_est,t,sig) for sig in (x,y,yaw)]
        ex,ey,ea = est[:,1], est[:,2]+y0, est[:,3]
        track = np.column_stack((t_est,gx,gy,ga,ex,ey,ea,est[:,4:]))
        np.savetxt(OUT/(dst.name+'.csv'),track,delimiter=',',fmt=["%.0f"]+["%.10g"]*11,comments='',
                   header='stamp_ns,x_m,y_m,yaw_rad,m2_x_m,m2_y_m,m2_yaw_rad,v_mps,w_radps,var_x,var_y,var_yaw')
        log = dst.with_suffix('.log').read_text()
        errors = y.copy()
        if second:
            # Fixed spatial windows exclude both intended transitions.
            idx = (x<2.6)|((x>=4)&(x<6.6))|(x>=8.)
            errors = y[idx]-np.where((x[idx]>=4)&(x[idx]<6.6),.2,-.2)
            report['trigger_m'] = [float(n) for n in re.findall(r'detected at ([.0-9]+) m',log)]
            report['camera_confirmations'] = log.count('lane confirmed by camera')
            report['box_gap_m'] = [clearance(x,y,yaw,ox,oy) for ox,oy in ((4,-.2),(8,.2))]
            report['at_boxes_y_m'] = np.interp([4,8], x,y).tolist()
        report.update(finished='Stopping.' in log and report['final_zero'], truth_x_m=x[-1], m2_x_m=ex[-1],
                      path_m=np.hypot(np.diff(gx), np.diff(gy)).sum(),
                      m2_path_m=np.hypot(np.diff(ex), np.diff(ey)).sum(),
                      lane_max_m=max(abs(errors)),lane_rms_m=rms(errors),
                      heading_max_rad=max(abs(yaw)),heading_rms_rad=rms(yaw),
                      m2_heading_rms_rad=rms(ga-ea),m2_position_rms_m=rms(np.hypot(gx-ex,gy-ey)),
                      stopped_drift_m=np.hypot(x[-1]-np.interp(t[-1]-5e8,t,x),y[-1]-np.interp(t[-1]-5e8,t,y)))
    (OUT/(dst.name+'.json')).write_text(json.dumps(report,indent=2,default=lambda v: v.item())+'\n')
    print(dst.name,report.get('finished'),report.get('motion_states'),report['truth_travel_m'],report['truth_yaw_rad'])


if __name__ == '__main__':
    for path in sys.argv[1:]:
        analyze(Path(path))
