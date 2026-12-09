"""Offline motion correction and detector-compatible moving-origin geometry."""

import numpy as np

from mct443s_navigation.core.obstacle import inspect_geometry, rays_in_base, validate
from study import pair


def timestamps(scan,start):
    ranges = validate(scan)
    if not np.isfinite(start) or start<=0 or scan.time_increment<=0:
        raise ValueError("scan has no positive acquisition timing")
    return start+np.arange(len(ranges))*scan.time_increment


def evaluate_geometry(scan, motion, rotation, mount, config, *, grouping="after", timing=None):
    """Keep the original range parameter on each translated and rotated ray."""
    ranges = validate(scan)
    relative = np.asarray(motion,float)
    if relative.shape!=(len(ranges),3) or not np.isfinite(relative).all():
        raise ValueError("every measured ray needs a complete finite relative pose")
    if timing is not None:
        timing("scan_validation")
    step = abs(scan.angle_increment)
    n = max(len(ranges),round(2*np.pi/step))
    # Partial-scan padding retains the original missing angular-sector veto.
    # Unacquired rays use nominal reference geometry and never contribute free space.
    rel = np.zeros((n,3))
    rel[:len(ranges)] = relative
    directions = rays_in_base(scan.angle_min+scan.angle_increment*np.arange(n),rotation,mount)
    base = np.broadcast_to(np.asarray(mount,float),(n,3))
    cos,sin = np.cos(rel[:,2]),np.sin(rel[:,2])

    def rotate(vectors):
        x,y,z = vectors.T
        return np.column_stack((cos*x-sin*y,sin*x+cos*y,z))

    origins = rotate(base)
    origins[:,:2] += rel[:,:2]
    corrected = rotate(directions)
    original = None
    if grouping=="before":
        original = base[:len(ranges)] + directions[:len(ranges)]*np.where(np.isfinite(ranges),ranges,0.)[:,None]
    if timing is not None:
        timing("origin_direction")
    return inspect_geometry(scan,ranges,corrected,origins,
                            abs(np.linalg.det(np.asarray(rotation)[:2,:2]))>1e-3,config,
                            grouping_points=original,timing=timing)


def causal_query(timeline,times,reference,delivery,budget,timing=None):
    from study import snapshot
    import numpy as np
    times = np.asarray(times)
    if len(times)<2 or np.any(np.diff(times)<=0) or not times[0]<=reference<=times[-1]:
        raise ValueError("inconsistent scan acquisition order or reference")
    end = times[-1]
    final = next((s.arrival for s in timeline if s.motion.stamp>=end),float("inf"))
    now = min(delivery+budget,max(delivery,final))
    history = snapshot(timeline,now)
    if timing is not None:
        timing("snapshot")
    support = history.support(times[0],end)
    if timing is not None:
        timing("interval_support")
    if support is None:
        reason = ("start" if not len(history.time) or history.time[0]>times[0] else
                  "end" if history.time[-1]<end else "interior")
        return None,now,reason,{},history
    from study import qualifies
    flags = {r:qualifies(support,r) for r in "ABCD"}
    flags["pre"] = qualifies(history.support(times[0]-.08,end),"D")
    if timing is not None:
        timing("qualification")
    poses = history.query(np.r_[reference,times])
    if timing is not None:
        timing("batch_lookup")
    motion = pair(poses[0],poses[1:])
    if timing is not None:
        timing("relative_transforms")
    return motion,now,"",flags,history
