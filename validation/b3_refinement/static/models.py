"""Experimental static refinements. Production classification does not import these."""

from dataclasses import dataclass, replace

import numpy as np

from mct443s_navigation.core.obstacle import State, inside, inspect


@dataclass(frozen=True)
class Segment:
    length: float
    range_jump: float
    min_cosine: float = .85


@dataclass(frozen=True)
class ErrorBound:
    mode: str = "directional"
    range_m: float = 0.
    translation_m: float = 0.
    yaw_rad: float = 0.
    beam_rad: float = 0.


def segment_surface(a, b, box):
    """Clip a finite segment against a rectangle and return its minimum-x point."""
    enter, leave = 0., 1.
    delta = b-a
    for dim, lo, hi in ((0, box[0], box[1]), (1, box[2], box[3])):
        if abs(delta[dim]) < 1e-12:
            if not lo <= a[dim] <= hi:
                return None
        else:
            l, h = sorted(((lo-a[dim])/delta[dim], (hi-a[dim])/delta[dim]))
            enter, leave = max(enter,l), min(leave,h)
            if enter > leave:
                return None
    return a+delta*(enter if delta[0]>=0 else leave)


def supported_pairs(cluster, points, scan, options):
    count = len(scan.ranges)
    seam = abs(count*abs(scan.angle_increment)-2*np.pi) <= abs(scan.angle_increment)*.05

    def connected(i, j):
        return abs(i-j) == 1 or (seam and {i,j} == {0,count-1})

    indices = cluster.indices
    for k,(i,j) in enumerate(zip(indices,indices[1:])):
        if not connected(i,j) or not np.isfinite([scan.ranges[i],scan.ranges[j]]).all():
            continue
        a,b = points[i],points[j]
        direction=b-a
        length=np.linalg.norm(direction)
        if not 1e-8 < length <= options.length or abs(scan.ranges[i]-scan.ranges[j]) > options.range_jump:
            continue
        # At least one adjacent third sample must support the same local tangent.
        supports = []
        if k and connected(indices[k-1],i):
            supports.append((indices[k-1],i))
        if k+2<len(indices) and connected(j,indices[k+2]):
            supports.append((j,indices[k+2]))
        for l,r in supports:
            adjacent=points[r]-points[l]
            scale=np.linalg.norm(adjacent)
            if (1e-8 < scale <= options.length and np.isfinite([scan.ranges[l],scan.ranges[r]]).all()
                    and abs(scan.ranges[l]-scan.ranges[r]) <= options.range_jump
                    and np.dot(adjacent,direction) >= options.min_cosine*scale*length):
                yield i,j,a,b
                break


def segments(evidence, scan, config, options):
    if not evidence.clusters:
        return evidence, ()
    points = dict(zip(evidence.hit_indices, evidence.points))
    inferred=[]
    clusters=[]
    for cluster in evidence.clusters:
        if cluster.surface is not None:
            # Preserve directly measured clearance, even if interpolation would be closer.
            clusters.append(cluster)
            continue
        crossings=[]
        for i,j,a,b in supported_pairs(cluster,points,scan,options):
            for box in (config.footprint,config.corridor):
                point=segment_surface(a,b,box)
                if point is not None:
                    crossings.append((tuple(map(float,point)),i,j))
        if crossings:
            nearest=min(crossings)
            inferred.append(nearest)
            clusters.append(replace(cluster,surface=nearest[0],strong=False,
                                    overlap=bool(inside(np.array([nearest[0]]),config.footprint)[0])))
        else:
            clusters.append(cluster)
    if inferred:
        state=State.UNKNOWN if evidence.state==State.CLEAR else evidence.state
        evidence=replace(evidence,state=state,clusters=tuple(clusters),
                         reason="weak supported segment" if state==State.UNKNOWN else evidence.reason)
    return evidence,tuple(inferred)


def point_bounds(points, origin, errors):
    radial=points[:,:2]-np.asarray(origin)[:2]
    distance=np.linalg.norm(radial,axis=1)
    angle=errors.yaw_rad+errors.beam_rad
    if errors.mode=="isotropic":
        radius=errors.translation_m+errors.range_m+(distance+errors.range_m)*angle
        return np.repeat(radius[:,None],2,axis=1)
    unit=np.divide(radial,distance[:,None],out=np.zeros_like(radial),where=distance[:,None]>0)
    tangent=np.abs(radial[:,::-1])
    # The remainder bounds curvature of the rotation and the range/angle product.
    remainder=distance*angle**2/2+errors.range_m*angle
    return (errors.translation_m+errors.range_m*np.abs(unit)+angle*tangent+
            remainder[:,None])


def uncertainty(evidence, origin, cfg, errors):
    if evidence.points is None or not len(evidence.points):
        return evidence,None,None
    centers=evidence.points[:,:2]
    half=point_bounds(evidence.points,origin,errors)
    lo,hi=centers-half,centers+half
    candidate=np.zeros(len(lo),dtype=bool)
    direct=np.zeros(len(lo),dtype=bool)
    for box in (cfg.footprint,cfg.corridor):
        candidate |= ((lo[:,0]<=box[1]) & (hi[:,0]>=box[0]) &
                      (lo[:,1]<=box[3]) & (hi[:,1]>=box[2]))
        direct |= inside(evidence.points,box)
    possible=np.flatnonzero(candidate & ~direct)
    closest=(tuple(evidence.points[possible[np.argmin(lo[possible,0])]]) if len(possible) else None)
    if len(possible) and evidence.state==State.CLEAR:
        evidence=replace(evidence,state=State.UNKNOWN,reason="possible intersection under uncertainty")
    lower=max(0.,float(lo[candidate,0].min())-cfg.front) if candidate.any() else None
    return evidence,lower,closest


def examine(scan, rotation, origin, config, segment=None, errors=None):
    evidence=inspect(scan,rotation,origin,config)
    inferred=()
    lower=possible=None
    if segment:
        evidence,inferred=segments(evidence,scan,config,segment)
    if errors:
        evidence,lower,possible=uncertainty(evidence,origin,config,errors)
    return evidence,inferred,lower,possible


def resolution(scan, origin, config):
    low,high=config.corridor[2:]
    lateral=max(abs(low-origin[1]),abs(high-origin[1]))
    far=config.front+np.arange(1,config.bands+1)*config.horizon/config.bands
    ranges=np.hypot(np.maximum(abs(far-origin[0]),abs(config.front-origin[0])),lateral)
    return 2*ranges*np.sin(abs(scan.angle_increment)/2)
