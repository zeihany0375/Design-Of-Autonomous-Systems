"""Focused regression for direct, inferred and uncertain static obstacle evidence."""

import json
from pathlib import Path
import csv

import numpy as np
import pytest

from mct443s_navigation.core.obstacle import Cluster, Confirmation, Evidence, Result, Scan, State, inspect
from mct443s_navigation.fixtures.obstacle_cases import BASIC, ORIGIN, sample
from mct443s_navigation.obstacle_transport import uncertain_fields
from validation.b3.run import input_scan
from validation.b3_refinement.static.models import (
    ErrorBound, Segment, point_bounds, segment_surface, supported_pairs, uncertainty)
from validation.b3_refinement.static.run import CFG, archived_cases, development, evaluate, matrix


def cluster(x, strong=False):
    point=(x,0.,.1)
    return Cluster((225,),point,(x,x,0.,0.),x,point,x<CFG.front,strong)


def evidence(*clusters):
    return Evidence(State.BLOCKED if any(c.strong for c in clusters) else State.UNKNOWN,
                    "returns", clusters)


def test_segment_rectangle_clipping_nearest_and_touch():
    a,b=np.array([-.1,.05,0.]),np.array([1.,.05,0.])
    box=(0.,.5,0.,.1)
    assert segment_surface(a,b,box)==pytest.approx([0.,.05,0.])
    assert segment_surface(b,a,box)==pytest.approx([0.,.05,0.])
    assert segment_surface(np.array([0.,.1,0.]),np.array([1.,.1,0.]),box) is not None
    assert segment_surface(a+[0,.2,0],b+[0,.2,0],box) is None


def test_local_support_invalid_gap_range_discontinuity_and_seam():
    step=2*np.pi/450
    ranges=np.ones(450)
    scan=Scan(ranges,0.,449*step,step,.02,12.)
    points={i:np.array([.3+k*.015, .15, .1]) for k,i in enumerate((449,0,1,2,4))}
    option=Segment(.05,.025)
    c=Cluster((449,0,1),(0.,0.,0.),(0.,0.,0.,0.),1.,None,False,False)
    pairs=list(supported_pairs(c,points,scan,option))
    assert [p[:2] for p in pairs]==[(449,0),(0,1)]
    partial=Scan(ranges[:100],0.,99*step,step,.02,12.)
    assert not list(supported_pairs(c,points,partial,option))
    invalid=Cluster((0,2,4),c.center,c.bounds,1.,None,False,False)
    assert not list(supported_pairs(invalid,points,scan,option))
    scan.ranges[0]=1.1
    assert not list(supported_pairs(c,points,scan,option))


def test_inclusive_circle_endpoint_does_not_count_twice():
    ranges=np.full(451,np.inf)
    ranges[[0,1,450]]=1.
    scan=Scan(ranges,0.,2*np.pi,2*np.pi/450,.02,12.)
    observed=inspect(scan,np.eye(3),ORIGIN,CFG)
    assert len(observed.clusters)==1
    assert observed.clusters[0].count==3
    assert not observed.clusters[0].strong
    assert observed.state==State.UNKNOWN


def test_directional_uncertainty_and_lower_bound_do_not_change_direct_state():
    bounded=ErrorBound("directional", .005, .005, np.deg2rad(.5))
    offsets=point_bounds(np.array([[3.,0.,0.]]),[0.,0.,0.],bounded)
    assert offsets[0,1]>offsets[0,0]
    observed=inspect(input_scan(sample(BASIC["ahead"])),np.eye(3),ORIGIN,CFG)
    refined, lower, _ = uncertainty(observed,ORIGIN,CFG,bounded)
    assert refined.state==State.BLOCKED
    nominal=Confirmation(CFG).update(refined,1.,1.)
    assert 0<=lower<nominal.clearance
    tangent=inspect(input_scan(sample(BASIC["touch"])),np.eye(3),ORIGIN,CFG)
    refined, lower, surface=uncertainty(tangent,ORIGIN,CFG,bounded)
    assert tangent.state==State.CLEAR and refined.state==State.UNKNOWN
    assert lower is not None and surface is not None
    assert Confirmation(CFG).update(refined,1.,1.).surface is None


@pytest.mark.parametrize("strong,weak",[(1.2,.35),(.35,1.2)])
def test_confirmed_and_uncertain_are_independent(strong,weak):
    state=Confirmation(CFG)
    observed=evidence(cluster(strong,True),cluster(weak),cluster(weak+.4))
    result=state.update(observed,1.,1.)
    assert result.state==State.BLOCKED
    assert result.clearance==pytest.approx(strong-CFG.front)
    assert result.uncertain_clearance==pytest.approx(weak-CFG.front)
    confirmed=state.update(observed,1.1,1.1)
    assert confirmed.clearance==pytest.approx(min(strong,weak)-CFG.front)
    assert not confirmed.uncertain_distance_valid


def test_uncertain_disappearance_hold_stale_invalid_clock_reset():
    state=Confirmation(CFG)
    weak=evidence(cluster(.14))
    assert state.update(weak,1.,1.).uncertain_clearance==0.
    assert state.update(weak,1.,1.01) is None
    assert state.update(weak,1.1,1.1).state==State.BLOCKED
    held=state.update(Evidence(State.CLEAR,"observed corridor"),1.2,1.2)
    assert held.state==State.BLOCKED and not held.distance_valid and not held.uncertain_distance_valid
    assert state.update(weak,1.3,1.7).uncertain_surface is None
    assert state.update(weak,2.,2.).uncertain_surface is not None
    invalid=state.update(Evidence(reason="invalid scan metadata or transform"),2.1,2.1)
    assert invalid.uncertain_surface is None
    state.reset()
    resumed=state.update(weak,.1,.1)
    assert resumed.state==State.UNKNOWN and resumed.uncertain_surface is not None


def test_standard_json_clearance_fields():
    invalid=json.dumps(uncertain_fields(Result()),allow_nan=False)
    fields=json.loads(invalid)
    assert fields["nearest_uncertain_clearance_m"] is None and not fields["uncertain_clearance_valid"]
    state=Confirmation(CFG)
    validated=state.update(evidence(cluster(.3)),1.,1.)
    fields=json.loads(json.dumps(uncertain_fields(validated),allow_nan=False))
    assert fields["uncertain_evidence_source"]=="measured_point"
    assert fields["nearest_uncertain_clearance_m"]==pytest.approx(.15)


def test_archived_matrix_and_deterministic_fixture_splits():
    baseline=[evaluate(c,"baseline") for c in archived_cases()]
    path=Path(__file__).resolve().parents[2]/"b3/results/confusion.csv"
    with path.open() as file:
        archived=[dict(row,count=int(row["count"])) for row in csv.DictReader(file)]
    assert matrix(baseline)==archived
    first,repeat=development("development"),development("development")
    for a,b in zip(first,repeat):
        np.testing.assert_array_equal(a.sampled[1],b.sampled[1])
    assert not {c.name for c in first} & {c.name for c in development("held_out")}


def test_supported_crossing_remains_weak_and_uses_no_new_ray():
    from validation.b3_refinement.static.models import segments

    points=np.array([[4.126,.176,.1],[4.142,.160,.1],[4.158,.144,.1]])
    ranges=np.linalg.norm(points-ORIGIN,axis=1)
    scan=Scan(ranges,.03,.038,.004,.02,12.)
    candidate=Cluster((0,1,2),tuple(points.mean(axis=0)),(4.126,4.158,.144,.176),
                      float(ranges.min()),None,False,True)
    original=Evidence(State.CLEAR,"observed corridor",(candidate,),points=points,hit_indices=(0,1,2))
    refined, provenance=segments(original,scan,CFG,Segment(.05,.025))
    assert refined.state==State.UNKNOWN
    assert len(provenance)==1
    assert refined.clusters[0].indices==candidate.indices
    assert not refined.clusters[0].strong
    history=Confirmation(CFG)
    assert not history.update(refined,1.,1.).distance_valid
    assert history.update(refined,1.1,1.1).state==State.BLOCKED
