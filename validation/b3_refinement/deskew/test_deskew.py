import csv

import numpy as np
import pytest

from mct443s_navigation.core.obstacle import Config, Confirmation, State, inspect, ray_box
from mct443s_navigation.fixtures.obstacle_cases import BASIC, ORIGIN
from study import pair, replay
from deskew import causal_query, evaluate_geometry, timestamps
from scan_fixtures import constant, scan_record, sensors, reference_truth
from run_deskew import archive


@pytest.mark.parametrize("v,w",[(0.,0.),(.8,0.),(0.,1.),(.65,-.5)])
@pytest.mark.parametrize("phase",[0.,.5,1.])
def test_exact_motion_matches_independent_world_hits(v,w,phase):
    truth = constant(v,w)
    shapes = BASIC["oblique"]+BASIC["displaced"]
    scan,t,_,world = scan_record(shapes,truth,4.3,phase=.008)
    anchor = t[0]+phase*(t[-1]-t[0])
    p = truth(np.r_[anchor,t]-1)[0][:,:3]
    _,expected = reference_truth(shapes,world,p[0])
    ev = evaluate_geometry(scan,pair(p[0],p[1:]),np.eye(3),ORIGIN,Config(no_return="inf"))
    ids = np.flatnonzero(np.isfinite(scan.ranges))
    assert ev.hit_indices==tuple(ids)
    np.testing.assert_allclose(ev.points[:,:2],expected[ids],atol=1e-12)
    np.testing.assert_allclose(ev.points[:,2],ORIGIN[2],atol=1e-12)
    np.testing.assert_allclose(timestamps(scan,t[0]),t,atol=0.)


def test_moving_origins_independently_change_intersections():
    origins = np.array([[0.,0.,0.],[.2,.3,0.],[.2,0.,0.]])
    rays = np.tile([1.,0.,0.],(3,1))
    entry,exit,relevant = ray_box(origins,rays,(.5,1.,-.15,.15))
    np.testing.assert_equal(relevant,[True,False,True])
    np.testing.assert_allclose(entry[relevant],[.5,.3])
    np.testing.assert_allclose(exit[relevant],[1.,.8])


def test_unknown_and_missing_rays_are_never_counted_as_free():
    truth = constant(.4,.5)
    for missing,mode in (((),"unknown"),(tuple(range(190,270)),"inf")):
        scan,t,_,_ = scan_record((),truth,4.7,missing=missing)
        p=truth(t-1)[0][:,:3]
        ev=evaluate_geometry(scan,pair(p[0],p),np.eye(3),ORIGIN,Config(no_return=mode))
        assert ev.state==State.UNKNOWN and not ev.hit_indices
        assert min(ev.coverage)<1.


@pytest.mark.parametrize("sign",[1.,-1.])
def test_stationary_partial_and_index_gaps_preserve_b3(sign):
    scan,t,_,_ = scan_record(BASIC["oblique"],constant(0.,0.),4.7,partial=True,missing=(112,),sign=sign)
    original=inspect(scan,np.eye(3),ORIGIN)
    corrected=evaluate_geometry(scan,np.zeros((len(t),3)),np.eye(3),ORIGIN,Config())
    assert corrected.hit_indices==original.hit_indices
    assert corrected.clusters==original.clusters
    assert corrected.coverage==original.coverage
    assert corrected.state==original.state
    assert 112 not in corrected.hit_indices


def test_late_bracket_and_reversed_time_rejected():
    truth=constant(.45,.75)
    timeline,_=replay(sensors(truth,888))
    scan,t,_,_=scan_record((),truth,4.701)
    anchor=(t[0]+t[-1])/2
    assert causal_query(timeline,t,anchor,t[-1]+.002,0.)[0] is None
    r,now,_,_,h=causal_query(timeline,t,anchor,t[-1]+.002,.05)
    assert len(r)==450 and all(s.arrival<=now for s in h.states)
    with pytest.raises(ValueError):
        causal_query(timeline,t[::-1],anchor,t[-1]+.002,.05)
    with pytest.raises(ValueError):
        evaluate_geometry(scan,r[:-1],np.eye(3),ORIGIN,Config())


def test_confirmation_rejects_duplicate_and_late_old_result():
    scan,_,_,_=scan_record(BASIC["ahead"],constant(0.,0.),4.)
    ev=inspect(scan,np.eye(3),ORIGIN)
    c=Confirmation()
    assert c.update(ev,4.2,4.3).state==State.BLOCKED
    assert c.update(ev,4.2,4.4) is None
    assert c.update(ev,4.1,4.3) is None
    assert c.update(ev,4.4,4.8).state==State.UNKNOWN


def test_archived_metrics_and_oracle(tmp_path):
    archive(tmp_path)
    with (tmp_path/"archived.csv").open() as f:
        rows=list(csv.DictReader(f))
    for method in ("S1","S2","S3"):
        assert sum(r["method"]==method for r in rows)==42
    raw=[r for r in rows if r["method"]=="S1"]
    assert sum(r["truth"]=="BLOCKED" and r["output"]=="CLEAR" for r in raw)==3
    assert max(float(r["surface_max_mm"]) for r in raw)==pytest.approx(116.2493609311)
    assert max(float(r["surface_max_mm"]) for r in rows if r["method"]=="S2")<1e-8
