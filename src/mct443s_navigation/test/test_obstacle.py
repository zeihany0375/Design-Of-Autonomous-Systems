"""Independent checks for scan geometry, coverage and temporal policy."""

from dataclasses import replace

import numpy as np
import pytest

from mct443s_navigation.core.obstacle import Config, Confirmation, Scan, State, inspect, rays_in_base
from mct443s_navigation.fixtures.obstacle_cases import BASIC, DEV, HELD, ORIGIN, Shape, clearance, sample


CFG = Config(no_return="inf")


def make_packet(name="clear", **kwargs):
    a,r,_,_,dt = sample(BASIC[name], **kwargs)
    return Scan(r,a[0],a[-1],a[1]-a[0],.02,12.,.1,dt)


def run(scan, cfg=CFG, rotation=np.eye(3), origin=ORIGIN):
    return inspect(scan, rotation, origin, cfg)


def test_polar_transform_nominal_and_tilted():
    nominal = rays_in_base([0, np.pi/2], np.eye(3), ORIGIN)
    np.testing.assert_allclose(nominal+ORIGIN, [[1.07822,0,.1003],[.07822,1,.1003]], atol=1e-9)
    rotation = np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
    np.testing.assert_allclose(rays_in_base([0,np.pi/2],rotation,[.2,-.3,1.]),[[0,1,0],[0,0,1]],
                               atol=1e-9)
    a,r,_,truth,dt=sample(BASIC["ahead"],origin=(.07822,.05,.1),yaw=np.pi/2)
    yaw=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    out=run(Scan(r,a[0],a[-1],a[1]-a[0],.02,12.,.1,dt),rotation=yaw,origin=(.07822,.05,.1))
    np.testing.assert_allclose(out.points[:,:2],truth[list(out.hit_indices)],atol=1e-10)


@pytest.mark.parametrize("changes", [dict(ranges=[]), dict(angle_increment=0.),dict(angle_max=.1),
                                    dict(range_min=13.),dict(scan_time=-1.),dict(intensities=[1.]),
                                    dict(time_increment=float("nan"))])
def test_metadata_rejection(changes):
    assert run(replace(make_packet(),**changes)).reason == "invalid scan metadata or transform"


@pytest.mark.parametrize("value", [float("nan"),float("-inf"),-1.,0.,.01,13.,12.])
def test_invalid_is_not_free(value):
    scan=make_packet()
    scan.ranges[225]=value
    observation=run(scan)
    assert observation.state==State.UNKNOWN
    assert 225 not in observation.hit_indices


def test_known_no_return_differs_from_unknown_and_bounded_range():
    scan=make_packet()
    assert run(scan).state==State.CLEAR
    assert run(scan,replace(CFG,no_return="unknown")).state==State.UNKNOWN
    assert run(replace(scan,range_max=.8)).state==State.UNKNOWN
    scan.ranges[225]=12.
    assert run(scan,replace(CFG,no_return="inf_or_max")).state==State.CLEAR


def test_original_indices_break_clusters_and_range_adapts():
    scan=make_packet()
    scan.ranges[224:230]=[3.,3.,np.nan,3.,3.,3.]
    fixed=run(scan,replace(CFG,gap_mode="fixed",fixed_gap=.02))
    adaptive=run(scan)
    assert len(fixed.clusters)==5
    assert [c.indices for c in adaptive.clusters]==[(224,225),(227,228,229)]


def test_full_seam_merges_but_partial_does_not():
    full=make_packet("behind")
    assert len(run(full).clusters)==1
    ranges=np.full(120,np.inf)
    ranges[[0,-1]]=1.
    step=2*np.pi/450
    partial=Scan(ranges,-np.pi,-np.pi+119*step,step,.02,12.)
    assert len(run(partial).clusters)==2
    assert run(partial).state==State.UNKNOWN


@pytest.mark.parametrize("name,expected", [("ahead",State.BLOCKED),("beside",State.CLEAR),
                                            ("intrusion",State.BLOCKED),("behind",State.CLEAR),
                                            ("horizon_beyond",State.CLEAR),("overlap",State.BLOCKED)])
def test_corridor_geometry(name,expected):
    e=run(make_packet(name))
    assert e.state==expected
    r=Confirmation(CFG).update(e,1.,1.)
    if expected==State.BLOCKED:
        assert r.clearance==pytest.approx(clearance(BASIC[name]),abs=.03)
        assert r.overlap == (name=="overlap")
    else:
        assert not r.distance_valid
        assert np.isnan(r.clearance)


def test_invalid_transform_and_near_surface_occlusion():
    assert run(make_packet(),rotation=np.zeros((3,3))).state==State.UNKNOWN
    # A nearer side hit truncates rays entering farther portions of the corridor.
    ray=make_packet()
    ray.ranges[210]=.025
    c=run(ray)
    assert c.state==State.UNKNOWN
    assert min(c.coverage)<1


def test_temporal_confirm_release_and_reset():
    machine=Confirmation(CFG)
    clear=run(make_packet())
    strong=run(make_packet("ahead"))
    assert [machine.update(clear,t,t).state for t in (1.,1.1,1.2)]==[State.UNKNOWN,State.UNKNOWN,State.CLEAR]
    assert machine.update(strong,1.3,1.3).state==State.BLOCKED
    held=machine.update(clear,1.4,1.4)
    assert held.state==State.BLOCKED and not held.distance_valid
    assert machine.update(clear,1.5,1.5).state==State.BLOCKED
    assert machine.update(clear,1.6,1.6).state==State.CLEAR
    assert machine.update(clear,1.7,2.1).state==State.UNKNOWN
    assert machine.update(clear,2.2,2.1).state==State.UNKNOWN
    machine.reset()
    assert machine.update(clear,.1,.1).state==State.UNKNOWN


def test_weak_requires_consistent_distinct_scans():
    scan=make_packet()
    scan.ranges[225]=.8
    weak=run(scan)
    machine=Confirmation(CFG)
    assert weak.reason=="weak return"
    assert machine.update(weak,1.,1.).state==State.UNKNOWN
    assert machine.update(weak,1.,1.05) is None
    assert machine.update(weak,.97,1.06) is None
    assert machine.update(weak,1.1,1.1).state==State.BLOCKED
    assert machine.update(weak,1.6,1.6).state==State.UNKNOWN


def test_independent_shape_truth_and_disjoint_fixture_splits():
    assert set(DEV).isdisjoint(HELD)
    assert set(DEV.values()).isdisjoint(HELD.values())
    rect=Shape(1.,0.,.1,.2)
    assert clearance((rect,))==pytest.approx(.75)
    first=sample((rect,),noise_mm=5,seed=721)
    second=sample((rect,),noise_mm=5,seed=721)
    np.testing.assert_array_equal(first[1],second[1])
    # Exactly tangent to the corridor in continuous geometry but not necessarily sampled.
    assert clearance(BASIC["touch"])==pytest.approx(.95)
    assert run(make_packet("touch")).state==State.CLEAR
