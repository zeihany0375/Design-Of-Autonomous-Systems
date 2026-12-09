import numpy as np
import pytest

from mct443s_navigation.core.kinematics import relative
from scenes import reference
from study import (State, Snapshot, endpoint_cov, increment_cov, jacobians, pair,
                   production_history, qualifies, rays, reference_states, snapshot)


@pytest.mark.parametrize("case",["curve","reverse","rotations","near_zero"])
def test_batch_and_exact_constant_twist(case):
    ref = reference(case,heading=.7)
    states = reference_states(ref,np.arange(3.5,4.201,.02))
    times = np.array([3.5,3.501,3.535,3.612,4.199])
    single = production_history(states)
    batch = Snapshot(states)
    truth = ref(times-1)[0][:,:3]
    np.testing.assert_allclose(batch.query(times),[single.query(t) for t in times],atol=1e-11)
    np.testing.assert_allclose(batch.query(times),truth,atol=1e-11)


def test_direction_inverse_and_composition():
    a,b,c = np.array([[.1,.2,.7],[.4,.6,3.1],[.5,.9,3.4]])
    ab,bc,ac = pair(a,b),pair(b,c),pair(a,c)
    inverse = pair(b,a)
    np.testing.assert_allclose(inverse,pair(ab,np.zeros(3)),atol=1e-12)
    angle = ab[2]
    r = np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    np.testing.assert_allclose(ac,np.r_[ab[:2]+r@bc[:2],ab[2]+bc[2]],atol=1e-12)
    np.testing.assert_allclose(pair(a,a),np.zeros(3))


def test_endpoint_points_available_across_rejected_interior_gap():
    states = reference_states(reference("curve"),np.array([4.,4.02,4.08,4.10]))
    h = Snapshot(states)
    assert np.isfinite(h.query([4.02,4.08])).all()
    assert h.support(4.02,4.08) is None
    assert h.support(4.085,4.095) is not None
    assert np.isnan(h.query([3.99,4.05,4.11])).all()


def test_causal_late_bracket_and_experimental_reliability():
    states = reference_states(reference("curve"),np.array([4.,4.02,4.04]))
    states[1].flags["rotation"] = "AMBIGUOUS"
    states[2].arrival = 4.059
    early = snapshot(states,4.05)
    assert early.support(4.,4.031) is None
    late = snapshot(states,4.06)
    supported = late.support(4.,4.031)
    assert qualifies(supported,"A") and qualifies(supported,"B") and qualifies(supported,"C")
    assert not qualifies(supported,"D")


def test_wrapping_chooses_short_path():
    ref = reference("rotations",heading=3.)
    s = reference_states(ref,np.array([3.43,3.45,3.47]))
    for row in s:
        row.motion.pose[2] = (row.motion.pose[2]+np.pi)%(2*np.pi)-np.pi
    h = Snapshot(s)
    a,b = h.query([3.44,3.46])
    np.testing.assert_allclose(pair(a,b)[2],.02*np.pi,atol=1e-12)


def test_relative_jacobians_and_covariance():
    a,b = np.array([[.3,.2,.83],[1.1,.1,1.45]])
    ja,jb = jacobians(a,b)
    d = np.eye(3)*1e-6
    for analytic,numerical in ((ja,[(relative(a+x,b)-relative(a-x,b))/2e-6 for x in d]),
                               (jb,[(relative(a,b+x)-relative(a,b-x))/2e-6 for x in d])):
        np.testing.assert_allclose(analytic,np.asarray(numerical).T,atol=1e-9)
    h = Snapshot(reference_states(reference("curve"),np.arange(4.,4.22,.02)))
    for cov in (endpoint_cov(a,b,np.eye(3),np.eye(3)),increment_cov(h,4.011,4.111,False),
                increment_cov(h,4.011,4.111,True)):
        np.testing.assert_allclose(cov,cov.T,atol=1e-14)
        assert np.linalg.eigvalsh(cov).min()>=-1e-14
    # Correlated wheel quantization cancels shared interior endpoints.
    z = Snapshot(reference_states(reference("straight"),np.arange(4.,4.22,.02)))
    assert increment_cov(z,4.01,4.11,True)[0,0] < increment_cov(z,4.01,4.11,False)[0,0]


def test_lost_epoch_and_eviction():
    from dataclasses import replace
    ref = reference("straight")
    s = reference_states(ref,np.array([4.,4.02,4.04,4.06]))
    s[2] = State(replace(s[2].motion,valid=False),4.05,{})
    assert snapshot(s,4.045).support(4.,4.02) is not None
    assert snapshot(s,4.06).support(4.02,4.06) is None
    assert production_history(s).between(4.02,4.06) is None
    h = snapshot(reference_states(ref,np.arange(4.,6.101,.02)),6.2)
    assert h.support(4.,4.015) is None


def test_schedule_uses_ray_index_and_includes_endpoints():
    a = rays(3.,.1)
    assert len(a)==450 and a[0]==3. and a[-1]==3.1
    np.testing.assert_allclose(np.diff(a),.1/449,atol=1e-15)


def test_audited_reset_and_archived_metrics(tmp_path):
    from audits import baseline, continuity
    continuity(tmp_path)
    baseline(tmp_path)
