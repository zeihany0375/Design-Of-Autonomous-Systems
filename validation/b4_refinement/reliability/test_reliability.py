import numpy as np
import pytest

from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.inertial import BiasCalibration, Imu, imu_sample
from mct443s_navigation.core.kinematics import Geometry

from evaluate import replay
from experiment import Evidence, Experiment, Tuning
from faults import Fault, external_rotation, fixture


def aligned(stamp, before, after):
    return (before+after)*.01,2e-8,[Imu(stamp-.02,before,np.array([0.,0.,9.81]),.0001),
                                   Imu(stamp,after,np.array([0.,0.,9.81]),.0001)]


def test_disagreement_persists_and_does_not_assign_source():
    bias = BiasCalibration()
    bias.valid = True
    detector = Evidence(Tuning())
    for i in range(6):
        result = detector.measure(1+i*.02,.02,.01,.01,np.eye(2)*1e-7,
                                  aligned(1+i*.02,0.01+i*.001,0.011+i*.001),bias)
    assert result["rotation"]=="AMBIGUOUS"
    assert result["wheel_rotation"]==result["gyro"]=="NOMINAL"
    for i in range(8):
        result = detector.measure(2+i*.02,.02,.01,.01,np.eye(2)*1e-7,aligned(2+i*.02,.5,.5),bias)
    assert result["rotation"]=="NOMINAL"


def test_genuine_short_rapid_change_and_matched_constant_rate():
    cal = BiasCalibration()
    cal.valid = True
    detector = Evidence(Tuning())
    for i in range(14):
        gyro = aligned(1+i*.02,1.,1.)
        assert detector.measure(1+i*.02,.02,0.,.02,np.eye(2)*1e-7,gyro,cal)["rotation"]=="NOMINAL"
    assert detector.measure(2.,.02,0.,-.01,np.eye(2)*1e-7,aligned(2.,1.,-1.),cal)["rotation"]=="NOMINAL"


@pytest.mark.parametrize("angular",[[0,0,float("nan")],[0,0,9.]])
def test_physical_and_finite_validity_rejection(angular):
    with pytest.raises(ValueError):
        imu_sample(1.,angular,[0,0,9.81],np.eye(3),np.eye(3))


def test_gyro_fallback_and_lost_translation_are_distinct():
    data,ref = fixture("curve",50,(Fault("gyro_missing",3.,3.35,0.),Fault("wheel_missing",4.,4.5,0.)))
    stats,rows,_ = replay(data,ref,"diagnostic")
    assert any(3.1<r["t_s"]<3.3 and r["gyro"]=="UNAVAILABLE" and r["pose_valid"] for r in rows)
    assert any(3.5<r["t_s"]<3.9 and r["rotation"]=="NOMINAL" for r in rows)
    assert all(not r["pose_valid"] for r in rows if r["t_s"]>4.2)
    assert stats["discontinuities"]==1


def test_detector_expiry_and_weight_bounds():
    cfg = Tuning(min_weight=.2)
    experiment = Experiment(Geometry(ticks=600),Settings(),"weighted",cfg)
    experiment.cal.valid = True
    experiment.step(1.,[0.,0.],False)
    for i in range(1,30):
        stamp = 1+i*.02
        experiment.step(stamp,[-.15*i,.15*i],aligned(stamp,-2.,2.))
        assert cfg.min_weight-1e-10<=experiment.evidence["gyro_weight"]<=1.
        assert np.linalg.eigvalsh(experiment.latest.pose_cov).min()>=-1e-10
    experiment.invalidate_wheels("stale")
    assert experiment.reliability["rotation"]=="UNAVAILABLE" and experiment.reliability["stamp"] is None


def test_slow_external_rotation_is_an_observability_limit():
    data,ref = external_rotation(42,.025)
    base,_,_ = replay(data,ref,"diagnostic")
    threshold,_,_ = replay(data,ref,"qualified")
    assert base["false_stationary_s"]>0 and threshold["false_stationary_s"]>0
    data,ref = external_rotation(42,.12)
    guarded,_,_ = replay(data,ref,"qualified")
    assert guarded["false_stationary_s"] < threshold["false_stationary_s"]


def test_bias_correction_is_bounded_and_covariance_is_not_reset():
    fault = Fault("gyro_step",2.5,6.1,.025)
    data,ref = fixture("stationary",51,(fault,))
    _,base,_ = replay(data,ref,"diagnostic",(fault,),q_bias=1e-10)
    _,gradual,_ = replay(data,ref,"gradual",(fault,),q_bias=1e-10)
    stats,cov,_ = replay(data,ref,"gradual_cov",(fault,),q_bias=1e-10)
    calibrated = [r for r in gradual if r["bias"] is not None]
    bias = [r["bias"] for r in calibrated]
    time = [r["t_s"] for r in calibrated]
    assert np.all(np.abs(np.diff(bias))<=.002*np.diff(time)+1e-12)
    assert base[-1]["bias"] != base[120]["bias"]
    assert base[-1]["bias_variance"]-base[120]["bias_variance"]<1e-9
    assert gradual[-1]["bias"]==cov[-1]["bias"]
    assert cov[-1]["bias_variance"]>gradual[-1]["bias_variance"]
    assert cov[-1]["heading_variance"]>=gradual[-1]["heading_variance"]
    assert stats["minimum_cov_eigen"]>0
    assert cov[-1]["cross_yaw_bias"]<0


def test_labels_are_scoring_only_and_diagnostics_preserve_m2():
    fault = Fault("gyro_freeze",4.,9.,0.)
    data,ref = fixture("figure8",71,(fault,))
    m2,_,_ = replay(data,ref,"M2")
    diag,tagged,_ = replay(data,ref,"diagnostic",(fault,))
    _,untagged,_ = replay(data,ref,"diagnostic")
    assert m2["position_rmse_mm"]==diag["position_rmse_mm"]
    assert m2["near_yaw_max_deg"]==diag["near_yaw_max_deg"]
    assert any(r["truth_gyro"] for r in tagged)
    for a,b in zip(tagged,untagged):
        assert (a["estimate_yaw_deg"],a["rotation"],a["bias"])==(b["estimate_yaw_deg"],b["rotation"],b["bias"])
