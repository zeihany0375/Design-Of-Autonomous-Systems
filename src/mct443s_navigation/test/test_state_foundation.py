import numpy as np
import pytest

from mct443s_navigation.core.kinematics import Geometry, arc, base_pose, base_twist, quaternion, wheel_positions
from mct443s_navigation.core.inertial import BiasCalibration, ImuBuffer, imu_sample
from mct443s_navigation.fixtures.motion import trajectory, wheel_samples


@pytest.mark.parametrize("scene",["stationary","straight","rotation","curve"])
def test_independent_b1_trajectory(scene):
    case=Geometry()
    times=np.arange(101)/50
    q=wheel_samples(scene,times)
    pose=np.array([-case.offset,0.,0.])
    for a,b in zip(q,q[1:]):
        (ds,angle),_=case.increment(a,b,.02)
        pose,_,_=arc(pose,ds,angle)
    truth=trajectory(scene,2.)
    np.testing.assert_allclose(base_pose(pose,case.offset)[0], [*truth["base_m"],truth["yaw_rad"]],atol=1e-10)


def test_signs_continuous_wrapping_and_twist():
    assert wheel_positions(["R","L"],[1.,-1.],"L","R").tolist()==[-1.,1.]
    with pytest.raises(ValueError):
        wheel_positions(["L","L"],[0,0],"L","R")
    cfg=Geometry(wrapped=True)
    assert cfg.increment([-3.1,3.1],[3.1,-3.1],.02)[0][0]>0
    with pytest.raises(ValueError):
        cfg.increment([0,0],[0,0],.09)
    assert base_twist(0.,1.,.057226)[0].tolist()==[0.,.057226,1.]
    assert np.linalg.norm(quaternion(19.))==pytest.approx(1.)


def test_rotation_and_timestamp_alignment():
    buffer=ImuBuffer()
    r=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
    sample=imu_sample(.01,[0,2,0],[0,9.81,0],np.diag([1.,2.,3.]),r)
    assert sample.yaw_rate==2 and sample.variance==2
    for t in (0.,.01,.02,.03):
        assert buffer.add(imu_sample(t,[0,0,1+t],[0,0,9.81],np.eye(3)*.01,np.eye(3)))
    assert not buffer.add(sample)
    angle,var,_=buffer.interval(.005,.025)
    assert angle==pytest.approx(.0203) and 0<var<.01*.02**2
    assert buffer.interval(.005,.035) is None


def test_stationary_calibration_rejects_constant_external_rotation():
    cal=BiasCalibration(duration=1.)
    for i in range(105):
        s=imu_sample(i*.01,[0,0,.2],[0,0,9.81],np.eye(3)*.01,np.eye(3))
        cal.observe([0,0],[s],.01)
    assert not cal.valid
    for i in range(105,215):
        s=imu_sample(i*.01,[0,0,.02],[0,0,9.81],np.eye(3)*.01,np.eye(3))
        cal.observe([0,0],[s],.01)
    assert cal.valid and cal.bias==pytest.approx(.02)
