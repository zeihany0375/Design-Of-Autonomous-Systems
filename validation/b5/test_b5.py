import json
from pathlib import Path

import numpy as np
import pytest

from mct443s_navigation.core.lane import GroundCamera, LaneConfig, detect
from mct443s_navigation.core.obstacle import Config, Scan, inspect
from mct443s_navigation.fixtures.model import Rig
from configuration import manifest
from suite import compare, numeric_tree
from world import CALIBRATION, FRAMES, RATES, RIG, ROTATION, World, paused, source_ns


def test_manifest_matches_frozen_baseline():
    archived=json.loads((Path(__file__).parent/"config/hardware_and_baseline.json").read_text())
    assert archived==json.loads(json.dumps(manifest()))
    assert RIG.hfov_deg==Rig().hfov_deg==60
    assert archived["physical"]["camera"]["nominal_manufacturer"]["horizontal_fov_deg"]==62.2
    assert archived["reviewed"]["b2"]["lookahead_m"]==1.1
    assert archived["reviewed"]["b3"]["no_return"]=="unknown"
    assert archived["reviewed"]["b4"]["method"]=="M2"


def test_deterministic_shared_pose_and_camera_geometry():
    a,b=World("S04",28.),World("S04",28.)
    for t in (0.,6.2,15.5):
        np.testing.assert_array_equal(a.at([t]),b.at([t]))
        np.testing.assert_array_equal(a.image(t),b.image(t))
        np.testing.assert_array_equal(a.scan(t),b.scan(t))
    np.testing.assert_allclose(a.at([1.,11.,22.])[:,1],[0.,.4,0.],atol=1e-10)
    assert [box.x for box in a.obstacles(0.)]==[4.,8.]


def test_forward_encoder_sign_and_straight_distance():
    w=World("S02",26.)
    q=w.wheel(10.)
    assert q[0]<0.<q[1]
    assert w.at([25.])[0,0]==pytest.approx(10.,abs=1e-6)


def test_consistent_imu_trend_and_lever_arm():
    w=World("S04",28.,seed=123)
    t,index=6.1,610
    gyro,acc=w.imu(t,index)
    np.testing.assert_array_equal(gyro,w.imu(t,index)[0])
    assert gyro[2]==pytest.approx(w.at([t])[0,4]+.018,abs=.04)
    assert acc[2]==pytest.approx(9.80665,abs=.1)
    assert np.linalg.det(ROTATION)==pytest.approx(1.)


def test_stationary_lidar_and_camera_agree_with_world():
    w=World("S01",6.)
    front=RIG.scan_size//2
    assert w.scan(2.)[front]==pytest.approx(1.4-.09-RIG.lidar_xyz[0])
    lane=detect(w.image(2.),GroundCamera(CALIBRATION,ROTATION,RIG.camera_xyz))
    assert lane.valid and abs(lane.lanes[0].center_y_m)<.01


@pytest.mark.parametrize("stream",RATES)
def test_acquisition_schedule_uses_common_integer_epoch(stream):
    rate=RATES[stream]
    ns=[source_ns(i,stream) for i in range(rate+1)]
    assert ns[0]==0 and ns[-1]==10**9
    assert all(a<b for a,b in zip(ns,ns[1:]))
    assert not paused("S01",stream,8.5)


def test_interruptions_are_sensor_specific():
    assert paused("S06","camera",3.7)
    assert not paused("S06","wheel",3.7)
    assert paused("S06","wheel",8.3)
    assert not paused("S06","imu",8.3)


def test_optional_disturbances_preserve_the_reference_and_schedules():
    w = World("S06", 20.)
    pose = w.at([13., 15., 17.1])
    assert w.image(3.8, stress=True).max() < 100
    assert w.wheel(13., stress=True)[0] > w.wheel(13.)[0]
    assert abs(w.wheel(15., stress=True)[1]) < abs(w.wheel(15.)[1])
    assert w.wheel(17.1, stress=True)[0] > w.wheel(17.1)[0] + 2.
    assert w.imu(10.2, 1020, stress=True)[0][2] - w.imu(10.2, 1020)[0][2] == pytest.approx(.08)
    np.testing.assert_array_equal(pose, w.at([13., 15., 17.1]))
    obstacle_world = World("S05", 10.)
    angles = obstacle_world.angles
    ranges = obstacle_world.scan(8.5, rolling=False)
    assert np.isnan(ranges).all()
    scan = Scan(ranges, angles[0], angles[-1], angles[1]-angles[0], .02, 12., .1, 0.)
    coverage = inspect(scan, np.eye(3), RIG.lidar_xyz, Config(no_return="inf"))
    assert coverage.state == 0
    assert len(obstacle_world.obstacles(4.5)) == 1


def test_comparison_handles_missing_and_invalid_values():
    first={"0":{"valid":False,"lanes":[]}, "2":{"valid":True,"lanes":[{"center_y_m":0.}]}}
    second={"0":{"valid":False,"lanes":[]}, "3":{"valid":True,"lanes":[{"center_y_m":0.}]}}
    result=compare(first,second,"lane_info")
    assert result["matched_compared"]==result["equivalent"]==1
    assert not numeric_tree(None,0.)
    assert numeric_tree([0.4,None],[0.4000000001,None])


def test_truth_and_frames_are_isolated():
    for frame in FRAMES.values():
        assert frame.startswith("b5_demo/")
    source=(Path(__file__).parent/"runtime.py").read_text()
    assert 'self.reference=World' in source
    assert 'PREFIX+"reference_path"' in source and 'create_subscription(RosPath' not in source
