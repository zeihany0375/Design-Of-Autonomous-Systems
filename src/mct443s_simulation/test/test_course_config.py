"""Exercise the same temporary ROS YAML as the real course startup."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('runner', ROOT/'scripts/run_course.py')
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


@pytest.mark.parametrize('course', ['task1', 'task2'])
@pytest.mark.parametrize('profile,override,ticks', [
    ('baseline',None,0), ('nominal',None,224), ('stress',None,224),
    ('nominal',0,0), ('baseline',1200,1200)])
def test_effective_settings(tmp_path,course,profile,override,ticks):
    layer = tmp_path/'overrides.yaml'
    if override is not None:
        layer.write_text(f'encoder:\n  counts_per_revolution: {override}\n')
    args = SimpleNamespace(sensor_noise_profile=profile,sensor_noise_seed='443',
                           sensor_noise_overrides=layer if layer.exists() else None)
    stub = SimpleNamespace(course=course,simulation=ROOT,workspace=tmp_path)
    settings = yaml.safe_load(runner.CourseLaunch.robot_config(stub,args).read_text())
    assert settings['/**/lane_detection']['ros__parameters']['threshold_mode']=='auto'
    state = settings['/**/state_estimation']['ros__parameters']
    assert state['ticks']==ticks==stub.noise.encoder.counts_per_revolution
    assert state["method"] == "M2"
    default = yaml.safe_load((ROOT/"config/gazebo_robot.yaml").read_text())
    assert state["motion_noise_per_m"] == default["/**/state_estimation"]["ros__parameters"]["motion_noise_per_m"]


def test_camera_delay_keeps_other_overrides(tmp_path):
    layer = tmp_path/'mine.yaml'
    layer.write_text('camera: {pixel_sigma: 2.0}')
    args = SimpleNamespace(sensor_noise_overrides=str(layer),camera_delay=.08)
    path = runner.CourseLaunch.add_camera_delay(SimpleNamespace(workspace=tmp_path),args)
    camera = runner.load_profile(ROOT/'config/sensor_noise.yaml','baseline',path).camera
    assert (camera.pixel_sigma, camera.delivery_delay_s) == (2., .08)


@pytest.mark.parametrize('course,lane_y', [('task1',0.), ('task2',-.2)])
def test_tile_gaps_lie_below_the_tape(tmp_path,course,lane_y):
    stub = SimpleNamespace(course=course,simulation=ROOT,workspace=tmp_path,with_tools=False,tiles=True)
    world = runner.ElementTree.parse(runner.CourseLaunch.world_file(stub,None)).find('./world')
    poses = [[float(v) for v in p.text.split()] for p in world.findall("./model[@name='floor_tile_gaps']/link/visual/pose")]
    assert min(abs(y-(lane_y-.11)) for _,y,*_ in poses) < 1e-6
    tape = float(world.find(f"./model[@name='{course}_tape']/pose").text.split()[2])
    assert all(p[2]+.00005 < tape+.0001-5e-5 for p in poses)  # upper sides


def test_continuity_loss_requires_full_restart():
    stub = SimpleNamespace(continuity_lost=False, clock_rolled_back=False, children={})
    state = SimpleNamespace(name="state_estimation",message="INVALID",
                            values=[SimpleNamespace(key="discontinuities",value="1")])
    runner.CourseLaunch.on_diagnostics(stub,SimpleNamespace(status=[state]))
    assert not stub.estimator_ready
    with pytest.raises(RuntimeError,match="Restart the full course"):
        runner.CourseLaunch.check_children(stub)


def test_reset_ends_session():
    stub = SimpleNamespace(clock=5., clock_rolled_back=False, continuity_lost=False, children={})
    runner.CourseLaunch.on_clock(stub, SimpleNamespace(clock=SimpleNamespace(sec=0,nanosec=0)))
    with pytest.raises(RuntimeError,match="Gazebo time reset"):
        runner.CourseLaunch.check_children(stub)


def test_tools_preserve_physics_and_source(tmp_path):
    stub = SimpleNamespace(course='task2',simulation=ROOT,workspace=tmp_path,with_tools=True)
    path = runner.CourseLaunch.world_file(stub,None)
    assert path.parent == tmp_path
    for file, factor in ((path,0.35),(ROOT/'worlds/task2.sdf',1.)):
        physics = runner.ElementTree.parse(file).find('./world/physics')
        assert float(physics.findtext('real_time_factor'))==factor
        assert float(physics.findtext('max_step_size'))==.001


def test_obstacles_can_be_moved(tmp_path):
    stub = SimpleNamespace(course='task2',simulation=ROOT,workspace=tmp_path,with_tools=False,obstacle_shift=[.5,-1.])
    def boxes(path):
        return [float(m.find('pose').text.split()[0]) for m in runner.ElementTree.parse(path).findall('./world/model')
                if 'obstacle' in m.get('name')]
    assert boxes(runner.CourseLaunch.world_file(stub,None)) == [-.5, 2.]
    assert boxes(ROOT/'worlds/task2.sdf') == [-1., 3.]


@pytest.mark.parametrize("value", [0., 2e-4, -1., float("nan"), float("inf")])
def test_motion_coefficient_override(tmp_path, value):
    args = SimpleNamespace(sensor_noise_profile="nominal", sensor_noise_seed="443",
                           sensor_noise_overrides=None, motion_noise_per_m=value)
    stub = SimpleNamespace(course="task2", simulation=ROOT, workspace=tmp_path)
    if not runner.isfinite(value) or value < 0:
        with pytest.raises(ValueError, match="nonnegative"):
            runner.CourseLaunch.robot_config(stub, args)
    else:
        settings = yaml.safe_load(runner.CourseLaunch.robot_config(stub, args).read_text())
        assert settings["/**/state_estimation"]["ros__parameters"]["motion_noise_per_m"] == value

def test_close_cleans_descendant_after_leader_exit():
    code = ("import subprocess, sys; "
            "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)']); "
            "print(child.pid, flush=True)")
    leader = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE,
                              text=True, start_new_session=True)
    pid = int(leader.stdout.readline())
    leader.wait(timeout=5)
    runtime = SimpleNamespace(children={"test": leader}, destroy_node=lambda: None)
    runner.CourseLaunch.close(runtime)
    status = Path(f"/proc/{pid}/stat")
    deadline = time.monotonic()+2
    while status.exists() and time.monotonic() < deadline:
        try:
            if status.read_text().split(") ")[1][0] == "Z":
                break
        except FileNotFoundError:
            break
        time.sleep(.05)
    else:
        assert not status.exists()
