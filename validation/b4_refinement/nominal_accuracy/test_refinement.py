import csv

import numpy as np
import pytest

from mct443s_navigation.core.inertial import Imu

from investigate import BASE, archive
from replay import CandidateBuffer, replay
from scenes import SMOOTH, duration, profile, reference


@pytest.mark.parametrize(("rule","expected"),[("left",.0102),("right",.0108),("trap",.010475)])
def test_nonuniform_quadrature_uses_clipped_brackets(rule, expected):
    buffer = CandidateBuffer(rule)
    for t in (0.,.01):
        buffer.add(Imu(t,2.+10*t,np.zeros(3),.01))
    assert buffer.interval(.005,.01) is not None
    assert buffer.interval(.005,.015) is None
    buffer.add(Imu(.025,2.25,np.zeros(3),.01))
    assert buffer.interval(.005,.010)[0] == pytest.approx(
        {"left":.010, "right":.0105, "trap":.010375}[rule])
    assert buffer.interval(.007,.012)[0] == pytest.approx(expected)


def test_smooth_reference_convergence():
    for name in SMOOTH:
        times = np.linspace(0.,duration(name),401)
        coarse = reference(name,step=.001)(times)[0]
        fine = reference(name,step=.00025)(times)[0]
        np.testing.assert_allclose(coarse,fine,atol=1e-6)
        v,w = profile(name,np.arange(0.,12.,.001))
        assert np.max(np.abs(np.diff(v)))/.001 < .8
        assert np.max(np.abs(np.diff(w)))/.001 < 1.0


@pytest.mark.parametrize(("name","seed"),[("two_changes",901),("figure8",903)])
def test_archived_failure_reproduces(name, seed):
    with (BASE/"held_out.csv").open() as stream:
        expected = next(r for r in csv.DictReader(stream)
                        if r["method"]=="M2" and r["trajectory"]==name and int(r["seed"])==seed)
    stats,*_ = replay(archive(name,seed),reference(name))
    assert stats["position_mm"] == pytest.approx(float(expected["position_rmse_mm"]),abs=1e-10)
    assert stats["near_max_deg"] == pytest.approx(float(expected["r100_heading_max_deg"]),abs=1e-10)
    assert stats["near_max_deg"] > .5
