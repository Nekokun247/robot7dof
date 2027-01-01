"""T27 regression tests with deterministic clocks and camera coordinates."""
from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.obstacles import Tracker

here = Path(__file__).parent
previous = runpy.run_path(str(here / "test_v0419.py"))
clipped, mask = previous["clipped"], previous["mask"]
scene_wait = previous["scene_wait"]


def test_profile():
    launch = runpy.run_path(str(here / "test_v046.py"))["LaunchTests"]().launch
    kw = {f"vision_v04{i}": "true" for i in range(9, 19)}
    kw["dynamic_obstacles"] = "true"
    with pytest.raises(RuntimeError, match="requires vision_v0419"):
        launch(**kw, vision_v0420="true")
    for on in (False, True):
        nodes = launch(**kw, vision_v0419="true", vision_v0420=str(on).lower())
        for name in ("depth_pipeline", "obstacle_detector", "yolo_detector", "color_enhance"):
            assert any(isinstance(p, dict) and p.get("vision_v0420")
                       for p in nodes[name]["parameters"]) == (on and name in ("depth_pipeline", "obstacle_detector"))


def budget(on=True):
    b = DepthBudget(*([True]*12), guarded=on)
    b.last = b.last_output = 1.
    return b


@pytest.mark.parametrize("on", [False, True])
def test_pressure_and_lease(on):
    b = budget(on)
    b.last = 1.04
    assert b.rate(15, 1.046) == (8 if on else 4)
    assert b.rate(15, 1.068) == 4
    b.report_obstacle(3, 1.05)
    assert b.rate(15, 1.06) == 4
    b.overwritten()
    assert b.burst == 3


@pytest.mark.parametrize("interval,age,expected", [(.033,.02,2),(.005,.02,3),(.033,.035,3)])
def test_regular_recovery(interval, age, expected):
    b = budget()
    b.stalled()
    for i in range(1,4):
        b.published(age,1.+interval*i)
    assert b.burst == expected
    b.overrun()
    assert b.burst == 3 and b.healthy_intervals == 0


def test_serial_requires_dispatch_evidence():
    for on in (False,True):
        m = budget(on).fast_mode
        for _ in range(2):
            m.observe(False,5.,6.)
        assert m.choose(3,0.) == (not on)
        for _ in range(3):
            m.observe(False,5.,10.)
        assert m.choose(3,0.)
        assert not m.choose(3,11.)


def tracker(on=True):
    return Tracker(confirm=3, confirm_moving=2, default_dt=1/30, reassociate=True,
                   robust=True, efficient=True, coherent=True, reliable=True,
                   recovery=True, guarded=on)


def run(xs,on=True):
    tr = tracker(on)
    speeds = []
    for i,x in enumerate(xs):
        tr.update([] if x is None else [clipped(x)], i/30, mask)
        t = tr.tracks[0]
        assert t["p00"]*t["p11"] >= t["p01"]**2 - 1e-12
        speeds.append(t["v"][0])
    return tr,np.array(speeds)


def test_edge_stop_after_gap():
    ordinary = [.024*i for i in range(12)] + [None,None,.265]
    for on in (True, False):
        tr, _ = run(ordinary, on)
        assert len(tr.tracks) == 1 and tr.tracks[0]["source"] == "measured"
    xs = [.026*i for i in range(12)] + [None,None,.287]
    tr,v = run(xs)
    assert len(tr.tracks) == 1 and tr.tracks[0]["source"] == "reacquired"
    assert v[-1] == 0.
    assert len(run(xs,False)[0].tracks) == 2


def test_edge_bound_and_reversal():
    xs = [.004*i for i in range(12)] + [.015,.053,.057,.061,.065,.069]
    tr,v = run(xs)
    assert max(abs(np.diff(v))) <= .27 + 1e-8
    assert len(tr.tracks)==1 and v[-1]==pytest.approx(.12,abs=.04)
    tr,v = run([.015*i for i in range(12)]+[.165-.015*i for i in range(1,10)])
    assert len(tr.tracks)==1 and v[11]>.35 and v[-1]<-.35


@pytest.mark.parametrize("seconds,ready,error", [(0.,False,ValueError),(1.,False,TimeoutError),(1.,True,None)])
def test_strict_startup(scene_wait,seconds,ready,error):
    server = Mock()
    server.declare_parameter.side_effect = lambda k,d: SimpleNamespace(
        value=seconds if k=="unity_scene_wait_s" else True)
    client = server.create_client.return_value
    client.wait_for_service.return_value = ready
    if error:
        with pytest.raises(error):
            scene_wait(server)
    else:
        scene_wait(server)
    if seconds:
        server.destroy_client.assert_called_once_with(client)
    else:
        server.create_client.assert_not_called()


def test_edge_shrink_needs_current_support():
    tr = tracker()
    lengths = []
    for i,length in enumerate([140.]*10 + [106.,106.,140.] + [106.]*15):
        o = clipped(0.)
        o.size_mm = (length,80.,60.)
        tr.update([o],i/30,mask)
        lengths.append(tr.tracks[0]["obs"].size_mm[0])
    assert lengths[12] >= lengths[11]
    assert abs(lengths[-1]-106.) < 3.


def test_orthogonal_collapse_does_not_confirm_translation():
    for on in (True,False):
        tr = tracker(on)
        for i in range(14):
            o = clipped(.018*max(0,i-11))
            o.size_mm = (300., 80. if i<13 else 55., 60.)
            tr.update([o],i/30,mask)
        assert len(tr.tracks)==1
        assert tr.edge_coherent_updates == int(not on)


def test_severe_lease_survives_fast_recovery():
    b = budget()
    b.report_obstacle(3, 1.)
    b.stalled()
    for i in range(1,4):
        b.published(.015,1.+i/30)
    assert b.rate(15.,1.105)==4 and b.burst==3


def test_missing_mask_does_not_restore_stop():
    tr,_ = run([.026*i for i in range(12)]+[None,None])
    tr.update([clipped(.287)],14/30,None)
    assert all(t.get('source') != 'reacquired' for t in tr.tracks)
