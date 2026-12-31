"""T23 regression tests. No ROS installation or camera needed."""
import json
from collections import Counter
from pathlib import Path
import runpy
from threading import Lock
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget, obstacle_pressure
from robot7dof_vision.obstacles import Tracker, _keep_main_parts, _clean_repair_pairs, _resolve_conflicts
from robot7dof_vision.preprocess import BandedDepthFilter
from robot7dof_vision.perf_probe import PerfProbe
from robot7dof_vision.vision_benchmark import MinuteWindows, integration_checks

box = runpy.run_path(str(Path(__file__).with_name("test_v0414.py")))["box"]

def test_chain():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true",
              vision_v0411="true", vision_v0412="true", vision_v0413="true", vision_v0414="true")
    with pytest.raises(RuntimeError, match="vision_v0415"):
        launch(**kw, vision_v0416="true")
    for enabled in (False, True):
        nodes = launch(**kw, vision_v0415="true", vision_v0416=str(enabled).lower())
        for name in ("depth_pipeline", "obstacle_detector", "yolo_detector", "color_enhance"):
            assert any(isinstance(p, dict) and p.get("vision_v0416") for p in nodes[name]["parameters"]) == enabled

def budget(enabled=True):
    return DepthBudget(True, True, True, True, True, True, True, True, enabled)

def test_feedback_is_bounded_and_retains_probe():
    b = budget()
    b.observe(1., 10., True, .005)
    b.published(.020, 1.01)
    assert not b.defer_hd_registration(1.02)
    b.report_obstacle(3, 1.03)
    b.report_obstacle(2, 1.04)
    assert b.pressure(1.04) == 3
    assert b.rate(15, 1.04) == 4
    assert b.defer_hd_registration(1.05)
    for i in range(1, 8):
        t = 1.01 + i*.03
        b.observe(t, 10.+i*.03, True, .005)
        b.published(.020, t)
    assert not b.defer_hd_registration(1.25)
    assert b.pressure(1.25) == 0
    b = budget(False)
    b.report_obstacle(3, 1.0)
    assert b.obstacle_until == 0
    assert not b.defer_hd_registration(1.0)

@pytest.mark.parametrize("age,compute,expected",[(.089,.032,0),(.09,0,2),(.15,0,3),(0,.033,2),(0,.06,3)])
def test_feedback_thresholds(age, compute, expected):
    assert obstacle_pressure(age, compute) == expected

def test_serial_budget():
    b = budget()
    for p in (2,3):
        assert b.serial_filter(True,p,11.)
        assert not b.serial_filter(True,p,13.)
        assert not b.serial_filter(True,p,None)
    assert not b.serial_filter(True,1,1.)
    assert b.serial_filter(False,2,31.)
    assert not b.serial_filter(False,2,33.)
    assert b.serial_filter(False,3,None)
    assert not budget(False).serial_filter(True,3,1.)

@pytest.mark.parametrize("native",[False,True])
def test_filter_equivalence_and_measurement(native, monkeypatch):
    rng = np.random.default_rng(416)
    a,b = [BandedDepthFilter(bands=2) for _ in range(2)]
    a.direct_mm = b.direct_mm = True
    b.measure_work = True
    from robot7dof_vision import scheduler_probe
    calls=[]
    monkeypatch.setattr(scheduler_probe,"_runqueue_ns",lambda: calls.append(1) or len(calls))
    if native:
        spatial = pytest.importorskip("robot7dof_vision._spatial")
        for lane in (a,b):
            lane.spatial = spatial
            lane.native_select = spatial.temporal
            lane.candidate_filter = spatial.fill_candidates
    for i in range(12):
        f = rng.integers(620,700,(81,121),dtype=np.uint16)
        f[::7,::3] = 0
        m = {}
        before=len(calls)
        np.testing.assert_array_equal(a.apply_mm(f),b.apply_mm(f,metrics=m,serial=i%2==0,runqueue=i%4==0))
        assert a.last_stats==b.last_stats
        assert len(calls)-before==(4 if i%4==0 else 0)
        assert m["band_schedstat_sample"]==int(i%4==0)
        assert m["band_work_cpu_ms"]==pytest.approx(b.last_work_ms)
        assert m["band0_probe_ms"]>=0
    b.reset()
    assert b.last_work_ms is None

def test_components_bit_exact():
    rng = np.random.default_rng(23)
    for i in range(100):
        m = np.zeros((99,135),np.uint8)
        h = rng.uniform(20,100,m.shape).astype(np.float32)
        for _ in range(9):
            x,y=rng.integers([0,0],[135,99])
            w,l=rng.integers(1,30,size=2)
            m[y:y+l,x:x+w]=1
        a,na = _keep_main_parts(m,int(m.sum()),h)
        b,nb = _keep_main_parts(m,int(m.sum()),h,compact=True)
        assert na==nb
        np.testing.assert_array_equal(a,b)
    m = np.zeros((40,40),np.uint8)
    m[0:20,0:20]=1
    m[30:36,30:38]=1
    h=np.zeros(m.shape,np.float32)
    h[30:36,30:38]=15
    b,_=_keep_main_parts(m,int(m.sum()),h,compact=True)
    np.testing.assert_array_equal(m,b)

def test_clean_repairs_protect_dirty_matches():
    tracks=[{"obs":box()} for _ in range(3)]
    tracks[2]["obs"].occluded=True
    pairs=[(.01,0,0),(.02,0,1),(.011,1,0),(.030,1,2),(.005,2,2),(.001,0,2)]
    matched={0:0,2:2}
    used={0,2}
    clean=_clean_repair_pairs(pairs,matched,tracks,{2},[0,0,.5],.02)
    assert _resolve_conflicts(clean,matched,used,.045)==1
    assert matched=={0:1,1:0,2:2} and used=={0,1,2}

def test_edge_shape_and_real_motion():
    vs=[]
    for efficient in (False,True):
        t=Tracker(confirm=2,reassociate=True,robust=True,efficient=efficient)
        for i in range(20):
            t.update([box(edge=True)],i/30)
        out=t.update([box(.026,size=(140.,80.,60.),edge=True)],20/30)
        assert len(out)==1
        tr=t.tracks[0]
        vs.append(tr["v"][0])
        assert tr["p00"]*tr["p11"]>=tr["p01"]**2
        assert t.edge_shape_updates==int(efficient)
        for i in range(1,12):
            t.update([box(.026-i*.01,size=(140.,80.,60.),edge=True)],(20+i)/30)
        assert t.tracks[0]["v"][0]<-.2
    assert 0<vs[1]<vs[0]

def test_projected_occlusion_parity(monkeypatch):
    from robot7dof_vision import obstacles
    K=np.array([[480.,0,160.],[0,480.,90.],[0,0,1.]])
    a,b=[Tracker(K=K,D=np.zeros(5),efficient=e,local_dilation=True) for e in (False,True)]
    old=obstacles._project_box_px
    calls=[]
    monkeypatch.setattr(obstacles,"_project_box_px",lambda *args: calls.append(1) or old(*args))
    mask=np.zeros((180,320),bool)
    mask[::3,:20]=True
    for x in (.0,.18,-.20):
        o=box(x)
        ker=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(9,9))
        for top in (False,True):
            for dilation in (None,ker):
                assert a.occluded_fraction(o,mask,top_only=top,dilate=dilation)==b.occluded_fraction(o,mask,top_only=top,dilate=dilation)
    counts=[]
    for tr in (a,b):
        calls.clear()
        tr.update([box()],1.,occlusion=mask)
        counts.append(len(calls))
    assert counts[1]<counts[0] and b._projection_cache is None

def test_compact_probe_keeps_heartbeat():
    p=PerfProbe.__new__(PerfProbe)
    data=[]
    p.pub=SimpleNamespace(get_subscription_count=lambda:1,publish=lambda msg:data.append(json.loads(msg.data)))
    p.msg=lambda **kw:SimpleNamespace(**kw)
    p.node=SimpleNamespace(get_fully_qualified_name=lambda:"/test")
    p.lock=Lock();p.seq=0;p.session="x";p.counts=Counter();p.metadata={"vision_v0416":True}
    p.compact_frames=True;p.ingress=None
    p._emit({"kind":"frame","metrics":{"x":1}})
    p.heartbeat()
    assert "metadata" not in data[0] and data[1]["metadata"]==p.metadata
    assert [d["seq"] for d in data]==[1,2]

def test_minute_gate_catches_late_rate_drop():
    w=MinuteWindows(1)
    for minute in range(5):
        for i in range((11 if minute==4 else 14)*60):
            w.target(minute*60+i/(11 if minute==4 else 14),1)
        for i in range(26*60):
            w.obstacle(minute*60+i/26,12)
    checks=integration_checks({},300,300,expect_yolo=True,expect_obstacles=True,camera_only=False,minute_windows=w.finish(300))["checks"]
    assert checks["full_minute_count"]["passed"]
    assert checks["min_minute_obstacle_hz"]["passed"]
    assert not checks["min_minute_target_hz"]["passed"]
    short=MinuteWindows(1,span=10)
    short.target(11,1)
    assert [r["target_hz"] for r in short.finish(20)]==[0,.1]
