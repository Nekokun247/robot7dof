"""T24: deterministic host regression, no camera or ROS clock required."""
import json
from pathlib import Path
import random
import runpy
from types import SimpleNamespace

import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget, FastSerialPolicy, ObstacleWorkBudget
from robot7dof_vision.frame_schedule import CaptureRateGate
from robot7dof_vision.capture_guard import CaptureGuard
from robot7dof_vision.obstacles import Tracker, _edge_extent_evidence
from robot7dof_vision.vision_diagnostics import PeakTrace, write_peak_episodes

box = runpy.run_path(str(Path(__file__).with_name("test_v0414.py")))["box"]


def test_launch_opt_in_and_rollback():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true",
              vision_v0411="true", vision_v0412="true", vision_v0413="true",
              vision_v0414="true", vision_v0415="true")
    with pytest.raises(RuntimeError, match="vision_v0416"):
        launch(**kw, vision_v0417="true")
    for enabled in (False, True):
        nodes = launch(**kw, vision_v0416="true", vision_v0417=str(enabled).lower())
        for name in ("depth_pipeline", "obstacle_detector", "yolo_detector", "color_enhance"):
            assert any(isinstance(p, dict) and p.get("vision_v0417") for p in nodes[name]["parameters"]) == enabled


def simulate(unified, levels, requested=15):
    b = DepthBudget(True, True, True, True, True, True, True, True, True, unified)
    gate = CaptureRateGate(adaptive=True)
    outputs = []
    for i, level in enumerate(levels):
        now = 1 + i/30.
        # Controlled pressure transitions: advancing captures, no ingress stall.
        b.last = b.last_output = now
        b.level, b.burst = level, 0
        rate = b.rate(requested, now)
        if gate.check(100+now, now, rate, max_wait_s=.25 if unified else None):
            continue
        if b.defer_hd_registration(now) or b.yield_hd(now+.012, .012 if i%3==0 else .001):
            continue
        outputs.append(now)
    return outputs


def test_unified_cadence_under_pressure_transitions():
    rng = random.Random(23)
    levels = [rng.choices([0,1,2,3], weights=[6,1,2,1])[0] for _ in range(3000)]
    for i in range(80, 200):
        levels[i] = 3
    before, after = simulate(False, levels), simulate(True, levels)
    gap = lambda a: max(np.diff(a))
    assert gap(before) > .33
    assert gap(after) <= .25+1/30+1e-9
    assert len(after)>len(before)
    for level, expected in ((0,14), (2,8), (3,4)):
        result = simulate(True,[level]*3000)
        assert abs(len(result)/100-expected)<=.05
    result = simulate(True,[3]*3000,requested=2)
    assert abs(len(result)/100-2)<=.05


def test_cadence_never_bypasses_duplicate_backward_or_freshness():
    gate = CaptureRateGate(adaptive=True)
    guard = CaptureGuard(.15,.22)
    assert gate.check(10., 1., 4, max_wait_s=.25) is None
    assert gate.check(10., 2., 4, max_wait_s=.25) == "duplicate_skip"
    assert gate.check(9.9, 2.1, 4, max_wait_s=.25) == "backward_skip"
    assert not guard.accepts(10., 10.3)
    # A new ROS epoch follows the prior gate contract.
    assert gate.check(1., 3., 4, max_wait_s=.25) is None
    # Inject a delayed phase to exercise the bounded branch.
    gate.due = 3.
    assert gate.check(1.3, 3.3, 4, max_wait_s=.25) is None
    assert gate.forced and gate.due == pytest.approx(1.55)


def test_fast_serial_trial_rejects_long_offcpu_and_recovers():
    p = FastSerialPolicy()
    for _ in range(8):
        p.observe(False, 10, 50)
        assert not p.choose(3, 1)
    for _ in range(3):
        p.observe(False, 10, 16)
    assert p.choose(2, 1)
    p.observe(True, 10, 16)
    assert p.choose(3, 1)
    p.observe(True, 9, 32)
    for _ in range(29):
        p.observe(False, 10, 16)
        assert not p.choose(3, 1)
    for _ in range(3):
        p.observe(False, 10, 16)
    assert p.choose(3, 1)
    assert not p.choose(3, 11)
    assert not p.choose(0, 0)
    p.reset()
    assert not p.choose(3, 0)


def test_obstacle_budget_is_bounded_and_never_extends_contract():
    b = ObstacleWorkBudget()
    assert b.accepts(.12,.2)
    assert not b.accepts(.18,.2)
    assert b.accepts(.16,.2,tail=True)
    b.observe(.3,.2)
    assert b.reserve() == pytest.approx(.07)
    assert b.reserve(True) == pytest.approx(.045)
    assert not b.accepts(.14,.2)
    for _ in range(30):
        b.observe(.01,.005)
    assert b.reserve() == pytest.approx(.03)
    assert b.reserve(True) == pytest.approx(.02)
    for invalid in (None,float("nan"),float("inf"),-.01,.201):
        assert not b.accepts(invalid,.2)
    assert not b.accepts(.05,.06)


def test_directional_extent_and_rotation():
    raw = box(.02,size=(140.,80.,60.),edge=True)
    old = box(edge=True)
    assert _edge_extent_evidence(raw,old.R_cam,old.size_mm,np.array([.02,0,0])) == pytest.approx((.02,.02))
    assert _edge_extent_evidence(raw,old.R_cam,old.size_mm,np.array([0,.02,0])) == pytest.approx((.02,0))
    rotated = box(.02,edge=True,yaw=.4)
    assert _edge_extent_evidence(rotated,old.R_cam,old.size_mm,np.array([.02,0,0])) is None


def test_tracker_clipping_and_translation_covariance():
    t = Tracker(confirm=2,reassociate=True,robust=True,efficient=True,coherent=True)
    for i in range(20):
        t.update([box(edge=True)],i/30)
    t.update([box(.02,size=(140.,80.,60.),edge=True)],20/30)
    assert t.edge_shape_updates == 1
    v = t.tracks[0]["v"][0]
    identity = t.tracks[0]["id"]
    assert v>0
    for i in range(1,10):
        t.update([box(.02+i*.015,size=(140.,80.,60.),edge=True)],(20+i)/30)
        tr=t.tracks[0]
        assert tr["p00"]*tr["p11"]>=tr["p01"]**2-1e-12
        assert len(t.tracks)==1 and tr["id"]==identity
        assert np.all(np.isfinite(tr["v"]))
    assert t.tracks[0]["v"][0]>.25
    assert t.edge_coherent_updates == 1
    for i in range(1,10):
        t.update([box(.155-i*.015,size=(140.,80.,60.),edge=True)],(29+i)/30)
    assert t.tracks[0]["v"][0]<-.25
    for i in range(1,12):
        t.update([box(.02,size=(140.,80.,60.),edge=True)],(38+i)/30)
    assert abs(t.tracks[0]["v"][0])<.05


def test_peak_episodes_match_capture_and_late_telemetry(tmp_path):
    t=PeakTrace()
    t.update(.1,80,1000000000)
    t.update(.3,160,1033000000)
    t.update(.4,10,1066000000)
    report=t.finish(.7)
    assert report["intervals_over_200ms"] == 3
    assert t.finish(.7)==report
    events=tmp_path/"events.jsonl"
    rows=[]
    for elapsed,name,stamp in ((.09,"/depth_filter_fast",1000000256),
                               (.31,"/depth_filter_fast",1033000000),
                               (.32,"/obstacle_detector",1033000000),
                               (.41,"/obstacle_detector",1066000000)):
        rows.append(dict(elapsed_s=elapsed, source=name, data=dict(kind="frame",
            capture_ns=stamp,metrics={"total_ms":10},counts={"output":1})))
    rows.append(dict(elapsed_s=.45,source="/depth_filter",data=dict(kind="decision",
        reason="rate_skip",capture_ns=1100000000,metrics={"hd_admitted_hz":4})))
    events.write_text("".join(json.dumps(r)+"\n" for r in rows))
    out=tmp_path/"episodes.jsonl"
    assert write_peak_episodes(events,out,t.violations)==3
    a,b,c=[json.loads(line) for line in out.read_text().splitlines()]
    assert len(a["capture_chains"]["previous"])==1
    assert len(a["capture_chains"]["next"])==2
    assert b["missing_capture_stages"]["next"]==["/depth_filter_fast"]
    assert c["next_capture_ns"] is None
    assert any(r.get("reason")=="rate_skip" for r in c["context"])


def test_obstacle_node_budget_no_tracker_or_empty_publish(monkeypatch):
    """Actual node methods with fake ROS message/clock; not a ROS integration test."""
    from importlib.util import module_from_spec, spec_from_file_location
    from unittest.mock import MagicMock, patch
    from collections import deque
    import sys

    names = ("rclpy", "rclpy.duration", "rclpy.node", "rclpy.qos", "rclpy.time",
             "geometry_msgs.msg", "sensor_msgs.msg", "std_msgs.msg", "visualization_msgs.msg")
    modules = {n: MagicMock() for n in names}
    modules["rclpy.node"].Node = object
    modules["std_msgs.msg"].String = SimpleNamespace
    spec = spec_from_file_location("robot7dof_vision._test_obstacle_v0417",
                                  Path(__file__).parents[1]/"robot7dof_vision"/"obstacle_detector.py")
    mod=module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(mod)
    cls=mod.ObstacleDetectorNode

    clock = [100.18]
    node = SimpleNamespace(v0417=True, v0416=True, v0415=True, v0414=False,
        v0413=False,v0412=False,v0411=False,failed=False,_work_budget=ObstacleWorkBudget(),
        capture_max_age_s=.2, rate_hz=30., _rate_gate=CaptureRateGate(),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(clock[0]*1e9))),
        perf=MagicMock(), notify_pressure=MagicMock(), _use_msg_stamp=True,
        det=MagicMock(), tracker=MagicMock(), publish=MagicMock(),
        exclude_robot_mask=lambda *a:None, exclude_targets_mask=lambda *a:None,
        pub_robot_mask=MagicMock(), pub_mask=MagicMock(), track_bg=False,
        _robot_complete=True,times=deque())
    node.pub_robot_mask.get_subscription_count.return_value=0
    node.pub_mask.get_subscription_count.return_value=0
    node._deadline_admit=lambda h,**kw:cls._deadline_admit(node,h,**kw)
    monkeypatch.setattr(mod,"depth16_view",lambda msg:np.ones((2,2),np.uint16))
    msg=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=100,nanosec=0)),width=2,height=2)
    cls.on_depth(node,msg)
    node.det.detect.assert_not_called()
    node.tracker.update.assert_not_called()
    node.publish.assert_not_called()
    assert node.perf.decision.call_args.args[1]=="obstacle_input_budget_skip"
    # Next capture admits detection but its tail expires before tracker mutation.
    msg.header.stamp.nanosec=33333333
    clock[0]=100.10
    def late_detect(*args,**kwargs):
        clock[0]=100.22
        return []
    node.det.detect.side_effect=late_detect
    cls.on_depth(node,msg)
    node.det.detect.assert_called_once()
    node.tracker.update.assert_not_called()
    node.publish.assert_not_called()
    assert node.perf.decision.call_args.args[1]=="obstacle_track_budget_skip"
    # Final guard remains authoritative independently of admission estimate.
    node.lookup_world_T=lambda frame:None
    node.predict_s=.15;node._robot_polys=[];node.k=2
    node.pub_json=MagicMock();node.pub_mk=MagicMock()
    node.pub_mk.get_subscription_count.return_value=0
    node._pub_mk_ids=set();node._pub_vel_ids=set()
    msg.header.frame_id="camera"
    clock[0]=100.24
    assert not cls.publish(node,msg.header,[])
    node.pub_json.publish.assert_not_called()
    clock[0]=100.12
    assert cls.publish(node,msg.header,[])
    assert json.loads(node.pub_json.publish.call_args.args[0].data)["stamp"]==pytest.approx(100.033333333)


def test_long_outage_preserves_both_capture_chains(tmp_path):
    t=PeakTrace()
    t.update(.1,30,1000000000)
    t.update(10.2,20,2000000000)
    t.finish(10.3)
    rows=[dict(elapsed_s=.09,source="/depth_filter_fast",data=dict(kind="frame",capture_ns=1000000000))]
    for i in range(700):
        rows.append(dict(elapsed_s=.2+i*.014,source="/color_enhance",
                         data=dict(kind="frame",capture_ns=3000000000+i)))
    rows.append(dict(elapsed_s=10.22,source="/obstacle_detector",
                     data=dict(kind="frame",capture_ns=2000000000)))
    events=tmp_path/"events.jsonl"; out=tmp_path/"peak.jsonl"
    events.write_text("".join(json.dumps(r)+"\n" for r in rows))
    assert write_peak_episodes(events,out,t.violations)==1
    e=json.loads(out.read_text())
    assert e["context_truncated"]
    assert e["capture_chains"]["previous"][0]["node"]=="/depth_filter_fast"
    assert e["capture_chains"]["next"][0]["node"]=="/obstacle_detector"


def test_hd_node_admission_path_preserves_freshness(monkeypatch):
    from importlib.util import module_from_spec, spec_from_file_location
    from unittest.mock import MagicMock, patch
    from threading import Condition
    import sys
    names=("rclpy","rclpy.node","rclpy.qos","rcl_interfaces.msg","sensor_msgs.msg","std_msgs.msg")
    modules={n:MagicMock() for n in names}
    modules["rclpy.node"].Node=object
    spec=spec_from_file_location("robot7dof_vision._test_depth_v0417",
                                 Path(__file__).parents[1]/"robot7dof_vision"/"depth_filter.py")
    mod=module_from_spec(spec)
    with patch.dict(sys.modules,modules):
        spec.loader.exec_module(mod)
    cls=mod.DepthFilterNode
    b=DepthBudget(True,True,True,True,True,True,True,True,True,True)
    clock=[100.01]; mono=[1.]
    guard=CaptureGuard(.15,.22)
    node=SimpleNamespace(budget=b,k=1,guard=guard,max_hz=15.,_rate_gate=CaptureRateGate(adaptive=True),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=round(clock[0]*1e9))),
        perf=MagicMock(), pub=MagicMock(), pub_aligned=None, skip_idle=False,
        register=False,color_info=None,warned=True,cv=Condition(),slot=None)
    node.perf.enabled.return_value=False
    node.pub.get_subscription_count.return_value=1
    node.perf.admit.side_effect=lambda g,h:g.accepts(h.stamp.sec+h.stamp.nanosec*1e-9,clock[0])
    node._accept_capture=lambda h,**kw:cls._accept_capture(node,h,**kw)
    node._decision=lambda h,r:cls._decision(node,h,r)
    monkeypatch.setattr(mod.time,"monotonic",lambda:mono[0])
    msg=SimpleNamespace(header=SimpleNamespace(frame_id="depth",stamp=SimpleNamespace(sec=100,nanosec=0)),
                        width=2,height=2,step=4,encoding="16UC1",is_bigendian=False,data=np.ones((2,2),np.uint16).tobytes())
    b.last=b.last_output=mono[0]; b.level=3
    cls._on_depth(node,msg)
    assert node.slot is not None
    assert node.slot[1].stamp.nanosec==0
    node.slot=None
    mono[0]=1.3; clock[0]=100.31
    b.last=b.last_output=mono[0]
    # Older or duplicate capture is expired: even a recovery opportunity cannot admit it.
    cls._on_depth(node,msg)
    assert node.slot is None
    assert node.perf.decision.call_args.args[1]=="stale_input_skip"
    msg.header.stamp.nanosec=300000000
    cls._on_depth(node,msg)
    assert node.slot is not None
    assert node.slot[1].stamp.nanosec==300000000
