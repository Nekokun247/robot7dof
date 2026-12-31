"""T21 opt-in profile, latency, geometry and identity invariants."""
from itertools import product
from pathlib import Path
import runpy

import numpy as np
import pytest

from robot7dof_vision import scheduler_probe
from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.obstacles import Obstacle, Tracker, distinct_boxes, _resolve_conflicts
from robot7dof_vision.vision_diagnostics import PeakTrace


def test_launch_chain():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true",
              vision_v0411="true", vision_v0412="true")
    with pytest.raises(RuntimeError, match="vision_v0413"):
        launch(**kw, vision_v0414="true")
    kw.update(vision_v0413="true")
    for enabled in (False, True):
        nodes = launch(**kw, vision_v0414=str(enabled).lower())
        for name in ("depth_pipeline", "obstacle_detector", "yolo_detector", "color_enhance"):
            assert any(isinstance(p, dict) and p.get("vision_v0414") for p in nodes[name]["parameters"]) == enabled
        assert nodes["yolo_detector"]["parameters"][-1]["pair_grace_s"] == .08


def budget(early=True):
    b = DepthBudget(True, True, True, True, True, True, early)
    b.observe(1., 10., True, .006)
    b.published(.018, 1.01)
    assert not b.yield_hd(1.02, .001)
    return b


def test_t20_delayed_hd_and_rollback():
    for enabled in (True, False):
        b = budget(enabled)
        assert b.ingress(1.058, .017539) == enabled
        assert b.yield_hd(1.082, .013417) == enabled
        assert b.rate(15, 1.083) == 4  # long Fast silence
        b.observe(1.21, 10.2, True, .005)
        assert not b.yield_hd(1.22, .024)


@pytest.mark.parametrize("event", ["queue", "aged", "gap"])
def test_early_pressure_and_recovery(event):
    b = budget()
    if event == "aged":
        assert b.ingress(1.034, .019)
    now = 1.06 if event == "gap" else 1.038
    assert b.yield_hd(now, .011 if event == "queue" else 0.)
    assert b.rate(15, now) <= 8
    for i in range(1, 22):
        t = now + i / 30.
        b.observe(t, 10. + i / 30., True, .006)
        b.published(.02, t)
    assert b.rate(15, t) == 14 and b.rate(6, t) == 6


def test_normal_30hz_and_low_input():
    b = budget()
    for i in range(1, 301):
        t = 1. + i / 30
        assert not b.ingress(t, .007)
        b.observe(t, 10. + i / 30, True, .007)
        b.published(.015, t + .01)
        assert not b.yield_hd(t + .011, .001)
    assert not b.yield_hd(t + .3, .025)


def test_conflict_one_to_one():
    matches, used = {0: 0}, {0}
    assert _resolve_conflicts([(.01, 0, 0), (.012, 1, 0), (.02, 0, 1)], matches, used, .045) == 1
    assert matches == {1: 0, 0: 1} and used == {0, 1}
    assert not _resolve_conflicts([(.01, 0, 1), (.01, 1, 0), (.05, 1, 1)], matches, used, .045)


def box(x=0., size=(100., 80., 60.), edge=False, yaw=0.):
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    center = np.array([x, 0., .65])
    return Obstacle(center, center + R[:, 2]*size[2]/2000, size, yaw, R, 80, edge, None)


def test_merge_then_split_and_reconfirmation():
    tr = Tracker(confirm=2, hold=1, hold_s=.1, reassociate=True)
    for i in range(2):
        first = tr.update([box(-.08), box(.08)], i*.05)
    for i in range(2, 7):
        merged = tr.update([box(size=(270., 80., 60.))], i*.05)
    assert len(merged) == 1
    assert len(tr.update([box(.08), box(-.078)], .35)) <= 1
    split = dict(tr.update([box(.08), box(-.078)], .4))
    assert tr.restored == 2
    for oid, old in first:
        assert abs(split[oid].center_cam[0] - old.center_cam[0]) < .003
    assert split[first[0][0]].center_cam[0] == pytest.approx(-.078)


@pytest.mark.parametrize("mode", ["ambiguous", "expired", "clock", "different", "edge"])
def test_no_id_resurrection(mode):
    tr = Tracker(confirm=1, hold=0, hold_s=0, reassociate=True)
    initial = tr.update([box(), box(.006)] if mode == "ambiguous" else [box()], 5.)
    tr.update([], 5.05)
    item = box(.018 if mode == "different" else .003, edge=mode == "edge")
    after = tr.update([item], {"expired": 6.3, "clock": 1.}.get(mode, 5.1))
    assert after[0][0] not in dict(initial)


def test_conservative_edge_union():
    parent, child = box(edge=True), box(.039, (42, 36, 42), True, .16)
    states = [dict(id=1, miss=0, moving=False), dict(id=2, miss=2, moving=False)]
    items = [(1, parent), (2, child)]
    def apply():
        return distinct_boxes(items, states, lambda key: None, np.eye(3), np.zeros(5), compact=True)
    (_, merged), = apply()
    for old in [parent, child]:
        for signs in product([-1, 1], repeat=3):
            point = old.center_cam + old.R_cam @ (np.asarray(old.size_mm)*signs)/2000
            assert np.all(abs(merged.R_cam.T @ (point-merged.center_cam))*2000 <= np.asarray(merged.size_mm)+1e-8)
    payload = merged.to_dict()
    assert np.prod(payload["size_mm"]) <= 1.2 * np.prod(parent.size_mm)
    for old in (parent, child):
        vertices = old.center_cam + (np.array(list(product([-1, 1], repeat=3))) * old.size_mm) @ old.R_cam.T / 2000
        assert np.all(abs((vertices - payload["center_cam_m"]) @ payload["R_cam"]) * 2000 <= payload["size_mm"])
    assert parent.size_mm == (100., 80., 60.)
    for obj, key in [(parent, "occluded"), (child, "is_moving"), (child, "touches_edge")]:
        setattr(obj, key, not getattr(obj, key))
        assert len(apply()) == 2
        setattr(obj, key, not getattr(obj, key))
    states[1]["miss"] = 0
    assert len(apply()) == 2
    states[1]["miss"] = 1
    child.center_cam[0] = .049
    assert len(apply()) == 2


def test_probe_no_schedstat_and_peak(monkeypatch):
    assert scheduler_probe.finish(scheduler_probe.start(False), "x") == {}
    monkeypatch.setattr(scheduler_probe, "_runqueue_ns", lambda: None)
    values = scheduler_probe.finish(scheduler_probe.start(True), "x")
    assert set(values) == {"x_cpu_ms", "x_offcpu_ms"}
    seq = iter([100, 1200100])
    monkeypatch.setattr(scheduler_probe, "_runqueue_ns", lambda: next(seq))
    m = scheduler_probe.finish(scheduler_probe.start(True), "filter_worker")
    trace = PeakTrace()
    trace.stage(.1, "/depth_filter_fast", m)
    trace.update(.2, 150.)
    result = trace.finish(.36)
    assert result["worst"]["peak_ms"] == pytest.approx(310)
    top = result["worst"]["preceding_500ms_max"]["/depth_filter_fast"]
    assert top["filter_worker_runqueue_ms"] == pytest.approx(1.2)


@pytest.mark.parametrize("mode", ["gap", "miss", "competitor", "previous_motion"])
def test_no_restore_on_uncertain_history(mode):
    tr = Tracker(confirm=2, hold=1, hold_s=.05, reassociate=True)
    tr.update([box()], 0.)
    initial = tr.update([box()], .05)
    if mode == "previous_motion":
        tr.tracks[0]["was_moving"] = True
    tr.update([], .10)
    t = .65 if mode == "gap" else .15
    tr.update([], t)
    tr.update([box()], t+.05)
    if mode == "miss":
        tr.update([], t+.075)
    items = [box(), box(.005)] if mode == "competitor" else [box()]
    out = tr.update(items, t+.1)
    assert out and out[0][0] != initial[0][0] and not tr.restored
