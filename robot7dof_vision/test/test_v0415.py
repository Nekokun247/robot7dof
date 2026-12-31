"""T22 opt-in, overload recovery, evidence and acceptance checks."""
import json
from pathlib import Path
import runpy

import cv2
import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.obstacles import Tracker
from robot7dof_vision.preprocess import BandedDepthFilter
from robot7dof_vision.target_evidence import TargetEvidence
from robot7dof_vision.vision_benchmark import MinuteWindows, Stream, integration_checks

box = runpy.run_path(str(Path(__file__).with_name("test_v0414.py")))["box"]


def test_chain():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true",
              vision_v0411="true", vision_v0412="true", vision_v0413="true")
    with pytest.raises(RuntimeError, match="vision_v0414"):
        launch(**kw, vision_v0415="true")
    for enabled in (False, True):
        nodes = launch(**kw, vision_v0414="true", vision_v0415=str(enabled).lower())
        for name in ("depth_pipeline", "obstacle_detector", "yolo_detector", "color_enhance"):
            assert any(isinstance(p, dict) and p.get("vision_v0415") for p in nodes[name]["parameters"]) == enabled


@pytest.mark.parametrize("protect", [False, True])
def test_recovery(protect):
    b = DepthBudget(True, True, True, True, True, True, True, protect)
    b.observe(1., 10., True, .005)
    b.published(.020, 1.01)
    assert not b.yield_hd(1.02, 0)
    b.stalled()
    assert b.yield_hd(1.03, 0) == protect
    assert not b.yield_hd(1.22, 0)
    for i in range(1, 24):
        now = 1.22 + i / 30
        b.observe(now, 10.22 + i / 30, True, .005)
        b.published(.02, now)
    assert b.rate(15, now) == 14


@pytest.mark.parametrize("bands", [1, 2, 3])
@pytest.mark.parametrize("native", [False, True])
def test_serial_history(bands, native):
    rng = np.random.default_rng(394)
    a, b = (BandedDepthFilter(bands=bands) for _ in range(2))
    a.direct_mm = b.direct_mm = True
    if native:
        spatial = pytest.importorskip("robot7dof_vision._spatial")
        for lane in (a, b):
            lane.spatial = spatial
            lane.native_select = spatial.temporal
            lane.candidate_filter = spatial.fill_candidates
    for i in range(6):
        frame = rng.integers(620, 660, (80, 121), dtype=np.uint16)
        frame[::7, ::3] = 0
        m = {}
        np.testing.assert_array_equal(a.apply_mm(frame), b.apply_mm(frame, metrics=m, serial=bool(i % 2)))
        assert a.last_stats == b.last_stats
        assert m["band_serial"] == i % 2 and m["band_join_ms"] >= 0
        for j in range(bands):
            assert m[f"band{j}_ms"] >= 0 and m[f"band{j}_dispatch_ms"] >= 0


def test_depth_burst(tmp_path, monkeypatch):
    counts = []
    writer = TargetEvidence(tmp_path, counts.append, burst=True)
    now = [1.]
    from robot7dof_vision import target_evidence
    from types import SimpleNamespace
    monkeypatch.setattr(target_evidence, "time", SimpleNamespace(monotonic=lambda: now[0]))
    d = np.array([[0, 65535], [560, 1700]], np.uint16)
    img = np.zeros((2, 2, 3), np.uint8)
    for i in range(6):
        now[0] += .06
        writer.capture(i, i, img, [], [28, 28, 92], depth=d)
    d.fill(0)
    writer.close()
    assert counts == ["evidence_saved"] * 4
    files = list(writer.root.glob("*.json"))
    assert len(files) == 4
    for path in files:
        record = json.loads(path.read_text())
        depth = cv2.imread(str(writer.root / record["depth_mm"]), cv2.IMREAD_UNCHANGED)
        assert depth.dtype == np.uint16 and depth.tolist() == [[0, 65535], [560, 1700]]


@pytest.mark.parametrize("gap", [True, False])
def test_shape_change(gap):
    t = Tracker(confirm=2, hold=6, hold_s=.5, reassociate=True, robust=True)
    for i in range(5):
        out = t.update([box()], i/30)
    old = out[0][0]
    if gap:
        t.update([], 5/30)
    for i in range(5 + int(gap), 9):
        tall = box(size=(260., 160., 260.))
        tall.center_cam[2] += .1
        tall.top_center_cam[2] += .1
        result = dict(t.update([tall], i/30))
        assert t.shape_conflicts and result[old].size_mm[2] == 60
    assert len(result) == 2
    assert dict(t.update([box()], 9/30))[old].size_mm[2] == 60


def test_edge_velocity():
    velocities = []
    for enabled in (False, True):
        t = Tracker(confirm=2, reassociate=True, robust=enabled)
        for i in range(21):
            out = t.update([box(.026 if i == 20 else 0., edge=True)], i/30)
        assert len(out) == 1 and t.edge_updates == int(enabled)
        tr = t.tracks[0]
        assert tr["p00"] * tr["p11"] >= tr["p01"] ** 2
        velocities.append(tr["v"][0])
        for i in range(1, 12):
            out = t.update([box(.026 - i*.01, edge=True)], (20+i)/30)
        assert len(out) == 1 and t.tracks[0]["v"][0] < -.2
    assert 0 < velocities[1] < velocities[0]


def test_minutes_and_terminal_gap():
    w = MinuteWindows(1)
    w.obstacle(59.9, 110)
    w.obstacle(60.01, 10)
    w.target(60., 0)
    w.system(60., {"cpu_pct": 43., "benchmark_rss_mib": 102.})
    a, b = w.finish(60.3)
    assert a["intervals_over_200ms"] == 1  # initial silence
    assert b["intervals_over_200ms"] == 2
    assert b["obstacle_peak_ms"] == pytest.approx(300)
    assert b["target_count_errors"] == 1 and b["cpu_pct"] == 43
    assert b["benchmark_rss_mib"] == 102
    assert w.finish(60.3) == [a, b]


def test_stationary_spike():
    s = Stream()
    s.event(.05, {"receive_age_ms": 165})
    s.event(.162, {"receive_age_ms": 10})
    checks = integration_checks({"/obstacles/json": s}, .2, .2, expect_yolo=False,
                                expect_obstacles=True, camera_only=True)["checks"]
    assert not checks["obstacle_peak_age_ms"]["passed"]
    assert checks["obstacle_peak_age_ms"]["value"] == pytest.approx(277)


def test_invalid_evidence(tmp_path):
    sample = runpy.run_path(str(Path(__file__).with_name("test_v0413.py")))["sample"]
    counts = []
    writer = TargetEvidence(tmp_path, counts.append, burst=True)
    item = sample(conf=float("nan"), size_mm=(28., 28., np.inf), poly_px=[[1., 2.]])
    writer.capture(1., None, np.zeros((8, 8, 3), np.uint8), [item], (28., 28., 92.))
    writer.close()
    assert counts == ["evidence_saved"]
    record = json.loads(next(writer.root.glob("*.json")).read_text())
    candidate, = record["candidates"]
    assert candidate["rejected"] == "invalid" and candidate["conf"] is None
    assert candidate["size_mm"][2] is None and "depth_mm" not in record
