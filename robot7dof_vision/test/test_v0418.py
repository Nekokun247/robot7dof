"""T25 host regressions. Millimetres for box dimensions, metres for position."""
from pathlib import Path
import runpy
from types import SimpleNamespace

import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.obstacles import Tracker, ObstacleDetector

box = runpy.run_path(str(Path(__file__).with_name("test_v0414.py")))["box"]
mask = np.zeros((64, 64), bool)


def tracker(enabled=True):
    return Tracker(confirm=3, confirm_moving=2, free_s=.2, reassociate=True,
                   robust=True, efficient=True, coherent=True, reliable=enabled)


def sample(x=0., h=60.):
    obj = box(x, (100., 80., h))
    obj.center_cam[2] = .62 + h/2000.
    obj.top_center_cam[2] = .62 + h/1000.
    obj.poly_px = [(20, 20), (40, 20), (40, 40), (20, 40)]
    obj.foot_px = obj.poly_px.copy()
    return obj


def stable(enabled=True):
    tr = tracker(enabled)
    for i in range(10):
        tr.update([sample()], i*.04, mask)
    assert tr._verified(tr.tracks[0])
    return tr


def test_opt_in():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true",
              vision_v0411="true", vision_v0412="true", vision_v0413="true",
              vision_v0414="true", vision_v0415="true", vision_v0416="true")
    with pytest.raises(RuntimeError, match="requires vision_v0417"):
        launch(**kw, vision_v0418="true")
    for on in (False, True):
        nodes = launch(**kw, vision_v0417="true", vision_v0418=str(on).lower())
        for name in ("obstacle_detector", "depth_pipeline", "yolo_detector", "color_enhance"):
            assert any(isinstance(p, dict) and p.get("vision_v0418")
                       for p in nodes[name]["parameters"]) == (on and name in ("obstacle_detector", "depth_pipeline"))


@pytest.mark.parametrize("on", [False, True])
def test_contamination_does_not_renew_visibility(on):
    tr = stable(on)
    near = mask.copy()
    near[:, 0] = True  # overlaps only after dilation
    before = tr.tracks[0]["t_vis"]
    for i in range(10, 15):
        tr.update([sample(h=100.)], i*.04, near)
    t = tr.tracks[0]
    assert (t["t_vis"] == before) == on
    assert t["obs"].size_mm[2] == 60.
    if on:
        assert t["obs"].occluded and t["source"] == "contaminated"
        for i in range(15, 45):
            tr.update([sample(h=100.)], i*.04, near)
        assert t["obs"].size_mm[2] > 95 and t["t_vis"] == before


def test_t24_shape_break_and_recovery():
    tr = stable()
    for i, h in enumerate([102., 328., 33.], 10):
        out = tr.update([sample(.018*(i-9), h)], i*.04, mask)
        assert len(out) == 1 and not out[0][1].is_moving
        assert not tr._verified(tr.tracks[0])
        assert not tr.tracks[0]["v"].any()
    for i in range(13, 45):
        tr.update([sample(.054, 33.)], i*.04, mask)
    assert tr._verified(tr.tracks[0])
    assert abs(tr.tracks[0]["obs"].size_mm[2]-33.) < 4
    assert not tr._shape_break((100, 30, 60), (30, 100, 60))


@pytest.mark.parametrize("empty,covered", [(True, False), (False, False), (True, True)])
def test_two_clear_captures_only(empty, covered):
    tr = stable()
    occ = np.full_like(mask, covered)
    def floor(sl):
        return np.full_like(mask[sl], empty)
    assert tr.update([], .40, occ, floor)
    assert tr.update([], .40, occ, floor)
    assert bool(tr.update([], .44, occ, floor)) == (covered or not empty)


def test_motion_then_hidden():
    tr = tracker()
    for i in range(12):
        out = tr.update([sample(i*.014)], i*.04, mask)
    assert len(out) == 1 and out[0][1].is_moving
    assert out[0][1].vel_cam[0] > .2
    tr.occluded_fraction = lambda *a, **kw: 1.
    for i in range(12, 25):
        o = tr.update([], i*.04, ~mask)[0][1]
        if i >= 16:
            assert o.occluded and not o.is_moving and not o.vel_cam.any()
    assert tr.tracks[0]["t_vis"] == pytest.approx(.44)


def test_no_bridge_over_observed_floor_or_exclusion():
    det = object.__new__(ObstacleDetector)
    depth = np.full((40, 40), 900, np.uint16)
    depth[:, 12:14] = 1000
    det.bg = SimpleNamespace(depth=np.full_like(depth, 1000))
    det.base_valid = np.ones_like(depth, bool)
    det._roi = (0, 40, 0, 40)
    det._roi_pad = 8
    det._bg_thresh_roi = np.full_like(depth, 980)
    det._thresh_key = (20, 0)
    det.p = SimpleNamespace(open_px=1, close_px=5, min_height_mm=20, k_sigma=0)
    exclude = np.zeros_like(depth, bool)
    exclude[:, 26] = True
    det.reliable = False
    assert det._candidate_mask_roi(depth, exclude).all()
    det.reliable = True
    result = det._candidate_mask_roi(depth, exclude)
    assert not result[:, [12, 13, 26]].any() and result[:, 20].all()


@pytest.mark.parametrize("enabled,age,expected", [(True, .018, 1), (False, .018, 2),
                                                   (True, .034, 3)])
def test_mild_ingress_requires_fast_health(enabled, age, expected):
    b = DepthBudget(*([True]*10), reliable=enabled)
    for i in range(40):
        t = 10 + i/30
        b.observe(t, t, True, .006)
        b.published(.018, t+.01)
    assert b.ingress(t+.03, age)
    assert b.burst == expected
    b.report_obstacle(2, t+.03)
    b.ingress(t+.04, .018)
    assert b.burst >= 2
    b.overwritten()
    b.ingress(t+.045, .018)
    assert b.burst == 3


def test_missing_projection_does_not_clear_early():
    tr = stable()
    tr.tracks[0]["obs"].foot_px = None
    for i in range(10, 14):
        assert tr.update([], i*.04, mask, lambda sl: ~mask[sl])


def test_stationary_edge_growth_does_not_launch_track():
    tr = tracker()
    for i in range(25):
        o = box(size=(100.+4*i, 80., 60.), edge=True)
        out = tr.update([o], i*.04, mask)
        assert not any(item.is_moving for _, item in out)
    assert out[0][1].size_mm[0] > 170.


def test_hidden_motion_does_not_turn_into_static_lease():
    tr = tracker()
    for i in range(12):
        tr.update([sample(i*.014)], i*.04, mask)
    tr.occluded_fraction = lambda *a, **kw: 1.
    for i in range(12, 155):
        out = tr.update([], i*.04, ~mask)
        if i == 35:
            assert out and out[0][1].occluded
    assert not out
    # Genuine verified stationary obstacles retain the full static lease.
    tr = stable()
    assert tr.update([], 8., ~mask, lambda sl: mask[sl])


def test_mild_pressure_without_recent_healthy_window():
    b = DepthBudget(*([True]*10), reliable=True)
    b.last_output = 2.
    b.ingress(2.02, .017)
    assert b.burst == 2
    b.clean_fast_window = True
    b.burst = 0
    b.ingress(2.06, .017)
    assert b.burst == 2


def test_evidence_matches_capture_and_separates_hold():
    import json
    tr = stable()
    out = tr.update([], .4, mask)
    data = json.loads(json.dumps(tr.evidence([], out, .4), allow_nan=False))
    assert not data["raw"] and data["published_ids"] == [out[0][0]]
    assert data["tracks"][0]["source"] == "miss"
    assert data["tracks"][0]["visible_age_s"] == .04
    assert data["tracks"][0]["box"] == out[0][1].to_dict()


def test_contamination_cannot_keep_stale_proof_forever():
    tr = stable()
    tr.occ_hold_s = .3
    tr.resid_frac = 1.  # isolate the hold path from residual prefiltering
    near = mask.copy()
    near[:, 18:20] = True
    for i in range(10, 24):
        raw = sample(h=100.)
        raw.poly_px = raw.foot_px = [(18, 20), (40, 20), (40, 40), (18, 40)]
        tr.update([raw], i*.04, near)
    assert tr.tracks and not tr._verified(tr.tracks[0])
    assert tr.tracks[0]["t_vis"] == pytest.approx(.36)
