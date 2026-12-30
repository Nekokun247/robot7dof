"""T19 regression cases independent of ROS and a camera."""
from pathlib import Path
import runpy

import pytest

from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.frame_schedule import FramePairer
from robot7dof_vision.vision_benchmark import Stream, integration_checks
from robot7dof_vision.vision_diagnostics import PeakTrace, SceneEvidence


def test_chain():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true")
    with pytest.raises(RuntimeError, match="vision_v0411"):
        launch(**kw, vision_v0412="true")
    kw.update(vision_v0411="true")
    assert "pair_grace_s" not in launch(**kw)["yolo_detector"]["parameters"][-1]
    nodes = launch(**kw, vision_v0412="true")
    for n in ("depth_pipeline", "yolo_detector", "obstacle_detector"):
        assert any(isinstance(p, dict) and p.get("vision_v0412") for p in nodes[n]["parameters"])
    assert nodes["yolo_detector"]["parameters"][-1]["pair_grace_s"] == .08


def budget():
    b = DepthBudget(True, True, True, True, True, rapid=True)
    b.observe(1., 10., True, .008)
    return b


@pytest.mark.parametrize("trigger", ["overwritten", "stalled", "overrun"])
def test_immediate_and_staged(trigger):
    b = budget()
    getattr(b, trigger)()
    assert b.rate(15, 1.) == 4 and b.rate(3, 1.) == 3
    assert b.pressure(1.2) == 3
    for i in range(1, 16):
        now = 1 + i/30
        b.observe(now, 10 + i/30, True, .01)
        b.published(.02, now)
        assert b.rate(15, now) == (4, 8, 12, 14)[i//5]
    assert b.rate(15, 2.1) == 4


def test_recovery_requires_uninterrupted_fast_output():
    b = budget()
    b.published(.060, 1.)
    assert b.rate(15, 1.) == 8
    for i in range(4):
        b.published(.02, 1.03+i*.03)
    b.published(.02, 1.25)
    assert b.rate(15, 1.25) == 4
    b.headroom = True
    assert b.rate(15, 1.25) == 4
    b.observe(1.9, 11., True, .01)
    assert b.rate(15, 1.9) == 4


def test_late_color_and_skew_guard():
    now = 1.
    f = FramePairer(clock=lambda: now, grace_s=.08, preferred_dt_s=.02, deadline_wait=True)
    f.add_depth(10., "d")
    f.add_color(9.94, "old")
    now += .04
    assert f.next(.12, 0) is None
    now += .02
    f.add_color(10.005, "new")
    assert f.next(.12, 0) == ("new", "d")
    f.add_depth(10.15, "d2")
    now += .081
    assert f.next(.12, 0) is None


def test_peak_matches_gate_and_final_silence():
    t, s = PeakTrace(), Stream()
    t.stage(.1, "/depth_filter_fast", {"filter_ms": 999})
    t.stage(.95, "/depth_filter_fast", {"filter_ms": 72.1})
    for elapsed, ns in ((.1, 10000000), (.4, 20000000), (.8, 112849406), (1.03873997, 50000000)):
        t.update(elapsed, ns/1e6)
        s.frame(elapsed, int(elapsed*1e9), int(elapsed*1e9)+ns, {})
    result = t.finish(1.1)
    peak = integration_checks({"/obstacles/json": s}, 1.1, 1.1, expect_yolo=False,
                              expect_obstacles=True, camera_only=True,
                              dynamic=True)["checks"]["obstacle_peak_age_ms"]
    # Second interval exceeds the T18 example, and must win.
    assert result["worst"]["peak_ms"] == pytest.approx(420)
    assert peak["value"] == pytest.approx(result["worst"]["peak_ms"])
    assert result["intervals_over_200ms"] == 3
    assert result["worst"]["preceding_500ms_max"] == {}
    t = PeakTrace()
    t.update(.01, 15)
    t.stage(.1, "/depth_filter_fast", {"queue_ms": 16})
    result = t.finish(.3)["worst"]
    assert result["peak_ms"] == pytest.approx(305)
    assert result["preceding_500ms_max"]["/depth_filter_fast"]["queue_ms"] == 16


def test_expected_count_is_opt_in_and_includes_holds():
    s, e = Stream(), SceneEvidence()
    o = dict(stable=True, graspable=True, ok=True)
    for i, items in enumerate(([o], [o, o], [o, dict(o, observed=False)])):
        s.event(i, dict(objects=len(items), **e.target_frame(items, i)))
    assert e.multiple == 2 and e.ambiguous == 1
    kwargs = dict(expect_yolo=True, expect_obstacles=False, camera_only=True)
    def checks(n):
        return integration_checks({"/targets/json": s}, 3., 3., expected_targets=n, **kwargs)["checks"]
    key = "exact_target_count_fraction"
    assert key not in checks(None)
    assert checks(1)[key]["value"] == pytest.approx(1/3)
    assert not checks(1)[key]["passed"]


def test_possible_split_requires_persistent_parent():
    e = SceneEvidence()
    a = dict(id=1, poly_px=[[0, 0], [9, 0], [9, 9]])
    b = dict(a, id=2)
    e.obstacles([a], 1., 0.)
    e.obstacles([a, b], 1.04, .04)
    e.obstacles([a, b], 1.08, .08)
    e.obstacles([a, b, dict(a, id=3)], 2., 1.)
    assert e.splits == 1


def test_hd_reads_stall_before_next_fast_callback():
    b = budget()
    b.published(.02, 1.)
    assert b.rate(15, 1.03) == 14
    assert b.rate(15, 1.08) == 4
    b.stalled()
    assert b.rate(15) == 4


def test_silence_measured_at_peak_even_after_recovery():
    t = PeakTrace()
    t.stage(.03, "/depth_filter_fast", {"filter_ms": 3})
    t.stage(.06, "/depth_filter_fast", {"filter_ms": 5})
    t.update(.1, 112.849406)
    t.update(.33873997, 20)
    t.stage(.35, "/depth_filter_fast", {"filter_ms": 8})
    report = t.finish(.36)
    assert report == t.finish(.36)
    assert report["worst"]["peak_ms"] == pytest.approx(351.589376)
    assert report["last_stage_silence_ms"]["/depth_filter_fast"] == pytest.approx(278.73997)
    assert report["worst"]["preceding_500ms_max"]["/depth_filter_fast"]["callback_gap_ms"] == 30
