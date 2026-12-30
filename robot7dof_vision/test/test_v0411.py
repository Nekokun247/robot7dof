"""T18 profile, timing and read-only tracker diagnostics."""
from pathlib import Path
import runpy

import pytest

from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.frame_schedule import InferencePacer, CaptureRateGate
from robot7dof_vision.vision_benchmark import capture_duration, integration_checks
from robot7dof_vision.vision_diagnostics import Tracks


def test_profile_dependency_and_rollback():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true")
    with pytest.raises(RuntimeError, match="vision_v0410"):
        launch(**kw, vision_v0411="true")
    for enabled in (False, True):
        nodes = launch(**kw, vision_v0410="true", **({"vision_v0411": "true"} if enabled else {}))
        for name in ("depth_pipeline", "obstacle_detector", "yolo_detector"):
            assert any(isinstance(p, dict) and p.get("vision_v0411") for p in nodes[name]["parameters"]) == enabled


@pytest.mark.parametrize("event", ["overrun", "overwritten"])
def test_fast_relief(event):
    budget = DepthBudget(True, True, True, True, fast_priority=True)
    assert budget.rate(15, 0.) == 4
    budget.observe(1., 100., True, .02)
    assert budget.rate(0, 1.) == 14
    getattr(budget, event)()
    assert budget.rate(15, 1.24) == 12
    assert budget.rate(7, 1.24) == 7
    assert budget.rate(15, 1.25) == 14
    budget.level, budget.headroom = 2, True
    assert budget.rate(15, 1.24) == 8
    assert budget.rate(15, 1.51) == 4


def test_rate_phase():
    for enabled, hz in [(True, 14), (False, 15)]:
        gate = CaptureRateGate(adaptive=True)
        b = DepthBudget(True, True, True, True, fast_priority=enabled)
        admitted = []
        for i in range(900):
            t = 1. + i/30
            b.observe(t, t, True, .01)
            b.published(.03)
            if gate.check(t, t, b.rate(15, t)) is None:
                admitted.append(i)
        assert abs(len(admitted) - 30*hz) <= 1
        assert min(y-x for x, y in zip(admitted, admitted[1:])) >= 2


def test_pacing_reclaims_only_bounded_jitter():
    p = InferencePacer()
    assert p.remaining(1., 15) == 0.
    p.started(1., 15, True)
    p.started(1.08, 15, True)
    assert p.remaining(1.08, 15) == pytest.approx(2/15 - .08)
    p.started(3., 15, True)
    assert p.remaining(3., 15) >= .05 - 1e-10
    assert p.remaining(3., 10) == pytest.approx(.1)
    assert p.remaining(3., 0) == 0
    p.started(4., 15, False)
    assert p.remaining(4., 15) == pytest.approx(1/15)


def test_short_ids_exclude_edges_motion_and_occlusion():
    t = Tracks()
    t.observe([dict(id=1)], 1.)
    t.observe([dict(id=1), dict(id=2), dict(id=2), dict(id=3, occluded=True),
               dict(id=4, is_moving=True), dict(id=5)], 1.03)
    t.observe([dict(id=5)], 1.06)
    s = t.summary()
    assert s["short_static_examples"] == [2] and s["short_static_samples"] == 1


def test_duration_deadline():
    begin = 8000.3
    end = begin + 300.
    assert end - begin < 300.
    assert capture_duration(begin, end, 300.) == 300.
    assert capture_duration(begin, end - .001, 300.) < 300.
    assert capture_duration(begin, begin - 1, 300.) == 0.
    checks = integration_checks({}, 300., end, expect_yolo=False, expect_obstacles=False,
                                camera_only=False, interrupted=True)["checks"]
    assert checks["duration_s"]["passed"] and not checks["interrupted"]["passed"]


def test_early_warning_is_not_an_overrun():
    b = DepthBudget(True, True, True, True, fast_priority=True)
    b.observe(1., 1., True, .01)
    assert not b.queued(1/60)
    assert b.queued(.0369)
    assert b.rate(15, 1.1) == 12 and not b.late
    b.observe(1.2, 1.2, True, .02)
    assert b.queued(.020)
    assert b.rate(15, 1.4) == 12 and b.level == 0
    assert b.rate(15, 1.46) == 14
    assert not DepthBudget(True, True, True, True).queued(.0369)
