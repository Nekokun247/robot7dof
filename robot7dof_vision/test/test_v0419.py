"""T26 regression tests, camera coordinates (m), capture times (s)."""
from pathlib import Path
import runpy
from types import SimpleNamespace as NS
import sys
from unittest.mock import Mock

import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget, FastSerialPolicy
from robot7dof_vision.obstacles import Tracker

here = Path(__file__).parent
fixtures = runpy.run_path(str(here / "test_v0418.py"))
sample, mask = fixtures["sample"], fixtures["mask"]


def test_profile():
    launch = runpy.run_path(str(here / "test_v046.py"))["LaunchTests"]().launch
    kw = {f"vision_v04{i}": "true" for i in range(9, 18)}
    kw["dynamic_obstacles"] = "true"
    with pytest.raises(RuntimeError, match="requires vision_v0418"):
        launch(**kw, vision_v0419="true")
    for on in (False, True):
        nodes = launch(**kw, vision_v0418="true", vision_v0419=str(on).lower())
        for k in ("depth_pipeline", "obstacle_detector", "color_enhance", "yolo_detector"):
            enabled = any(isinstance(p, dict) and p.get("vision_v0419") for p in nodes[k]["parameters"])
            assert enabled == (on and k in ("depth_pipeline", "obstacle_detector"))


@pytest.mark.parametrize("on", [True, False])
def test_transient_pressure(on):
    b = DepthBudget(*([True]*11), recovery=on)
    b.last = 1.04
    b.last_output = 1.
    assert b.pressure(1.044) == 0
    assert b.pressure(1.046) == (3 if on else 0)
    assert b.rate(15, 1.046) == (4 if on else 14)
    assert b.pressure(1.068) == 3
    assert b.burst == 0
    b.last_output = 1.069
    assert b.pressure(1.07) == 0
    b.report_obstacle(3, 1.07)
    assert b.pressure(1.08) == 3


def test_trial_and_drop():
    mode = FastSerialPolicy(True)
    for _ in range(2):
        assert not mode.choose(1, 0)
        mode.observe(False, 5., 6.)
    assert not mode.choose(2, 0)
    assert mode.choose(3, 0)
    mode.dropped()
    assert not mode.choose(3, 0) and not mode.cooldown
    mode.observe(True, 6., 24.)
    for i in range(30):
        mode.dropped()
        assert mode.cooldown == 30-i
        assert not mode.choose(3, 0)
        mode.observe(False, 5., 6.)
    for _ in range(2):
        mode.observe(False, 5., 6.)
    assert mode.choose(3, 0)
    assert not mode.choose(3, 11)
    mode.reset()
    assert not mode.choose(3, 0)


@pytest.mark.parametrize("cpu,wall", [(9., 9.), (5., 17.), (None, 6.), (float("nan"), 6.)])
def test_no_trial(cpu, wall):
    mode = FastSerialPolicy(True)
    for _ in range(2):
        mode.observe(False, cpu, wall)
    assert not mode.choose(3, 0)


def moving(on=True):
    tr = Tracker(confirm=3, confirm_moving=2, reassociate=True, robust=True,
                 efficient=True, coherent=True, reliable=True, recovery=on)
    for i in range(12):
        tr.update([sample(.022*i)], .04*i, mask)
    assert tr.tracks[0]["moving"]
    tr.update([], .48, mask)
    return tr


def test_reversal():
    old = moving(False)
    old.update([sample(.215)], .52, mask)
    assert len(old.tracks) == 2
    tr = moving()
    oid = tr.tracks[0]["id"]
    out = tr.update([sample(.215)], .52, mask)
    assert len(tr.tracks) == len(out) == 1
    assert out[0][0] == oid and tr.tracks[0]["source"] == "reacquired"
    assert not out[0][1].is_moving and not np.any(out[0][1].vel_cam)
    assert not tr._verified(tr.tracks[0])
    for i in range(1, 9):
        out = tr.update([sample(.215-i*.015)], .52+.04*i, mask)
    assert out[0][0] == oid and out[0][1].vel_cam[0] < -.2


@pytest.mark.parametrize("case", ["multiple", "shape", "edge", "clear", "mask", "late", "competing", "old_mask", "unverified_capture"])
def test_recovery_exclusions(case):
    tr = moving()
    raw = [sample(.215)]
    if case == "multiple":
        raw.append(sample(.216))
    elif case == "shape":
        raw = [sample(.215, 120.)]
    elif case == "edge":
        raw[0].touches_edge = True
    elif case == "clear":
        tr.tracks[0]["clear_count"] = 1
    elif case == "old_mask":
        tr.occluded_fraction = lambda o, *args, **kw: .04 if o is tr.tracks[0]["obs"] else 0.
    elif case == "unverified_capture":
        tr.tracks[0]["t_vis"] -= .04
    elif case == "competing":
        from copy import deepcopy
        tr.tracks.append(deepcopy(tr.tracks[0]))
        tr.tracks[-1]["id"] = 99
    tr.update(raw, .61 if case == "late" else .52, None if case == "mask" else mask)
    assert all(t.get("source") != "reacquired" for t in tr.tracks)


@pytest.fixture
def scene_wait(monkeypatch):
    endpoint = here.parents[1] / "robot7dof_bridge/robot7dof_bridge/unity_endpoint.py"
    monkeypatch.setitem(sys.modules, "rclpy", NS(ok=lambda: True))
    monkeypatch.setitem(sys.modules, "rclpy.executors", NS(ExternalShutdownException=Exception,
                                                          MultiThreadedExecutor=object))
    monkeypatch.setitem(sys.modules, "moveit_msgs.srv", NS(GetPlanningScene=object))
    return runpy.run_path(str(endpoint))["SafeTcpServer"].wait_for_scene


@pytest.mark.parametrize("timeout,ready", [(0., False), (1., True), (1., False), (-1., False)])
def test_scene_barrier(scene_wait, timeout, ready):
    # Exercise the real endpoint method without requiring an installed ROS graph.
    server = Mock()
    server.declare_parameter.return_value.value = timeout
    client = server.create_client.return_value
    client.wait_for_service.return_value = ready
    if timeout < 0:
        with pytest.raises(ValueError):
            scene_wait(server)
    else:
        scene_wait(server)
    if timeout <= 0:
        server.create_client.assert_not_called()
    else:
        client.wait_for_service.assert_called_once_with(timeout_sec=timeout)
        server.destroy_client.assert_called_once_with(client)
        assert server.logwarn.called == (not ready)


def test_cadence_recovers_without_second_gate():
    from robot7dof_vision.frame_schedule import CaptureRateGate
    budget = DepthBudget(*([True]*11), recovery=True)
    gate = CaptureRateGate(adaptive=True)
    admitted = []
    for i in range(900):
        now = 1. + i/30
        budget.last = now
        budget.last_output = now - (.05 if i < 300 else .02)
        hz = budget.rate(15., now)
        if gate.check(now, now, hz, max_wait_s=.25) is None:
            assert not budget.defer_hd_registration(now)
            assert not budget.yield_hd(now, .02)
            admitted.append(now)
        assert gate.check(now, now, hz, max_wait_s=.25) == "duplicate_skip"
    assert max(np.diff(admitted)) <= .25 + 1/30 + 1e-9
    # The phase gate admits up to 15% of a period early. Include
    # the frame on the 10s boundary in its nominal cycle.
    assert sum(t < 11 - .15/4 for t in admitted) == 40
    assert sum(t >= 12 for t in admitted) >= 19*14-1


def test_reacquisition_does_not_override_regular_match():
    tr = moving()
    tr.update([sample(.215), sample(.284)], .52, mask)
    assert tr.tracks[0]["source"] == "measured"
    assert tr.tracks[0]["p_raw"][0] == pytest.approx(.284)


def test_scene_cleanup_after_interruption(scene_wait):
    server = Mock()
    server.declare_parameter.return_value.value = 1.
    client = server.create_client.return_value
    client.wait_for_service.side_effect = KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt):
        scene_wait(server)
    server.destroy_client.assert_called_once_with(client)


def clipped(x):
    o = sample(x)
    o.touches_edge = True
    return o


def edge_run(xs, enabled=True):
    tracker = Tracker(confirm=3, confirm_moving=2, reassociate=True, robust=True,
                      efficient=True, coherent=True, reliable=True, recovery=enabled)
    velocities = []
    for i, x in enumerate(xs):
        tracker.update([clipped(x)] if x is not None else [], i/30, mask)
        assert len(tracker.tracks) == 1
        tr = tracker.tracks[0]
        assert tr["p00"]*tr["p11"] >= tr["p01"]**2 - 1e-12
        velocities.append(tr["v"][0])
    return tracker, np.array(velocities)


def test_clipped_centroid_return():
    # Synthetic 30 Hz trajectory with a jump similar to T25-B ID 37.
    xs = [.004*i for i in range(12)] + [.015, .053, .057, .061, .065, .069]
    _, before = edge_run(xs, False)
    _, after = edge_run(xs)
    assert max(abs(np.diff(before))) > 1.
    assert max(abs(np.diff(after))) < .5
    assert after[-1] == pytest.approx(.12, abs=.03)


def test_clipped_true_reversal():
    xs = [.015*i for i in range(12)] + [.165-.015*i for i in range(1, 10)]
    tr, v = edge_run(xs)
    assert v[11] > .35 and v[-1] < -.35
    assert tr.tracks[0]["moving"]


def test_clipped_reassociation():
    tr, v = edge_run([.022*i for i in range(12)] + [None, .215])
    assert tr.tracks[0]["source"] == "reacquired" and v[-1] == 0.
