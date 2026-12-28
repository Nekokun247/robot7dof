"""Vật vừa hiện ra chắn đường: khung ảnh đầu chưa có vận tốc. Robot phải dừng và chờ đo vận tốc, không kết luận ngay là vật đứng yên."""
import time
import types

import numpy as np
import pytest

from robot7dof_bridge.dyn_obstacles import NEW_S, DynObstacle, ObstacleStore

motion_exec = pytest.importorskip("robot7dof_bridge.motion_exec")


def obs(moving, oid="1"):
    v = np.array([0.0, 0.1, 0.0]) if moving else np.zeros(3)
    return DynObstacle(oid, np.zeros(3), np.full(3, 0.05), 0.0, v, 0.01, 0.0, moving, "moving" if moving else "static")


def test_just_seen_follows_each_object():
    s = ObstacleStore(0.5, True)
    s.update([obs(False)], 10.0)
    assert s.just_seen(10.1) and not s.snapshot()[0]
    s.update([obs(False)], 10.01 + NEW_S)
    assert not s.just_seen(10.01 + NEW_S)
    s.update([obs(False), obs(False, "2")], 11.0)
    assert s.just_seen(11.1)
    s.update([], 11.2)
    assert not s.just_seen(11.2)


def runner(moves_after, use_scale=True):
    t0 = time.time()
    on = types.SimpleNamespace(use_scale=use_scale, scale_stop_ms=100, just_seen=lambda: time.time() - t0 < 0.15,
                               has_moving=lambda: moves_after is not None and time.time() - t0 > moves_after)
    x = object.__new__(motion_exec.MotionExec)
    x.online, x.scales = on, []
    x._stop_ms = lambda w: 100
    x._traj_scale = lambda r, ramp=None: x.scales.append(r)
    return x


def test_new_object_that_moves_is_evaded_after_stopping():
    x = runner(0.05)
    assert x._moving_or_wait(None) and x.scales == [0]


def test_new_object_that_stays_is_static():
    x = runner(None)
    assert not x._moving_or_wait(None) and x.scales == [0]


def test_old_firmware_without_scale_does_not_wait():
    x = runner(0.05, use_scale=False)
    assert not x._moving_or_wait(None) and x.scales == []
