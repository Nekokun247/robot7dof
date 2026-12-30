"""MoveIt ngừng phát /monitored_planning_scene (đã gặp 27/12/2026): vật cản mới vẫn phải tới được phần kiểm va chạm trong vài trăm ms."""
import threading
import time
import types

import pytest

geom = pytest.importorskip("robot7dof_bridge.geom")
motion_exec = pytest.importorskip("robot7dof_bridge.motion_exec")


def mirror(age_load, age_msg):
    m = object.__new__(geom.SceneMirror)
    m.dirty, m.t_load, m.t_msg = False, time.time() - age_load, time.time() - age_msg
    return m


def test_copy_is_reread_often_only_while_the_topic_is_silent():
    assert not mirror(0.3, 0.1).stale()
    assert mirror(0.3, 5.0).stale() and not mirror(0.1, 5.0).stale()
    assert mirror(2.1, 0.1).stale()


def test_change_found_by_polling_also_refreshes_the_collision_copy(monkeypatch):
    monkeypatch.setattr(motion_exec, "MONITOR_IDLE_S", 0.0)
    x = object.__new__(motion_exec.MotionExec)
    x._mirror, x.scene_evt = mirror(0.05, 9.0), threading.Event()
    sigs = iter([("a",), ("a", "b")])
    x._sig_of = lambda sc: next(sigs)
    x._ask_sig = lambda: types.SimpleNamespace(done=lambda: True, result=lambda: types.SimpleNamespace(scene=None))
    now = time.time()
    w = types.SimpleNamespace(dynamic=False, t_change=-1e9, t_sig=0.0, sig=None, sig_fut=None, t0=now - 5.0)
    x._detect_change(w)                                    # hỏi
    x._detect_change(w)                                    # nhận trả lời
    assert not x._mirror.dirty
    w.t_sig = now - 0.15                                   # đường bình thường 0.5 s mới hỏi lại; topic im thì 0.1 s
    x._detect_change(w)
    x._detect_change(w)
    assert x._mirror.dirty and w.t_change >= now
