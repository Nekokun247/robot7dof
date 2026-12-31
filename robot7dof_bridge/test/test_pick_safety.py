"""Kiểm thử phần an toàn của pick_place (không cần MoveIt): bóng mờ vật gắp và chặn khi thị giác không tươi.

Chạy: python3 -m pytest -q test/test_pick_safety.py
"""
import time

import pytest

from robot7dof_bridge.pick_safety import Fail, VisionGate, ghost_overlap_frac

TGT = ((300.0, 100.0), (30.0, 30.0), 0.0)        # hộp 30 x 30 mm tại (300, 100)


def frac(oc, osz, oyaw=0.0):
    return ghost_overlap_frac(oc, osz, oyaw, *TGT)


def test_camera_box_on_target_is_ghost():
    assert frac((301.0, 99.0), (34.0, 33.0)) >= 0.99            # camera thấy chính hộp (to hơn vài mm)
    assert frac((302.0, 100.0), (20.0, 14.0), 40.0) >= 0.99     # mảnh dở dang khi tay kẹp che


def test_small_real_obstacle_touching_target_is_not_ghost():
    """Vật cản 20 mm đặt chạm cạnh hộp: tâm cách 25 mm (cách cũ: <= 30 mm -> bị bỏ qua). Giờ phải giữ.
    Ngưỡng nhận bóng mờ trong pick_place: >= 0.7."""
    assert frac((325.0, 100.0), (20.0, 20.0)) < 0.7
    assert frac((300.0, 130.0), (30.0, 30.0)) < 0.7             # vật cản cùng cỡ đặt sát cạnh trên


def test_big_box_never_ghost():
    assert frac((300.0, 100.0), (120.0, 40.0)) == 0.0


def test_rotated_target():
    # hộp 60 x 20 xoay 90°: khối camera nằm dọc theo trục y của world là bóng mờ, nằm ngang thì không
    tgt = ((0.0, 0.0), (60.0, 20.0), 90.0)
    assert ghost_overlap_frac((0.0, 0.0), (20.0, 60.0), 0.0, *tgt) >= 0.99
    assert ghost_overlap_frac((0.0, 0.0), (60.0, 20.0), 0.0, *tgt) < 0.7


def _gate(last, age_s=0.0, enabled=True, wait_s=0.2):
    g = VisionGate()
    g.enabled, g.wait_s = enabled, wait_s
    g.last = last
    g.t_last = time.monotonic() - age_s
    return g


def test_gate_disabled_always_ok():
    assert _gate(None, enabled=False).state()[0]


def test_gate_states():
    ok = {"ok": True, "age_s": 0.05, "scene_ok": True}
    assert _gate(ok).state()[0]
    assert not _gate(ok, age_s=2.0).state()[0]                                        # vision_scene_sync im lặng
    assert "cũ" in _gate({"ok": False, "age_s": 0.9, "scene_ok": True}).state()[1]     # /obstacles/json cũ
    assert "Planning Scene" in _gate({"ok": False, "age_s": 0.1, "scene_ok": False}).state()[1]
    assert not _gate(None).state()[0]


def test_gate_require_raises_after_wait():
    g = _gate({"ok": False, "age_s": 1.0, "scene_ok": True}, wait_s=0.15)
    t0 = time.monotonic()
    with pytest.raises(Fail):
        g.require("tới vật")
    assert 0.1 <= time.monotonic() - t0 < 1.0 and g.n_blocked == 1


def test_gate_require_recovers():
    g = _gate({"ok": False, "age_s": 1.0, "scene_ok": True}, wait_s=1.0)

    import threading

    def recover():
        time.sleep(0.1)
        g.last = {"ok": True, "age_s": 0.05, "scene_ok": True}
        g.t_last = time.monotonic()

    threading.Thread(target=recover).start()
    g.require("đi thẳng")                       # không ném lỗi


def test_gate_rejects_latched_or_expired_capture_even_with_ok():
    from types import SimpleNamespace
    g = _gate({"ok": True, "age_s": .38, "applied_capture_age_s": .40,
               "fresh_s": .5, "scene_ok": True, "status_stamp": 100.0})
    g.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_050_000_000)))
    assert g.state()[0]
    g.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_200_000_000)))
    assert not g.state()[0]


def test_gate_state_uses_one_snapshot():
    """Tin mới tới giữa lúc xét: cả lần xét phải dùng một bản tin (trước 01/01/2027 đọc self.last nhiều lần)."""
    class Swap(dict):
        def get(self, *a):
            g.last = None
            return super().get(*a)
    g = _gate(Swap(ok=False, age_s=0.9, scene_ok=True))
    ok, why = g.state()
    assert not ok and "cũ 0.9 s" in why
