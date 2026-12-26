"""Câu trả lời đầu tiên của move_group bị rơi: lệnh đọc cảnh hỏi lại, lệnh sửa cảnh thì không (tránh làm hai lần)."""
import types

import pytest

scene = pytest.importorskip("robot7dof_bridge.scene")


def rig(monkeypatch, answered_from):
    monkeypatch.setattr(scene, "RESEND_S", 0.05)
    sc, calls = object.__new__(scene.SceneClient), []

    def client():
        return types.SimpleNamespace(wait_for_service=lambda timeout_sec: True, remove_pending_request=lambda _f: None, call_async=lambda _r: (
            calls.append(1), types.SimpleNamespace(done=lambda n=len(calls): n >= answered_from, result=lambda: "cảnh"))[1])
    sc.get_cli, sc.apply_cli, sc.standalone = client(), client(), False
    return sc, calls


def test_reading_asks_again(monkeypatch):
    sc, calls = rig(monkeypatch, 3)
    assert sc._call(sc.get_cli, None, timeout=2.0) == "cảnh" and len(calls) == 3


def test_changing_is_never_repeated(monkeypatch):
    sc, calls = rig(monkeypatch, 3)
    with pytest.raises(TimeoutError):
        sc._call(sc.apply_cli, None, timeout=0.3)
    assert len(calls) == 1


def test_held_object_is_checked_against_the_camera_frame_only_while_held():
    msg = pytest.importorskip("moveit_msgs.msg")
    names = ["cam_frame", "link1", "tool_link"]
    acm = msg.AllowedCollisionMatrix(entry_names=names, default_entry_names=["cam_frame"], default_entry_values=[True])
    acm.entry_values = [msg.AllowedCollisionEntry(enabled=r) for r in ([True, False, False], [False, True, True], [False, True, True])]
    held = scene.held_acm(acm, "cube", ("tool_link",))
    assert held.entry_names == names + ["cube"]
    assert [list(r.enabled) for r in held.entry_values] == [[True, False, False, False], [False, True, True, False],
                                                            [False, True, True, True], [False, False, True, True]]
    assert scene.held_acm(held, "cube", ("tool_link",)) == held                # gắn lại: không nhân đôi hàng
    assert scene.held_acm(held, "cube") == acm                                 # tháo ra: về như cũ
