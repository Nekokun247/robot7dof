"""Kiểm thử phần tính toán của vision_scene_sync (không cần move_group).

Chạy: python3 -m pytest -q test/test_vision_scene_sync.py
Có ROS 2 thật thì dùng msg thật; máy không có moveit_msgs/shape_msgs thì tự dựng bản rỗng tối thiểu.
"""
import math
import sys
import threading
import types

import pytest

pytest.importorskip("rclpy")


def _stub(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    return mod


def _ensure_msgs():
    class _Msg:
        def __init__(self, **k):
            self.__dict__.update(k)

    try:
        import moveit_msgs.msg  # noqa: F401
    except ImportError:
        class CollisionObject(_Msg):
            ADD, REMOVE = 0, 1
        _stub("moveit_msgs")
        _stub("moveit_msgs.msg", CollisionObject=CollisionObject, AttachedCollisionObject=_Msg,
              PlanningScene=_Msg, PlanningSceneComponents=_Msg)
        _stub("moveit_msgs.srv", ApplyPlanningScene=_Msg, GetPlanningScene=_Msg)
    for mod, cls in (("shape_msgs", "SolidPrimitive"), ("geometry_msgs", "Pose")):
        try:
            __import__(f"{mod}.msg")
        except ImportError:
            _stub(mod)
            _stub(f"{mod}.msg", **{cls: _Msg})
    try:
        import rclpy.signals  # noqa: F401
    except ImportError:
        _stub("rclpy.signals", SignalHandlerOptions=types.SimpleNamespace(NO=0))


_ensure_msgs()
vss = pytest.importorskip("robot7dof_bridge.vision_scene_sync")

BOARD_Z = 2.0


def _obs(**k):
    o = {"id": 7, "center_world_mm": [300.0, 100.0, 52.0], "size_mm": [100.0, 30.0, 100.0], "yaw_world_deg": 0.0}
    o.update(k)
    return o


def _box(o, **k):
    kw = dict(prefix="cam_obs_", inflate_xy=10.0, inflate_z=5.0, snap_to_board=True, board_z=BOARD_Z)
    kw.update(k)
    return vss.box_from_obstacle(o, **kw)


def test_static_box_snapped_to_board():
    oid, sz, pos, yaw, mov = _box(_obs())
    assert oid == "cam_obs_7" and not mov and yaw == 0.0
    assert sz[0] == pytest.approx(110.0) and sz[1] == pytest.approx(40.0)
    # đáy nằm trên ván (board_z), đỉnh >= cao vật + nới Z
    z_bot, z_top = pos[2] - sz[2] / 2, pos[2] + sz[2] / 2
    assert z_bot == pytest.approx(BOARD_Z) and z_top >= 100.0 + 5.0 - 1e-6


@pytest.mark.parametrize("bad", [
    {"center_world_mm": None}, {"size_mm": [100, 30]}, {"size_mm": [100, -1, 50]},
    {"center_world_mm": [float("nan"), 0, 0]}, {"yaw_world_deg": "abc"},
])
def test_invalid_obstacle_rejected(bad):
    assert _box(_obs(**bad)) is None


def test_missing_id_rejected():
    o = _obs()
    del o["id"]
    assert _box(o) is None


def test_moving_box_swept_along_velocity():
    """Vật trượt +x 0.4 m/s, quét 0.15 s: khối dài thêm ~60 mm theo x, tâm dịch +30 mm; y gần như không đổi."""
    o = _obs(is_moving=True, vel_world_mps=[0.4, 0.0, 0.0], vel_std_mps=0.0)
    _, sz0, pos0, _, _ = _box(_obs())
    _, sz, pos, _, mov = _box(o, vel_pad_s=0.15, max_vel_pad_mm=120.0)
    assert mov
    assert sz[0] - sz0[0] == pytest.approx(60.0, abs=1e-6)
    assert sz[1] == pytest.approx(sz0[1])
    assert pos[0] - pos0[0] == pytest.approx(30.0, abs=1e-6)


def test_moving_pad_is_capped():
    o = _obs(is_moving=True, vel_world_mps=[3.0, 0.0, 0.0])
    _, sz0, _, _, _ = _box(_obs())
    _, sz, _, _, _ = _box(o, vel_pad_s=0.15, max_vel_pad_mm=120.0)
    assert sz[0] - sz0[0] <= 120.0 + 1e-6


def test_moving_rotated_box_pad_in_box_frame():
    """Hộp xoay 90°: vận tốc theo x world là theo trục y của hộp -> nới size[1], không nới size[0]."""
    o = _obs(yaw_world_deg=90.0, is_moving=True, vel_world_mps=[0.4, 0.0, 0.0])
    _, sz0, _, _, _ = _box(_obs(yaw_world_deg=90.0))
    _, sz, _, _, _ = _box(o, vel_pad_s=0.15)
    assert sz[1] - sz0[1] == pytest.approx(60.0, abs=1e-6)
    assert sz[0] == pytest.approx(sz0[0], abs=1e-6)


def test_box_equivalent_handles_90deg_swap():
    a = ([100.0, 40.0, 100.0], [0.0, 0.0, 50.0], 0.0)
    b = ([40.0, 100.0, 100.0], [2.0, 1.0, 50.0], 90.0)
    assert vss.box_equivalent(b, a, 8.0, 8.0, 5.0, 1.15)
    c = ([100.0, 40.0, 100.0], [20.0, 0.0, 50.0], 0.0)              # dịch 20 mm > ngưỡng
    assert not vss.box_equivalent(c, a, 8.0, 8.0, 5.0, 1.15)
    d = ([100.0, 40.0, 100.0], [0.0, 0.0, 50.0], 30.0)              # xoay 30° > ngưỡng
    assert not vss.box_equivalent(d, a, 8.0, 8.0, 5.0, 1.15)


def _status_self(t_msg, scene_ok, seen=None, n_occ=0, fresh_s=0.5):
    return types.SimpleNamespace(lock=threading.Lock(), t_msg=t_msg, fresh_s=fresh_s, scene_ok=scene_ok,
                                 seen=seen or {}, n_occluded=n_occ, _capture_at_rx=0.0,
                                 _applied_at_rx=0.0, _applied_recv=t_msg)


def test_status_ok_only_when_fresh_and_scene_applied():
    seen = {"cam_obs_1": ([1, 1, 1], [0, 0, 0], 0.0, False, 9.9), "cam_obs_2": ([1, 1, 1], [0, 0, 0], 0.0, True, 9.9)}
    st = vss.VisionSceneSync.status(_status_self(10.0, True, seen, n_occ=1), now=10.2)
    assert st["ok"] and st["n_obj"] == 2 and st["n_moving"] == 1 and st["n_occluded"] == 1
    assert not vss.VisionSceneSync.status(_status_self(10.0, True), now=11.0)["ok"]      # luồng cũ 1 s
    assert not vss.VisionSceneSync.status(_status_self(10.0, False), now=10.1)["ok"]     # scene chưa áp dụng
    st0 = vss.VisionSceneSync.status(_status_self(0.0, True), now=5.0)                  # chưa từng nhận
    assert not st0["ok"] and st0["age_s"] == -1.0 and math.isfinite(st0["age_s"])


def test_status_rejects_old_capture_and_old_applied_scene():
    obj = _status_self(10.0, True)
    obj._capture_at_rx = .24
    obj._applied_at_rx = .24
    assert vss.VisionSceneSync.status(obj, now=10.1)["ok"]
    assert not vss.VisionSceneSync.status(obj, now=10.3)["ok"]
    obj._capture_at_rx = .01
    obj._applied_recv = 9.
    assert not vss.VisionSceneSync.status(obj, now=10.1)["ok"]
