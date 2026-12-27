"""v0.3.1: pick_place báo cho obstacle_detector vật nào đã có trong Planning Scene ("known") và đang cầm ("held") qua /task/state."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "robot7dof_bridge")]

import pytest                                                              # noqa: E402

pytest.importorskip("moveit_msgs")
from geometry_msgs.msg import Pose                                         # noqa: E402
from moveit_msgs.msg import CollisionObject                                # noqa: E402
from shape_msgs.msg import SolidPrimitive                                  # noqa: E402
from robot7dof_bridge import hmi_monitor as hm                             # noqa: E402
from robot7dof_bridge.pick_place import PickPlace                          # noqa: E402


def _pp(objs=None):
    pp = object.__new__(PickPlace)
    pp.target_box, pp.placed_boxes, pp.held_size = None, [], None
    pp.sc = SimpleNamespace(world_objects=lambda: objs or {})
    return pp


def _box(cx, cy, dx, dy, h):
    co = CollisionObject()
    co.pose.position.x, co.pose.position.y, co.pose.position.z, co.pose.orientation.w = cx / 1e3, cy / 1e3, h / 2e3, 1.0
    p = Pose()
    p.orientation.w = 1.0
    co.primitives, co.primitive_poses = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[dx / 1e3, dy / 1e3, h / 1e3])], [p]
    return co


def test_state_follows_the_cycle():
    pp = _pp()
    assert pp.vision_state() == {"known": [], "held": None}
    pp.set_target((250.04, 400.2, 25.0), (30, 29, 50))
    assert pp.vision_state() == {"known": [[250.0, 400.2, 30.0, 29.0, 50.0]], "held": None}
    pp.held_size = [30.0, 29.0, 50.0]
    assert pp.vision_state()["held"] == [30.0, 29.0, 50.0]
    pp.set_target((300, 100, 25.0), (30, 29, 50))                          # vừa nhả ở chỗ thả
    s = pp.vision_state()
    assert s["held"] is None and s["known"] == [[300.0, 100.0, 30.0, 29.0, 50.0]]
    pp.placed_boxes.append(pp.target_box)
    pp.set_target((295, 400, 25.0), (30, 30, 50))
    assert [k[:2] for k in pp.vision_state()["known"]] == [[300.0, 100.0], [295.0, 400.0]]
    json.dumps(pp.vision_state())


def test_waits_only_for_camera_boxes_on_the_target():
    c, size = (250, 400, 25), (30, 30, 50)
    assert _pp({"cam_obs_1": _box(272, 400, 75, 30, 50)})._cam_boxes_over(c, size, 0.0) == ["cam_obs_1"]     # khối gộp hai vật
    assert _pp({"cam_obs_2": _box(295, 400, 30, 30, 50), "wall": _box(250, 400, 60, 60, 90)})._cam_boxes_over(c, size, 0.0) == []
    pp = _pp({"cam_obs_1": _box(272, 400, 75, 30, 50)})
    assert pp.wait_target_released(c, size, 0.0, timeout=0.15) is False
    pp.sc = SimpleNamespace(world_objects=lambda: (_ for _ in ()).throw(RuntimeError("dịch vụ lỗi")))
    assert pp.wait_target_released(c, size, 0.0, timeout=0.15) is True     # không đọc được cảnh: không chặn chu trình


def test_orphan_message_clears_known():
    t = hm.Task(1.0)
    t.update(json.dumps(dict(state="RUN", elapsed=1.0, excl=[], stages=[], known=[[1, 2, 3, 4, 5]], held=[1, 2, 3])), 10.0)
    d = t.orphan(12.0, 0)
    assert d["known"] == [] and d["held"] is None


def test_still_there_after_operator_confirm():
    """Vật bị dời / lấy đi trong lúc chờ xác nhận trên màn hình: không được gắp vào chỗ cũ."""
    import types
    from robot7dof_bridge.pick_place import still_there
    from robot7dof_bridge.target_vision import TargetFilterConfig
    tgt = types.SimpleNamespace(center_mm=[400.0, 200.0, 25.0])

    class Cli:
        def __init__(self, xy):
            self.xy = xy

        def wait_for_target(self, cfg, timeout_s):
            assert cfg.base_xy_mm == (400.0, 200.0) and cfg.reach_mm == (0.0, 40.0) and cfg.settle_s == 0.0
            return None if self.xy is None else types.SimpleNamespace(center_mm=[*self.xy, 25.0])

    fcfg = TargetFilterConfig(base_xy_mm=(70.0, 250.0), reach_mm=(100.0, 500.0), settle_s=0.5)
    assert still_there(Cli((403.0, 198.0)), fcfg, tgt)
    assert not still_there(Cli((420.0, 200.0)), fcfg, tgt) and not still_there(Cli(None), fcfg, tgt)
