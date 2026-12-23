"""Dữ liệu cho màn hình giám sát: /robot/info (telemetry -> trạng thái) và /robot/clearance (chọn cặp gần nhất)."""
import json
import sys
import time
import types
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "robot7dof_bridge"), str(PKG / "test")]

from test_bridge_node_fake_ros import mod, node                          # noqa: E402,F401
from robot7dof_bridge import hmi_monitor as hm                           # noqa: E402


def js(stamp=100.0, homed=True, online=0xFF, **raw):
    return types.SimpleNamespace(stamp=stamp, homed=homed, online=online, gripper_us=1800, raw=raw)


def info(mod, s, now=100.1, busy=False, sim=False, req=True):            # noqa: F811
    return mod.robot_info(s, sim, busy, 0.5, req, now)


def test_info_states(mod):                                               # noqa: F811
    names = {1: "NO_DRIVER", 2: "NOT_HOMED", 3: "HOMING", 4: "PARKING", 5: "READY", 6: "RUN"}
    for k, v in names.items():
        r = info(mod, js(homed=k > 2, motion_state=k, motion_block=0))
        assert r["state"] == v and r["ready"] == (k == 5), (k, r)
    r = info(mod, js(homed=False, motion_state=2, motion_block=5))
    assert "START" in r["why"] and not r["ready"]


def test_info_stale_and_never(mod):                                      # noqa: F811
    for s, now in ((js(motion_state=5), 101.0), (js(stamp=0.0, motion_state=5), 100.0)):
        r = info(mod, s, now)
        assert r["state"] == "NO_TELEMETRY" and not r["ready"] and "telemetry" in r["why"]


def test_info_j7_dead_is_not_ready(mod):                                 # noqa: F811
    r = info(mod, js(online=0x3F, motion_state=5, motion_block=0))
    assert not r["ready"] and "J7" in r["why"]


def test_info_old_firmware(mod):                                         # noqa: F811
    assert info(mod, js(sys=0x20, homed=False))["state"] == "HOMING"
    assert info(mod, js(sys=0xA0))["state"] == "PARKING"
    assert info(mod, js(sys=0x40))["state"] == "READY"
    assert info(mod, js(sys=0x40), busy=True)["state"] == "RUN"
    assert info(mod, js(sys=0, homed=False))["why"]


def test_node_publishes_info(node):                                      # noqa: F811
    node._publish_info()
    d = json.loads(node.pub_info.out[-1].data)
    assert d["sim"] is True and d["state"] in ("READY", "NOT_HOMED") and set(d) == {
        "sim", "state", "ready", "why", "homed", "grip", "gripper_us"}
    t = time.perf_counter()
    for _ in range(200):
        node._publish_info()
    assert (time.perf_counter() - t) / 200 < 0.002                       # không được chặn vòng của bridge


def P(x):
    return types.SimpleNamespace(x=x, y=0.0, z=0.0)


def rs(*pairs):
    """(body, other, other_chain, d)"""
    return types.SimpleNamespace(frame="world", body=[p[0] for p in pairs], other=[p[1] for p in pairs],
                                 other_chain=[p[2] for p in pairs], distance=[p[3] for p in pairs],
                                 point=[P(1.0)] * len(pairs), other_point=[P(2.0)] * len(pairs))


PRE, EX = ("yolo_", "cube"), {"can"}


def test_clearance_picks_nearest_obstacle_only():
    r = rs(("link5", "wall", -1, .08), ("left_link", "cube", -1, .001), ("tool_link", "yolo_3", -1, .002),
           ("tool_link", "can", -1, .003), ("link5", "link1", 1, .01), ("link6", "pole", -1, .05))
    assert hm.closest(r, PRE, EX)[:3] == (.05, "link6", "pole")
    m = hm.message(hm.closest(r, PRE, EX), .3, "world")
    assert m["near"] and m["d_mm"] == 50.0 and m["other"] == "pole" and json.loads(json.dumps(m)) == m


def test_clearance_camera_frame_is_an_obstacle_either_order():
    for r in (rs(("cam_frame", "link4", 4, .04)), rs(("link4", "cam_frame", 0, .04))):
        d, b, o, p, q = hm.closest(r, PRE, EX)
        assert (d, b, o) == (.04, "link4", "cam_frame")
    assert hm.closest(rs(("cam_frame", "link4", 4, .04)), PRE, EX)[3][0] == 2.0       # điểm đổi chỗ theo tên


def test_clearance_nothing_near_and_penetration():
    m = hm.message(hm.closest(rs(("link5", "link1", 1, .01)), PRE, EX), .3, "world")
    assert m["near"] is False and m["d_mm"] == -1.0 and m["range_mm"] == 300
    assert hm.message((-.004, "link5", "wall", (0, 0, 0), (0, 0, 0)), .3, "world")["d_mm"] == 0.0
