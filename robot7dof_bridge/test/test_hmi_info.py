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
from robot7dof_bridge.dyn_obstacles import parse_obstacles_json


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
        "sim", "state", "ready", "why", "code", "homed", "grip", "gripper_us", "held"}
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


# ---------------------------------------------------------------- bản 3: nhịp hụt, vật được phép chạm, vật cản động, camera
def test_info_hold_hides_single_glitch(mod):                             # noqa: F811
    h, ok, bad = mod.InfoHold(1.0), dict(state="READY", ready=True), dict(state="READY", ready=False, why="servo J7")
    assert h.update(bad, 0.0) is bad                                     # lúc khởi động: lỗi hiện ngay
    assert h.update(ok, 1.0) is ok
    assert h.update(bad, 1.2) is ok and h.update(bad, 2.1) is ok         # < 1 s: giữ
    assert h.update(ok, 2.15) is ok
    assert h.update(bad, 3.0) is ok and h.update(bad, 4.0) is bad        # kéo dài: báo
    nh = dict(state="NOT_HOMED", ready=False)
    assert h.update(ok, 5.0) is ok and h.update(nh, 5.1) is nh           # không phải lỗi chập chờn: báo ngay
    lost = dict(state="NO_TELEMETRY", ready=False)
    assert h.update(ok, 6.0) is ok and h.update(lost, 6.2) is ok and h.update(lost, 7.3) is lost


def test_released_object_counts_again():
    """Vật yolo_0 đã thả, đang gắp yolo_1: yolo_0 là vật cản. Ngoài lúc gắp thả thì vẫn bỏ theo tên."""
    r = rs(("tool_link", "yolo_0", -1, .02))
    assert hm.closest(r, (), ())[2] == "yolo_0" and hm.closest(r, ("yolo_",), ()) is None


def test_task_excl_only_while_running_and_fresh():
    t = hm.Task(1.0)
    t.update(json.dumps(dict(state="RUN", excl=["yolo_1", "cam_obs_7", "yolo_1:base_link"])), 10.0)
    assert t.active(10.5) and t.excl == ("yolo_1", "cam_obs_7", "yolo_1:base_link") and not t.active(11.5)
    t.update(json.dumps(dict(state="DONE", excl=[])), 12.0)
    assert not t.active(12.1)
    for x in ("hỏng", "[]", '{"excl": 3}'):
        t.update(x, 13.0)


def test_vision_state():
    v = hm.Vision(1.5)
    v.update('{"ok": false}', 0.0)
    assert v.state(0.0) == "off"                                         # chưa từng có camera: không phải "mất"
    v.update('{"ok": true}', 1.0)
    assert v.state(2.0) == "ok"
    v.update('{"ok": false}', 2.0)
    assert v.state(3.0) == "stale"


def obst(c, v=(0.1, 0, 0), size=(40, 40, 100), motion="moving", oid="7"):
    return parse_obstacles_json(dict(obstacles=[dict(id=oid, center_world_mm=c, size_mm=size, vel_world_mps=v, is_moving=True,
                                                       motion=motion)]), 5.0)


def test_moving_obstacle_distance_and_points():
    import numpy as np
    T = hm.base_transform([0.07, 0.25, 0.0], 0.0)
    q = np.zeros(7)
    F = hm.kin.fk_frames(q)
    C, r, ks = hm.robot_spheres(F)
    tool = C[-1] + T[:3, 3]
    o = obst([1000 * (tool[0] + 0.02 + 0.10 + r[-1]), 1000 * tool[1], 1000 * tool[2]])
    d, b, oid, p, pq = hm.closest_moving(q, o, 5.0, T, 0.3)
    assert abs(d - 0.10) < 0.002 and b == "link7" and oid == "7"
    assert abs(np.linalg.norm(np.subtract(p, pq)) - d) < 1e-6            # hai điểm nối đúng bằng khoảng cách
    d2 = hm.closest_moving(q, o, 5.3, T, 0.3)[0]
    assert abs((d2 - d) - 0.03) < 0.002                                  # dự đoán theo vận tốc 0.1 m/s sau 0.3 s
    assert hm.closest_moving(q, o, 5.0, T, 0.3, ignore=("cam_obs_7",)) is None
    assert hm.closest_moving(q, obst([3000, 0, 0]), 5.0, T, 0.3) is None
    still = obst([1000 * tool[0], 1000 * tool[1], 1000 * tool[2]], v=(0, 0, 0))
    assert hm.closest_moving(q, still, 5.0, T, 0.3) is None              # đứng yên: đã có trong Planning Scene


def test_moving_near_base_not_false_alarm():
    import numpy as np
    T = hm.base_transform([0.07, 0.25, 0.0], 0.0)
    near = [70 - 170, 250, 60]                                           # sát trụ đế, phía sau
    a, b = hm.closest_moving(np.zeros(7), obst(near), 5.0, T, 0.3), hm.closest_moving(np.zeros(7), obst(near, motion="human"), 5.0, T, 0.3)
    assert b[1] == "link1" and (a is None or a[1] != "link1")


def test_task_orphan():
    """Chương trình gắp thả tắt giữa chừng: báo thay đúng một tin FAIL; còn chương trình đang phát thì không xen vào."""
    t = hm.Task(1.0)
    assert t.orphan(5.0, 0) is None
    t.update(json.dumps(dict(state="RUN", elapsed=12.5, excl=["cube"], stages=[])), 10.0)
    assert t.orphan(10.5, 0) is None and t.orphan(12.0, 1) is None
    d = t.orphan(12.0, 0)
    assert d["state"] == "FAIL" and d["elapsed"] == 12.5 and d["excl"] == [] and "giữa chừng" in d["why"]
    t.update(json.dumps(d), 12.1)
    assert t.orphan(20.0, 0) is None and not t.active(12.2)


def test_held_shows_at_once(node):                                       # noqa: F811
    """Người dùng STOP phải hiện ngay ở nhịp phát kế tiếp, không bị bộ lọc chớp lỗi giữ lại 1 s."""
    for _ in range(3):
        node._publish_info()
    node.br.user_stop()
    node._publish_info()
    d = json.loads(node.pub_info.out[-1].data)
    assert d["held"] and not d["ready"] and d["code"] == "STOPPED"
    node.br.resume()
    node._publish_info()
    d = json.loads(node.pub_info.out[-1].data)
    assert not d["held"] and d["code"] == ""


def test_info_hold_still_filters_blips(mod):                             # noqa: F811
    h, ok, bad = mod.InfoHold(1.0), dict(state="READY", ready=True), dict(state="READY", ready=False)
    assert h.update(ok, 0.0) is ok and h.update(bad, 0.1) is ok and h.update(bad, 1.2) is bad and h.update(ok, 1.3) is ok


def test_info_codes(mod):                                                # noqa: F811
    assert info(mod, js(homed=False, motion_state=2, motion_block=5))["code"] == "NOT_HOMED"
    assert info(mod, js(online=0x3F, motion_state=5, motion_block=0))["code"] == "J7_OFFLINE"
    assert info(mod, js(motion_state=5), now=101.0)["code"] == "NO_TELEMETRY"
    assert info(mod, js(motion_state=5))["code"] == ""


def test_thresholds_come_from_controller():
    """Ngưỡng hiển thị đi theo tham số điều khiển: đổi d_s hay SSM thì màn hình đổi theo."""
    from robot7dof_bridge.cbf_qp import CBFParams
    from robot7dof_bridge.safety import SSMConfig
    s, m = hm.message(None, .3, "world"), hm.message((.02, "link5", "vat", (0, 0, 0), (0, 0, 0)), .3, "world", moving=True)
    assert (s["warn_mm"], s["danger_mm"]) == (25, 10) and (m["warn_mm"], m["danger_mm"]) == (120, 82)
    slow = hm.message((.02, "link5", "vat", (0, 0, 0), (0, 0, 0)), .3, "world", moving=True, reaction_s=0.31)
    assert slow["warn_mm"] == 160 and slow["danger_mm"] == 82                  # camera chậm: cảnh báo sớm hơn, như servo_guard
    assert hm.message(None, .3, "world", reaction_s=0.05)["warn_mm"] == 25 and hm.limits(0.05) == hm.limits()
    a = hm.thresholds(CBFParams(d0=0.02), SSMConfig(Z_d=0.02))
    assert abs(a[False][1] - 0.022) < 1e-9 and abs(a[False][0] - 0.047) < 1e-9 and a[True][0] > a[True][1] > 0.051


def test_allowed_list_overlaps_on_change():
    """Lúc gắn vật, danh sách mới tới trước cảnh mới: vật vừa kẹp không được báo là vật cản trong khoảng đó."""
    t, say = hm.Task(1.0), lambda *e: json.dumps(dict(state="RUN", excl=list(e)))
    t.update(say("cube"), 1.0)
    assert t.allowed(1.0) == ("cube",)
    t.update(say("cube:base_link"), 2.0)
    assert t.allowed(2.1) == ("cube:base_link", "cube") and t.allowed(2.6) == ("cube:base_link",)


def test_released_button_named_in_info(node, mod, monkeypatch):          # noqa: F811
    """Nút trên robot đang nhả: màn hình phải nói đúng nút đó, kể cả khi bridge cũng đang giữ sau lệnh dừng."""
    real = mod.robot_info
    monkeypatch.setattr(mod, "robot_info", lambda *a, **k: dict(real(*a, **k), ready=False, code="ESTOP"))
    node.br.user_stop()
    node._publish_info()
    d = json.loads(node.pub_info.out[-1].data)
    assert d["held"] and d["code"] == "ESTOP"
    node.br.resume()
