"""Số liệu theo dõi của bản sao số: mức an toàn, vật cản động."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot7dof_bridge import twin_state as ts  # noqa: E402
from robot7dof_bridge.dyn_obstacles import parse_obstacles_json  # noqa: E402

D = math.radians


def q(j1=0.0, j7=0.0):
    return np.array([D(j1), 0, 0, 0, 0, 0, D(j7)])


def test_online_command_is_delayed_by_the_mcu_queue():
    o = ts.OnlineCommand()
    out = [o.push({"ok": True, "t": 1 + 0.01 * k, "lead": 5, "q_sent": list(q(k))}) for k in range(10)]
    assert out[4] is None and round(math.degrees(out[9][1][0])) == 4 and out[9][0] == 1.09
    assert o.push({"ok": False, "t": 2.0, "q_sent": [0] * 7}) is None and not o.q
    assert o.push({"t": "x"}) is None


def test_safety_level():
    s = ts.Safety()
    lv = lambda t: s.state(t, guard=True)["level"]  # noqa: E731
    assert lv(0.0) == "IDLE"
    s.on_info("RUN")
    assert lv(1.0) == "NORMAL"
    s.on_scale({"permille": 400})
    assert s.state(1.1, True) == dict(level="SLOW", pct=40, online=False, moving=False, seen=False)
    s.on_scale({"permille": 0})
    assert lv(1.2) == "STOP"
    s.on_scale({"permille": 1000})
    assert lv(1.3) == "STOP" and lv(1.8) == "NORMAL"          # giữ 0.5 s cho mắt kịp thấy
    s.on_servo({"mode": "reduced", "override": True, "v_allow": 0.1, "ok": True}, 2.0)
    r = s.state(2.0)
    assert (r["level"], r["pct"], r["online"]) == ("SLOW", 20, True)
    s.on_servo({"mode": "stop", "ok": True, "override": True}, 2.1)
    assert lv(2.1) == "STOP"
    s.on_info("READY")
    s.on_scale({"permille": "x"})
    assert lv(3.0) == "IDLE" and s.scale == 1.0


def test_running_without_the_avoidance_layer_is_not_reported_as_normal():
    """FK, IK, Home và chu trình không có --online: có vật động sát bên robot cũng không giảm tốc (robot ảo, 25/12/2026)."""
    s = ts.Safety()
    s.on_info("RUN")
    assert s.state(1.0, guard=False, moving=True, seen=True) == dict(level="OFF", pct=100, online=False, moving=True, seen=True)
    assert s.state(1.1, guard=True)["level"] == "NORMAL"
    s.on_servo({"mode": "full", "ok": True}, 5.0)
    assert s.state(5.0, guard=False)["level"] == "NORMAL"      # đang chạy trực tuyến thì tầng giám sát của bridge luôn bật


def test_moving_flag_survives_flicker_and_is_shown_while_idle():
    s = ts.Safety()
    r = s.state(1.0, moving=True, seen=True)
    assert r["level"] == "IDLE" and r["moving"]
    assert s.state(1.8, moving=False, seen=True)["moving"] and not s.state(2.1, moving=False, seen=True)["moving"]


def test_old_speed_scale_does_not_leak_into_the_next_motion():
    """Dừng trên đường (hệ số 0) rồi chuyển sang trực tuyến, hoặc sang quỹ đạo mới, mà không ai gửi lại hệ số 1."""
    s = ts.Safety()
    s.on_info("RUN")
    s.on_scale({"permille": 0})
    s.on_servo({"mode": "full", "ok": True}, 1.0)
    assert s.state(2.0, guard=True)["level"] == "NORMAL"
    s.on_scale({"permille": 300})
    s.on_new_path()
    assert s.state(3.0, guard=True)["level"] == "NORMAL"


def test_operator_stop_is_not_the_safety_layer():
    s = ts.Safety()
    s.on_servo({"mode": "stop", "ok": False, "err": "ĐÃ NHẬN LỆNH STOP"}, 1.0)
    assert s.state(1.0)["level"] == "IDLE"


def test_moving_obstacles_are_predicted_and_static_ones_left_out():
    d = {"stamp": 10.0, "obstacles": [
        {"id": 3, "center_world_mm": [300, 200, 50], "size_mm": [60, 40, 100], "yaw_world_deg": 30, "vel_world_mps": [0.2, 0, 0], "is_moving": True,
         "motion": "entering"}, {"id": 4, "center_world_mm": [1, 2, 3], "size_mm": [10, 10, 10]}]}
    m = ts.moving(parse_obstacles_json(d, 10.0), 10.1)
    assert len(m) == 1 and m[0]["id"] == "3" and m[0]["c"] == [0.32, 0.2, 0.05] and m[0]["human"] and m[0]["yaw"] == 30.0


def test_tcp_pose_matches_arm_kinematics():
    from robot7dof_bridge.arm_const import BASE_XYZ_M
    from robot7dof_bridge.hmi_monitor import base_transform
    T = base_transform(list(BASE_XYZ_M), 0.0)
    x, y, z, r, p, w = ts.tcp_pose(q(), T)
    assert (x, y) == (342.0, 250.0) and abs(z - 194.8) < 0.1 and abs(abs(r) - 180) < 0.01 and abs(p) < 0.01 and abs(w) < 0.01
    x2, y2, z2, *_ = ts.tcp_pose(q(j1=90), T)                    # xoay khớp 1: đầu công cụ đi vòng quanh đế
    b = 1000 * np.array(BASE_XYZ_M)
    assert np.allclose([x2 - b[0], y2 - b[1]], [-(y - b[1]), x - b[0]], atol=0.05) and abs(z2 - z) < 0.05
    assert abs(abs(ts.tcp_pose(q(j7=30), T)[5]) - 30) < 0.05
