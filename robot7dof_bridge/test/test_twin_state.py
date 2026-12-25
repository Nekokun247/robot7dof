"""Số liệu theo dõi của bản sao số: sai lệch lệnh – đo so ở cùng thời điểm, mức an toàn, vật cản động."""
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


def test_error_is_compared_at_the_same_instant():
    """Khớp chạy đều 20 °/s, driver trễ 50 ms -> lệch 1.0°; góc đo tới sau, lệch pha với lệnh."""
    tr = ts.Tracking()
    for k in range(100):
        t = 10 + 0.02 * k
        tr.commanded(t, q(20 * (t - 10)))
        tr.measured(t + 0.013, q(20 * (t + 0.013 - 10 - 0.05)))
    s = tr.state(12.0)
    assert s["mode"] == "MOVE" and s["joint"] == 1 and abs(s["max"] - 1.0) < 0.02 and abs(s["err"][0] - 1.0) < 0.02
    assert 0.5 < s["tcp_mm"] < 12 and s["peak"] >= s["max"] - 1e-6


def test_hold_error_then_cancelled_when_moved_elsewhere():
    tr = ts.Tracking()
    tr.measured(1.0, q())
    tr.commanded(1.1, q(10))
    tr.measured(1.2, q(9.9))
    tr.measured(3.0, q(9.95))
    s = tr.state(3.0)
    assert s["mode"] == "HOLD" and abs(s["max"] - 0.05) < 1e-6
    tr.measured(4.0, q(40))
    assert tr.state(4.0)["mode"] == "NONE"
    tr.cancel()
    assert tr.state(5.0)["err"] == [0.0] * 7


def test_j7_is_shown_but_not_the_worst_joint():
    tr = ts.Tracking()
    tr.measured(1.0, q(0, 0))
    tr.commanded(1.0, q(0.1, 3.0))
    s = tr.state(1.1)
    assert s["joint"] == 1 and abs(s["max"] - 0.1) < 1e-6 and abs(s["err"][6] - 3.0) < 1e-6


def test_online_command_is_delayed_by_the_mcu_queue():
    o = ts.OnlineCommand()
    out = [o.push({"ok": True, "t": 1 + 0.01 * k, "lead": 5, "q_sent": list(q(k))}) for k in range(10)]
    assert out[4] is None and round(math.degrees(out[9][1][0])) == 4 and out[9][0] == 1.09
    assert o.push({"ok": False, "t": 2.0, "q_sent": [0] * 7}) is None and not o.q
    assert o.push({"t": "x"}) is None


def test_safety_level():
    s = ts.Safety()
    assert s.state(0.0)["level"] == "IDLE"
    s.on_info("RUN")
    assert s.state(1.0)["level"] == "NORMAL"
    s.on_scale({"permille": 400})
    assert s.state(1.1) == dict(level="SLOW", pct=40, online=False)
    s.on_scale({"permille": 0})
    assert s.state(1.2)["level"] == "STOP"
    s.on_scale({"permille": 1000})
    assert s.state(1.3)["level"] == "STOP" and s.state(1.8)["level"] == "NORMAL"          # giữ 0.5 s cho mắt kịp thấy
    s.on_servo({"mode": "reduced", "override": True, "v_allow": 0.1, "ok": True}, 2.0)
    assert s.state(2.0) == dict(level="SLOW", pct=20, online=True)
    s.on_servo({"mode": "stop", "ok": True, "override": True}, 2.1)
    assert s.state(2.1)["level"] == "STOP"
    s.on_info("READY")
    s.on_scale({"permille": "x"})
    assert s.state(3.0)["level"] == "IDLE" and s.scale == 1.0


def test_old_speed_scale_does_not_leak_into_the_next_motion():
    """Dừng trên đường (hệ số 0) rồi chuyển sang trực tuyến, hoặc sang quỹ đạo mới, mà không ai gửi lại hệ số 1."""
    s = ts.Safety()
    s.on_info("RUN")
    s.on_scale({"permille": 0})
    s.on_servo({"mode": "full", "ok": True}, 1.0)
    assert s.state(2.0)["level"] == "NORMAL"
    s.on_scale({"permille": 300})
    s.on_new_path()
    assert s.state(3.0)["level"] == "NORMAL"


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
