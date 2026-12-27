"""Kiểm hiệu chuẩn camera bằng động tác tiếp cận (verify_calib mode:=approach): công thức sai số, độ cao dừng, luồng hỏi đáp. Không cần ROS."""
import math

import numpy as np
import pytest

from robot7dof_bridge import calib_approach as cg


class FakeSession:
    """Thế giới giả: tọa độ marker theo robot = theo camera + bias. Robot tin camera nên dừng TCP ở tọa độ camera báo; vật đứng đúng tâm
    marker thật; "người đo" đọc khe hở hai bên từ vị trí thật."""

    def __init__(self, bias, axes=(0, 1), blocked=0, home_fail=False):
        self.bias, self.axes, self.blocked, self.home_fail = np.asarray(bias, float), axes, blocked, home_fail
        self.log, self.gaps, self.halted, self.lag = [], None, False, 0.0

    def start(self):
        return ""

    def blockers(self, xy, h, w):
        self.blocked -= 1
        return ["cam_obs_1"] if self.blocked >= 0 else []

    def _box_text(self, _o):
        return ""

    clear_above = cg.ApproachSession.clear_above

    def low(self, _h):
        return False

    def j1_marker(self, xy, h, w, measure, ask):
        """Độ rơ giả: vào theo chiều dương thì TCP thật dời `lag` mm về phía dương so với vào theo chiều âm."""
        r = cg.SimpleNamespace(axis=1, lever_mm=376.0, rows=[])
        for sgn in (1, -1, 1, -1):
            tcp = self.lag / 2 * sgn
            self.gaps = (0.0 - w / 2 - (tcp - 25.0), tcp + 25.0 - w / 2)
            d = measure(1, "y")
            if d is not None:
                r.rows.append((sgn, d))
        return r

    def approach_marker(self, xy, h, w, measure, ask):
        self.log.append(("approach", tuple(xy), h, w))
        tcp, off = {}, {}
        for k in self.axes:
            finger_lo, finger_hi = xy[k] - 25.0, xy[k] + 25.0
            obj = xy[k] + self.bias[k]
            self.gaps = (obj - w / 2 - finger_lo, finger_hi - (obj + w / 2))
            d = measure(k, "xy"[k])
            if d is not None:
                tcp[k], off[k] = float(xy[k]), d
        return tcp, off

    def home(self):
        self.log.append(("home",))
        if self.home_fail:
            from robot7dof_bridge.pick_safety import Fail
            raise Fail("thử")

    def clear(self):
        self.log.append(("clear",))

    def halt(self):
        self.halted = True
        return True


def asker(s, h="50", w="", stop_at=None):
    def ask(prompt):
        if stop_at and stop_at in prompt:
            raise KeyboardInterrupt
        if "chiều cao" in prompt:
            return h
        if "bề rộng" in prompt:
            return w
        if "Đo khe" in prompt:
            return f"{s.gaps[0]:.1f} {s.gaps[1]:.1f}"
        return ""
    return ask


MARKS = {40: (268.2, 57.0), 42: (247.7, 448.1), 43: (446.1, 51.8)}


def test_recovers_camera_bias_with_right_sign():
    s = FakeSession((2.5, -1.5))
    got = cg.run(MARKS, session=s, ask=asker(s))
    assert [g.id for g in got] == [40, 42, 43]
    for g in got:
        assert np.allclose(g.err, (2.5, -1.5), atol=1e-6)
    m, rest = cg.common_offset([g.err for g in got])
    assert np.allclose(m, (2.5, -1.5)) and rest < 1e-6


def test_goes_home_after_each_marker():
    s = FakeSession((0, 0))
    cg.run({40: MARKS[40], 42: MARKS[42]}, session=s, ask=asker(s))
    assert [x[0] for x in s.log] == ["approach", "home", "clear"] * 2


def test_object_offset_sign():
    assert cg.object_offset(12.0, 8.0) == 2.0             # khe phía số nhỏ rộng hơn: vật nằm về phía số lớn


def test_gap_answers():
    def ans(*a):
        it = iter(a)
        return lambda p: next(it)
    assert cg.ask_gaps("x", 30.0, ans("12 8")) == 2.0
    assert cg.ask_gaps("x", 30.0, ans("s")) is None
    assert cg.ask_gaps("x", 30.0, ans("0 20")) is None                       # ngón đã chạm vật
    assert cg.ask_gaps("x", 30.0, ans("-1 5", "11 9")) == 1.0
    assert cg.ask_gaps("x", 30.0, ans("22 8", "", "12 8")) == 2.0            # tổng không khớp: đo lại
    assert cg.ask_gaps("x", 30.0, ans("22 8", "d")) == 7.0


def test_one_axis_only():
    s = FakeSession((1.0, 2.0), axes=(1,))
    got = cg.run({41: (525.0, 445.0)}, session=s, ask=asker(s))
    assert math.isnan(got[0].err[0]) and got[0].err[1] == pytest.approx(2.0)
    assert cg.common_offset([g.err for g in got]) == (None, None)


def test_unreachable_marker_is_skipped():
    s = FakeSession((0, 0), axes=())
    assert cg.run(MARKS, session=s, ask=asker(s)) == []
    assert sum(x[0] == "approach" for x in s.log) == 3


def test_waits_until_hand_is_gone():
    s = FakeSession((0, 0), blocked=2)
    assert len(cg.run({40: MARKS[40]}, session=s, ask=asker(s))) == 1


def test_home_failure_keeps_measurement_and_stops():
    s = FakeSession((1.0, 0.0), home_fail=True)
    got = cg.run(MARKS, session=s, ask=asker(s))
    assert len(got) == 1 and np.allclose(got[0].err, (1.0, 0.0))


def test_ctrl_c_halts_robot():
    s = FakeSession((0, 0))
    assert cg.run(MARKS, session=s, ask=asker(s, stop_at="đặt vật")) == [] and s.halted


def test_ctrl_c_while_moving_halts_before_cleaning():
    s = FakeSession((0, 0))

    def boom(*a):
        raise KeyboardInterrupt
    s.approach_marker = boom
    order = []
    s.halt = lambda: order.append("halt") or True
    s.clear = lambda: order.append("clear")
    cg.run(MARKS, session=s, ask=asker(s))
    assert order == ["halt", "clear"]


@pytest.mark.parametrize("h, z", [(20, 10), (25, 10), (30, 10), (35, 10), (50, 25), (92, 67)])
def test_grasp_height(h, z):
    assert cg.grasp_z(h) == pytest.approx(z)


@pytest.mark.parametrize("h, w, ok", [(50, 30, True), (19, 30, False), (50, 40, False), (50, 10, False), (math.nan, 30, False)])
def test_object_limits(h, w, ok):
    assert (cg.check_object(h, w) is None) is ok


def test_ask_numbers():
    it = iter(["abc", "1", "1.5, -2"])
    assert cg.ask_numbers("", 2, ask=lambda p: next(it)) == (1.5, -2.0)
    assert cg.ask_numbers("", 2, (0.0, 0.0), ask=lambda p: "") == (0.0, 0.0)
    assert cg.ask_numbers("", 1, ask=lambda p: "s") is None


@pytest.mark.parametrize("lag", [2.0, -1.8])
def test_j1_mode_reports_signed_backlash(lag, capsys):
    s = FakeSession((3.0, -4.0))                                  # sai số camera không ảnh hưởng tới kết quả
    s.lag = lag
    (g,) = cg.run({43: MARKS[43]}, session=s, ask=asker(s), j1_test=True)
    assert g.sum.diff_mm == pytest.approx(lag, abs=0.11) and g.sum.spread_mm == pytest.approx(0.0, abs=1e-9)
    assert g.sum.diff_deg == pytest.approx(math.degrees(lag / 376.0), abs=0.02)
    assert "đã nhập" in capsys.readouterr().out                    # số gõ vào phải có trong file log
    assert [x[0] for x in s.log] == ["home", "clear"]


def test_j1_summary_flips_with_lever_sign_and_needs_both_ways():
    rows = [(1, -1.0), (-1, 1.0), (1, -1.2), (-1, 1.0)]            # vật − TCP
    a = cg.j1_summary(cg.SimpleNamespace(axis=1, lever_mm=376.0, rows=rows))
    b = cg.j1_summary(cg.SimpleNamespace(axis=0, lever_mm=-198.0, rows=rows))
    assert a.diff_mm == pytest.approx(2.1) and b.diff_mm == pytest.approx(-2.1) and a.spread_mm == pytest.approx(0.2)
    assert cg.j1_summary(cg.SimpleNamespace(axis=1, lever_mm=376.0, rows=rows[:1])) is None


def test_retry_only_when_camera_boxes_are_near(monkeypatch):
    make_object = pytest.importorskip("robot7dof_bridge.scene").make_object
    from robot7dof_bridge.pick_safety import Fail
    monkeypatch.setattr("time.sleep", lambda _s: None)
    s = cg.ApproachSession.__new__(cg.ApproachSession)
    s.low = lambda _h: False
    boxes = {"cam_obs_1": make_object("cam_obs_1", "box", [40, 40, 100], [330, 60, 50])}
    s.sc = cg.SimpleNamespace(world_objects=lambda: boxes)
    n = []

    def fn():
        n.append(1)
        if len(n) < 3:
            raise Fail("không có nghiệm IK không va chạm tại vật")
        return "ok"
    assert s._retry_near_boxes((268.0, 57.0), 92.0, fn) == "ok" and len(n) == 3
    for near, msg in ((False, "không có nghiệm IK không va chạm"), (True, "đi thẳng tới vật chỉ được 93 %")):
        if not near:
            boxes.clear()
        else:
            boxes["cam_obs_1"] = make_object("cam_obs_1", "box", [40, 40, 100], [330, 60, 50])
        n.clear()

        def bad():
            n.append(1)
            raise Fail(msg)
        with pytest.raises(Fail):
            s._retry_near_boxes((268.0, 57.0), 92.0, bad)
        assert len(n) == 1
