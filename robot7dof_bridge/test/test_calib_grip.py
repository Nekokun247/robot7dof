"""Kiểm hiệu chuẩn camera bằng động tác gắp (verify_calib mode:=grip): công thức sai số, độ sâu kẹp, luồng hỏi đáp. Không cần ROS."""
import math

import numpy as np
import pytest

from robot7dof_bridge import calib_grip as cg


class FakeSession:
    """Thế giới giả: tọa độ marker theo robot = theo camera + bias. Robot tin camera nên đưa TCP tới tọa độ camera báo; vật đứng đúng tâm
    marker thật bị hai ngón đẩy về tâm kẹp."""

    def __init__(self, bias, axes=(0, 1), blocked=0, home_fail=False):
        self.bias, self.axes, self.blocked, self.home_fail = np.asarray(bias, float), axes, blocked, home_fail
        self.log, self.shift, self.halted = [], None, False

    def start(self):
        return ""

    def blockers(self, xy, h, w):
        self.blocked -= 1
        return ["cam_obs_1"] if self.blocked >= 0 else []

    def grip_marker(self, xy, h, w):
        self.log.append(("grip", tuple(xy), h, w))
        marker_robot = np.asarray(xy, float) + self.bias          # vị trí thật của marker, hệ robot
        self.shift = np.asarray(xy, float) - marker_robot         # vật từ tâm marker tới tâm kẹp
        return {k: float(xy[k]) for k in self.axes}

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
        if "đẩy lệch" in prompt:
            return f"{s.shift[0]:.1f} {s.shift[1]:.1f}"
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


def test_home_and_clear_before_asking_to_measure():
    s = FakeSession((0, 0))
    seen = []
    base = asker(s)

    def ask(p):
        if "đẩy lệch" in p:
            seen.append([x[0] for x in s.log[-3:]])
        return base(p)
    cg.run({40: MARKS[40]}, session=s, ask=ask)
    assert seen == [["grip", "home", "clear"]]


def test_one_axis_only():
    s = FakeSession((1.0, 2.0), axes=(1,))
    got = cg.run({41: (525.0, 445.0)}, session=s, ask=asker(s))
    assert math.isnan(got[0].err[0]) and got[0].err[1] == pytest.approx(2.0)
    assert cg.common_offset([g.err for g in got]) == (None, None)


def test_unreachable_marker_is_skipped():
    s = FakeSession((0, 0), axes=())
    assert cg.run(MARKS, session=s, ask=asker(s)) == []
    assert sum(x[0] == "grip" for x in s.log) == 3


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
    s.grip_marker = boom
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
