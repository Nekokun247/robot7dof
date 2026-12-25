"""McuLink và ClearWait của vòng điều khiển trực tuyến: đếm điểm trong bộ đệm MCU, đồng bộ lại khi tầng giám sát ghi đè, chờ vật cản đi."""
import numpy as np
import pytest

from robot7dof_bridge import online_exec as oe


class Clock:
    def __init__(self):
        self.t = 100.0

    def perf_counter(self):
        return self.t

    def time(self):
        return self.t


@pytest.fixture
def clock(monkeypatch):
    c = Clock()
    monkeypatch.setattr(oe, "time", c)
    return c


def test_fills_buffer_then_one_point_per_tick(clock):
    ln = oe.McuLink(0.01, lead0=0)
    assert ln.to_make(ln.lead()) == min(oe.MAX_BURST, oe.LEAD_TARGET)
    for _ in range(oe.LEAD_TARGET):
        ln.push(np.zeros(7))
    assert ln.to_make(ln.lead()) == 0
    clock.t += 0.009
    assert ln.to_make(ln.lead()) == 1


def test_lead_counts_points_sent_after_the_report(clock):
    ln = oe.McuLink(0.01, lead0=0)
    ks = [ln.push(np.zeros(7)) for _ in range(6)]
    assert ln.on_state({"seq": ks[2], "lead": 3, "mode": "go"}) == (False, None, None)
    assert ln.lead() == pytest.approx(6) and sorted(ln.sent) == ks[3:]
    clock.t += 0.02
    assert ln.lead() == pytest.approx(4)


def test_override_error_and_stop(clock):
    ln = oe.McuLink(0.01, lead0=0)
    a, b, c = (ln.push(np.full(7, 0.1)) for _ in range(3))
    _, _, shift = ln.on_state({"seq": a, "lead": 1, "override": True, "q_sent": [0.08] * 7})
    assert np.allclose(shift, -0.02) and ln.n_override == 1
    assert ln.on_state({"seq": a, "lead": 1, "override": True, "q_sent": [0.08] * 7})[2] is None     # tin cũ không đồng bộ lần hai
    assert ln.on_state({"seq": b, "mode": "stop"})[0]
    assert ln.on_state({"seq": c, "ok": False, "err": "vượt giới hạn"})[1] == "vượt giới hạn"


def test_silent_bridge_stops_sending(clock):
    ln = oe.McuLink(0.01, lead0=0)
    ln.push(np.zeros(7))
    clock.t += oe.KEEPALIVE_S + 0.01
    assert ln.to_make(99) == 1
    clock.t += oe.SILENT_HOLD_S
    assert ln.to_make(-99) == 0


def test_clear_wait():
    w = oe.ClearWait()
    assert not w.active
    w.start(0.0)
    assert not w.over(0.1, near=False) and not w.over(0.5, near=False) and w.over(0.7, near=False)
    w.start(0.0)
    assert not w.over(0.1, near=False) and not w.over(0.5, near=True) and not w.over(0.7, near=False)    # vật quay lại: đếm lại từ đầu
    assert w.over(oe.CLEAR_WAIT_S + 0.01, near=True)
