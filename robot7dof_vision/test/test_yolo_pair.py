"""Ghép ảnh màu với độ sâu chụp cùng lúc, dù độ sâu tới muộn (lọc + căn)."""
import pytest

from robot7dof_vision.frame_schedule import FramePairer  # noqa: E402


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def make():
    c = Clock()
    return FramePairer(clock=c), c


@pytest.mark.parametrize("fps, delay", [(8.0, 0.05), (9.4, 0.08), (8.0, 0.55), (30.0, 0.30)])
def test_every_depth_gets_its_own_color(fps, delay):
    """Cách cũ (chạy khi ảnh màu tới) hỏng hết ở 8 khung/s: khung độ sâu có sẵn luôn là khung trước."""
    p, clk = make()
    ev = sorted([(i / fps, "c", i) for i in range(40)] + [(i / fps + delay, "d", i) for i in range(40)])
    got = []
    for t, kind, i in ev:
        clk.t = 100.0 + t
        (p.add_color if kind == "c" else p.add_depth)(i / fps, f"{kind}{i}")
        if kind == "d":
            got.append(p.next(0.12, 0.0))
    assert got == [(f"c{i}", f"d{i}") for i in range(40)]


@pytest.mark.parametrize("fps, late", [(9.4, 0.03), (30.0, 0.09)])
def test_color_later_than_depth(fps, late):
    """Chuẩn hóa màu lâu hơn lọc độ sâu: phải chờ đúng ảnh màu của nó, không bỏ khung, không ghép khung trước."""
    p, clk = make()
    ev = sorted([(i / fps + late, "c", i) for i in range(40)] + [(i / fps, "d", i) for i in range(40)])
    got = []
    for t, kind, i in ev:
        clk.t = 100.0 + t
        (p.add_color if kind == "c" else p.add_depth)(i / fps, f"{kind}{i}")
        r = p.next(0.12, 0.0)
        if r:
            got.append(r)
    assert got == [(f"c{i}", f"d{i}") for i in range(40)]


def test_grace_then_nearest_color():
    p, clk = make()
    p.add_color(1.00, "c")
    p.add_depth(1.05, "d")
    assert p.next(0.12, 0.0) is None
    clk.t += 0.11
    assert p.next(0.12, 0.0) == ("c", "d")


def test_depth_stream_dead_still_returns_color_once():
    p, clk = make()
    p.add_color(1.0, "c1")
    assert p.next(0.12, 0.0) == ("c1", None)                 # chưa từng có độ sâu
    assert p.next(0.12, 0.0) is None                          # không xử lý lại ảnh cũ
    p.add_depth(1.0, "d1")
    p.add_color(1.1, "c2")
    assert p.next(0.12, 0.0) is None  # c1 was published already; no duplicate stamp
    assert p.next(0.12, 0.0) is None                          # độ sâu còn sống: chờ nó, không chạy riêng ảnh màu
    clk.t += 1.0
    assert p.next(0.12, 0.0) is None  # c2 is stale; do not relabel old image
    p.add_color(2.1, "c3")
    assert p.next(0.12, 0.0) == ("c3", None)


def test_too_far_apart_and_clock_step_back():
    p, clk = make()
    p.add_color(5.0, "tuong_lai")
    p.add_color(4.0, "c")                                     # đồng hồ WSL lùi 1 s
    p.add_depth(4.02, "d")
    clk.t += 0.11
    assert p.next(0.12, 0.0) == ("c", "d")
    p.add_depth(4.5, "d2")
    assert p.next(0.12, 0.0) is None
