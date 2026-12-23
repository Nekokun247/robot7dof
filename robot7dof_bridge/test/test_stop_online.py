"""stop_online: phần đánh giá phải phân biệt được dừng thật, chạy lùi lại sau khi dừng (lỗi 24/12), và không dừng."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
from stop_online import StopJudge, StopTrigger                                    # noqa: E402


def play(after):
    """after(t): góc J1 theo thời gian sau STOP; 50 mẫu/s, nhiễu đọc ±0.02°."""
    j = StopJudge()
    j.feed(-0.02, [0] * 7)
    j.stop(0.0, [10.0] * 7)
    for k in range(1, 501):
        t = k * 0.02
        q = [10.0 + 0.02 * (-1) ** k] * 7
        q[0] += after(t)
        j.feed(t, q)
    return j.verdict(10.0) + (j,)


def test_clean_stop():
    ok, txt, j = play(lambda t: 1.2 * min(1.0, t / 0.2))
    assert ok and 1.1 < j.travel < 1.3 and 0.1 < j.t_still < 0.4, txt


def test_robot_moves_again_after_stop():
    ok, txt, _ = play(lambda t: 1.0 if t < 4 else 1.0 - 5.0 * (t - 4))      # dừng rồi 4 s sau tự chạy lùi
    assert not ok and "xê dịch" in txt


def test_never_stops_and_slow_creep():
    assert not play(lambda t: 8.0 * t)[0]
    assert not play(lambda t: 1.0 + 0.2 * t)[0]                              # trôi chậm 0.2 °/s: 2° sau 10 s


def test_trigger_picks_the_requested_segment_once():
    """Đoạn: 1.0 s, 0.3 s (quá ngắn, không tính), 1.0 s, 1.0 s; nghỉ 0.5 s ở giữa."""
    segs, t = [], 0.0
    for d in (1.0, 0.3, 1.0, 1.0):
        segs.append((t, t + d))
        t += d + 0.5
    for seg, start in ((1, segs[0][0]), (2, segs[2][0]), (3, segs[3][0]), (4, None)):
        tr = StopTrigger(seg, 0.5)
        hits = [k * 0.02 for k in range(int(t / 0.02)) if tr.feed(k * 0.02, any(a <= k * 0.02 < b for a, b in segs))]
        assert (hits == []) if start is None else (len(hits) == 1 and 0.48 < hits[0] - start < 0.55), (seg, hits)
