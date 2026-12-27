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


def brake(v, a, late=0.02):
    """Khớp J1 đang chạy v °/s, lệnh tới sau late giây, hãm đều a °/s²; 50 mẫu/s."""
    j, q0 = StopJudge(), 10.0
    for k in range(-10, 0):
        j.feed(k * 0.02, [q0 + v * k * 0.02] + [0.0] * 6)
    j.stop(0.0, [q0] + [0.0] * 6)
    for k in range(1, 300):
        t = max(0.0, k * 0.02 - late)
        tb = min(t, v / a)
        j.feed(k * 0.02, [q0 + v * min(k * 0.02, late) + v * tb - 0.5 * a * tb * tb] + [0.0] * 6)
    return j


def test_reports_how_hard_the_robot_brakes():
    """Robot 24/12: 22 °/s, đứng sau 20-40 ms, đi thêm 0.45° -> GẮT. Firmware v0.34 hãm 120 °/s² -> êm."""
    j = brake(22, 1500)
    a, k, v = j.decel()
    assert k == 0 and abs(v - 22) < 0.5 and a > 400 and "GẮT" in j.verdict(5)[1]
    j = brake(24, 120)
    a, _, v = j.decel()
    assert 90 < a < 125 and ": êm" in j.verdict(5)[1] and j.verdict(5)[0]
    assert play(lambda t: 0.0)[2].decel() is None                             # không chạy: không có số
