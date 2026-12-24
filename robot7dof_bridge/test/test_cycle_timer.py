"""Đồng hồ chu trình gắp thả: dự tính / thực tế, lịch sử, không bao giờ ném lỗi ra ngoài."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot7dof_bridge import cycle_timer as ct  # noqa: E402


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


# thời gian thật giả định của từng bước: (phần ngoài chuyển động, thời lượng quỹ đạo, tỉ số thực tế / thời lượng)
REAL = dict(open=(0.7, None, 0), approach=(1.0, 5.0, 1.2), descend=(0.3, 3.0, 1.2), close=(1.0, None, 0), lift=(0.2, 3.0, 1.2),
            carry=(0.8, 4.0, 1.2), lower=(0.3, 3.0, 1.2), release=(0.9, None, 0), retreat=(0.2, 3.0, 1.2), home=(0.5, 4.0, 1.2))
TOTAL = sum(o + (p or 0) * r for o, p, r in REAL.values())


def cycle(t, c, mode="sim|cbf", scale=1.0, fail_at=None, each=None, **kw):
    t.begin("cube", mode, **kw)
    for k, (over, plan, ratio) in REAL.items():
        t.stage(k)
        if k == "approach":
            t.plan_ahead("descend", 3.0 * scale), t.plan_ahead("lift", 3.0 * scale)
        c.t += over
        if k == fail_at:
            t.end(False, "va chạm")
            return
        if plan:
            t.motion_begin(plan * scale)
            for _ in range(10):
                c.t += plan * scale * ratio / 10
                if each:
                    each(k)
            t.motion_end()
    t.end(True)


@pytest.fixture
def tm(tmp_path):
    c = Clock()
    c.t = 100.0
    return ct.CycleTimer(tmp_path / "a" / "cycles.jsonl", c), c


def test_first_run_uses_defaults_then_history(tm):
    t, c = tm
    cycle(t, c)
    d = t.snapshot()
    assert d["state"] == "DONE" and d["basis"] == "default" and d["hist_n"] == 0 and d["avg"] == -1.0
    assert d["elapsed"] == pytest.approx(TOTAL, abs=0.02) and d["est0"] == pytest.approx(sum(s[2] for s in ct.STAGES), abs=0.1)
    assert [round(s["act"], 1) for s in d["stages"]] == [round(o + (p or 0) * r, 1) for o, p, r in REAL.values()]
    t.begin("cube", "sim|cbf")
    d = t.snapshot()
    assert d["basis"] == "history" and d["hist_n"] == 1 and d["est0"] == pytest.approx(TOTAL, abs=0.1) == d["remain"]
    assert t.ratio == pytest.approx(1.2, abs=0.01)


def test_remaining_counts_down_exactly_when_model_fits(tm):
    t, c = tm
    cycle(t, c)
    start, err = c.t, []
    cycle(t, c, each=lambda _k: err.append(t.snapshot()["remain"] - (TOTAL - (c.t - start))))
    assert max(abs(e) for e in err) < 0.15


def test_plan_known_early_corrects_estimate(tm):
    """Vật xa hơn lần trước: quỹ đạo dài gấp đôi -> 'còn lại' phải tăng ngay khi có đường, est0 thì giữ nguyên."""
    t, c = tm
    cycle(t, c)
    t.begin("cube", "sim|cbf")
    t.stage("open")
    e0, r0 = t.snapshot()["est0"], t.snapshot()["remain"]
    t.plan_ahead("descend", 6.0)
    d = t.snapshot()
    assert d["est0"] == e0 and d["remain"] - r0 == pytest.approx(3.6, abs=0.11)


def test_overrun_never_negative_and_retry_accumulates(tm):
    t, c = tm
    t.begin("cube", "m")
    t.stage("approach")
    t.motion_begin(2.0)
    c.t += 50
    assert t.snapshot()["remain"] > 0
    t.motion_end(), t.motion_begin(3.0)
    c.t += 3
    t.stage("approach")                                    # gọi lại cùng bước: không tạo bước mới
    t.stage("descend")
    assert t.actual["approach"] == 53 and t.plan_s["approach"] == 5.0 and t.move_s["approach"] == 53 and t.n_motion["approach"] == 2


def test_failed_step_mode_and_other_mode_not_learned(tm):
    t, c = tm
    cycle(t, c, fail_at="carry")
    assert t.snapshot()["state"] == "FAIL" and t.snapshot()["why"] == "va chạm" and t.snapshot()["stages"][-1]["act"] == -1.0
    cycle(t, c, learn=False)
    cycle(t, c, mode="real|cbf")
    t.begin("cube", "sim|cbf")
    assert t.snapshot()["basis"] == "default"
    assert len(t.path.read_text(encoding="utf-8").splitlines()) == 3


def test_speed_scales_defaults(tm):
    t, _ = tm
    t.begin("cube", "m", speed=0.5, speed_slow=0.2)
    a = t.snapshot()["est0"]
    t.begin("cube", "m", speed=0.25, speed_slow=0.1)
    assert t.snapshot()["est0"] > 1.6 * a


def test_never_raises(tm, tmp_path):
    t, c = tm
    t.path = Path("/proc/khong/ghi/duoc.jsonl")
    cycle(t, c)
    assert t.snapshot()["state"] == "DONE" and "end" in t.last_error
    for f in (t.stage, t.motion_begin, t.end):
        f(object())
    t.motion_end()
    t.plan_ahead("descend", None)
    bad = tmp_path / "b.jsonl"
    bad.write_text('{"ok": true, "mode": "m", "stages": {"open": {}}, "act": 1}\n{hỏng\n[]\n1\n', encoding="utf-8")
    t.path = bad
    t.begin("x", "m")                                      # dòng thiếu trường: không được làm vỡ chu trình
    t.stage("open")
    assert t.snapshot()["state"] == "RUN" and t.snapshot()["basis"] == "default"


def test_json_has_no_null(tm):
    t, c = tm
    assert "null" not in json.dumps(t.snapshot())
    t.detecting(2, 5)
    c.t += 3
    d = t.snapshot()
    assert d["state"] == "DETECT" and d["elapsed"] == 3.0 and d["run"] == 2 and "null" not in json.dumps(d)
    cycle(t, c, each=lambda _k: json.dumps(t.snapshot()).index("null") if "null" in json.dumps(t.snapshot()) else None)
    assert "null" not in json.dumps(t.snapshot())


def test_history_is_per_task_and_pause_not_learned(tm):
    t, c = tm
    cycle(t, c, task="D01|cube")
    t.begin("cube", "sim|cbf", task="D02|cube")
    assert t.snapshot()["basis"] == "default"                            # kịch bản khác: không lấy số của D01
    t.end(False, "x")
    t.begin("cube", "sim|cbf", task="D01|cube")
    assert t.snapshot()["hist_n"] == 1
    t.pause(True)
    assert t.snapshot()["paused"] and t.snapshot()["interrupted"]
    t.pause(False)
    t.stage("open")
    t.end(True)
    t.begin("cube", "sim|cbf", task="D01|cube")
    assert t.snapshot()["hist_n"] == 1 and not t.snapshot()["paused"]
