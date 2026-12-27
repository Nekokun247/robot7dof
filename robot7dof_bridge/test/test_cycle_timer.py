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


# hệ giả định: (trễ trước, thời lượng quỹ đạo, trễ sau); bước tay kẹp không có quỹ đạo
REAL = dict(open=(0.7, None, 0), approach=(1.0, 5.0, 0.9), descend=(0.3, 3.0, 0.9), close=(1.0, None, 0), lift=(0.2, 3.0, 0.9),
            carry=(0.8, 4.0, 0.9), lower=(0.3, 3.0, 0.9), release=(0.9, None, 0), retreat=(0.2, 3.0, 0.9), home=(0.5, 4.0, 0.9))


def total(scale=1.0):
    return sum(a + (p or 0) * scale + b for a, p, b in REAL.values())


def cycle(t, c, mode="sim|cbf|ompl+cbf|-|0.5|0.2", scale=1.0, fail_at=None, each=None, **kw):
    """Như pick_place: đường gắp biết trước khi rời chỗ, đường thả chỉ biết lúc kẹp vật."""
    t.begin("cube", mode, **kw)
    for k, (pre, plan, post) in REAL.items():
        t.stage(k)
        for ahead in dict(approach=("approach", "descend", "lift"), close=("carry", "lower", "retreat", "home")).get(k, ()):
            t.plan_ahead(ahead, REAL[ahead][1] * scale)
        c.t += pre
        if k == fail_at:
            t.end(False, "va chạm")
            return
        if plan:
            t.motion_begin(plan * scale)
            for _ in range(10):
                c.t += (plan * scale + post) / 10
                if each:
                    each(k)
            t.motion_end()
    t.end(True)


@pytest.fixture
def tm(tmp_path):
    c = Clock()
    c.t = 100.0
    return ct.CycleTimer(tmp_path / "a" / "cycles.jsonl", c), c


def test_no_number_until_paths_known(tm):
    """Chưa có đường tới chỗ thả thì không có dự tính cả chu trình; bước nào có đường thì có dự tính bước đó."""
    t, c = tm
    t.begin("cube", "m")
    d = t.snapshot()
    assert d["est0"] == -1.0 == d["remain"] and d["stages"][1]["est"] == -1.0
    t.stage("approach")
    for k in ("approach", "descend", "lift"):
        t.plan_ahead(k, 3.0)
    d = t.snapshot()
    assert d["est0"] == -1.0 == d["remain"] and d["stages"][2]["est"] > 3.0 and d["stages"][5]["est"] == -1.0
    t.stage("close")
    for k in ("carry", "lower", "retreat", "home"):
        t.plan_ahead(k, 3.0)
    d = t.snapshot()
    assert d["est0"] > 0 and d["remain"] > 0 and all(s["est"] > 0 for s in d["stages"])


def test_different_run_is_predicted_from_its_own_path(tm):
    """Điểm chính: lần chạy trước ngắn, lần này quỹ đạo dài gấp đôi. Dự tính theo quỹ đạo lần này, không theo lần trước."""
    t, c = tm
    for sc in (1.0, 0.5, 1.0):
        cycle(t, c, scale=sc, task="A|cube")
    cycle(t, c, scale=2.0, task="B|chai")
    d = t.snapshot()
    assert d["elapsed"] == pytest.approx(total(2.0), abs=0.05) and d["est0"] == pytest.approx(d["elapsed"], abs=0.3)


def test_remaining_counts_down(tm):
    t, c = tm
    cycle(t, c)
    start, err = c.t, []

    def each(k):
        r = t.snapshot()["remain"]
        if r >= 0:
            err.append(r - (total(1.7) - (c.t - start)))
    cycle(t, c, scale=1.7, each=each)
    assert len(err) >= 50 and max(abs(e) for e in err) < 0.15


def test_better_path_updates_step_until_it_moves(tm):
    t, _ = tm
    t.begin("cube", "m")
    t.stage("approach")
    t.plan_ahead("approach", 2.0)
    a = t.snapshot()["stages"][1]["est"]
    t.plan_ahead("approach", 5.0)
    assert t.snapshot()["stages"][1]["est"] == pytest.approx(a + 3.0, abs=0.11)
    t.motion_begin(4.0)
    t.plan_ahead("approach", 50.0)
    assert t.snapshot()["stages"][1]["est"] == pytest.approx(4.0 + 0.77, abs=0.06)       # đã chạy: bỏ phần chờ đoán trước


def test_overrun_never_negative_and_retry_accumulates(tm):
    t, c = tm
    t.begin("cube", "m")
    t.stage("approach")
    for k in ct.KEYS[2:]:
        t.plan_ahead(k, 1.0)
    t.motion_begin(2.0)
    c.t += 50
    assert t.snapshot()["remain"] > 0
    t.motion_end(), t.motion_begin(3.0)
    c.t += 3
    t.stage("approach")                                    # gọi lại cùng bước: không tạo bước mới
    t.stage("descend")
    assert t.actual["approach"] == 53 and t.plan_s["approach"] == 5.0 and t.move_s["approach"] == 53 and t.n_motion["approach"] == 2


def test_lags_learned_across_tasks_not_from_failed_paused_or_other_robot(tm):
    t, c = tm
    cycle(t, c, fail_at="carry")
    assert t.snapshot()["state"] == "FAIL" and t.snapshot()["why"] == "va chạm" and t.snapshot()["stages"][-1]["act"] == -1.0
    cycle(t, c, learn=False)
    cycle(t, c, mode="real|cbf|ompl+cbf|-|0.5|0.2")
    sim = "sim|cbf|ompl+cbf|-|0.3|0.1"
    assert ct.load_lags(t.path, sim)["lift"] == []
    cycle(t, c, task="A")
    assert ct.load_lags(t.path, sim)["lift"] == [(pytest.approx(0.2, abs=.01), pytest.approx(0.9, abs=.01))]      # tốc độ khác vẫn dùng được
    assert ct.cal_key("sim|cbf|x|tt0.3|1|1") != ct.cal_key(sim)
    t.begin("cube", sim)
    t.pause(True)
    assert t.snapshot()["paused"] and t.snapshot()["interrupted"] and not t.learn


def test_home_fine_adjust_still_calibrates(tm):
    """Robot thật thường có thêm đoạn chỉnh cuối về 0 (chuyển động thứ hai): vẫn phải học được trễ của bước Về 0."""
    t, c = tm
    t.begin("cube", "real")
    t.stage("home")
    t.motion_begin(4.0)
    c.t += 5.0
    t.motion_end()
    t.motion_begin(1.0)
    c.t += 1.5
    t.motion_end()
    t.end(True)
    assert ct.load_lags(t.path, "real")["home"] == [(0.0, 2.5)]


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
    assert t.snapshot()["state"] == "RUN" and t.pre["open"] == ct.STAGES[0][2]


def test_json_has_no_null(tm):
    t, c = tm
    assert "null" not in json.dumps(t.snapshot())
    t.detecting(2, 5)
    c.t += 3
    d = t.snapshot()
    assert d["state"] == "DETECT" and d["elapsed"] == 3.0 and d["run"] == 2 and "null" not in json.dumps(d)
    seen = []
    cycle(t, c, each=lambda _k: seen.append(json.dumps(t.snapshot())))
    assert seen and not any("null" in x for x in seen + [json.dumps(t.snapshot())])
