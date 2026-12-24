"""hmi_gateway: lệnh nào từ Unity cũng có câu trả lời; điều kiện chế độ, bận, dừng, tạm dừng; tiến trình gắp thả."""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot7dof_bridge import hmi_gateway as hg  # noqa: E402
from robot7dof_bridge import kin  # noqa: E402
from robot7dof_bridge.pick_safety import Stopped  # noqa: E402


class Robot:
    def __init__(self):
        self.bad, self.err, self.cyc, self.ran, self.pauses, self.on_end, self.want = None, None, False, [], [], None, "7"
        self.own = True

    def ready(self):
        if isinstance(self.bad, Exception):
            raise self.bad
        return self.bad

    def run(self, cmd, d):
        self.ran.append(cmd)
        if self.err:
            raise self.err

    def start(self, on_end):
        self.cyc, self.on_end = True, on_end

    def cycle_active(self):
        return self.cyc

    def abort(self):
        return self.own

    def set_pause(self, b):
        self.pauses.append(b)

    def pick(self, ref, ok):
        return ref == self.want


@pytest.fixture
def g():
    r, out, jobs = Robot(), [], []
    c = hg.Core(r, out.append, jobs.append)
    n = [0]

    def do(cmd, work=True, **kw):
        n[0] += 1
        out.clear()
        c.handle(json.dumps(dict(id=kw.pop("id", f"u{n[0]}"), cmd=cmd, **kw)))
        while work and jobs:
            jobs.pop(0)()
        return [(x["state"], x["code"]) for x in out]
    return c, r, out, jobs, do


Q0 = [0.0] * 7


def test_manual_only_in_manual_and_start_only_in_auto(g):
    c, r, out, jobs, do = g
    assert do("FK", q=Q0) == [("REJECTED", "MODE")] and not r.ran
    assert do("MODE_MANUAL") == [("DONE", "")] and c.status()["mode"] == "MANUAL"
    assert do("FK", q=Q0) == [("ACCEPTED", ""), ("DONE", "")] and r.ran == ["FK"]
    assert do("START") == [("REJECTED", "MODE")]


@pytest.mark.parametrize("bad,code", [("robot chưa homing", "NOT_HOMED"), (Stopped("đã nhận lệnh STOP"), "STOPPED")])
def test_not_ready_is_rejected_with_reason(g, bad, code):
    c, r, out, jobs, do = g
    r.bad = bad
    assert do("HOME") == [("REJECTED", code)] and not r.ran and c.status()["job"] == ""
    assert do("RESET") == [("ACCEPTED", ""), ("DONE", "")]                # RESET không cần robot sẵn sàng


@pytest.mark.parametrize("err,code", [(hg.Refuse("NO_IK"), "NO_IK"), (Stopped("STOP"), "STOPPED"), (RuntimeError("lạ"), "OTHER")])
def test_failure_always_replied_and_job_released(g, err, code):
    c, r, out, jobs, do = g
    r.err = err
    res = do("HOME")
    assert res[0] == ("ACCEPTED", "") and res[-1][0] in ("FAILED", "REJECTED") and res[-1][1] == code
    s = c.status()
    assert s["job"] == "" and s["last_code"] == code and s["last_cmd"] == "HOME"
    r.err = None
    assert do("HOME")[-1] == ("DONE", "")


def test_busy_and_resend_same_id(g):
    c, r, out, jobs, do = g
    assert do("HOME", work=False, id="a") == [] and c.status()["job"] == "HOME"
    assert do("HOME", work=False, id="b") == [("REJECTED", "BUSY")]
    jobs.pop(0)()
    assert do("HOME", id="a") == [("DONE", "")] and r.ran == ["HOME"]      # gửi lại: trả lời lại, không chạy lần hai


def test_joint_limits_and_bad_numbers(g):
    c, r, out, jobs, do = g
    do("MODE_MANUAL")
    q = list(Q0)
    q[1] = math.degrees(kin.Q_MAX[1]) + 1
    assert do("FK", q=q) == [("REJECTED", "JOINT_LIMIT")] and out[0]["detail"] == f"J2: {math.degrees(kin.Q_MIN[1]):.0f}° đến {math.degrees(kin.Q_MAX[1]):.0f}°"
    q[1] = math.degrees(kin.Q_MAX[1]) + 0.05                              # sai số làm tròn của Unity
    assert do("FK", q=q)[-1] == ("DONE", "")
    assert (hg.joint_target(np.degrees(kin.Q_MAX)) < kin.Q_MAX).all()
    for bad in (dict(), dict(q=[0] * 6), dict(q=["a"] * 7), dict(q=[float("nan")] * 7)):
        assert do("FK", **bad) == [("REJECTED", "CONFIG")]
    assert do("IK", xyz=[1, 2, 3], rpy=[0]) == [("REJECTED", "CONFIG")] and c.status()["job"] == ""


def test_cycle_pause_and_end(g):
    c, r, out, jobs, do = g
    assert do("PAUSE") == [("REJECTED", "NO_CYCLE")]
    assert do("START") == [("ACCEPTED", "")] and c.status()["cycle"]
    for cmd in ("START", "HOME", "MODE_MANUAL"):
        assert do(cmd) == [("REJECTED", "CYCLE")]
    assert do("PAUSE") == [("DONE", "")] and c.status()["paused"]
    r.cyc = False
    out.clear()
    r.on_end(False, "STOPPED", "", True)
    assert out[-1]["cmd"] == "START" and out[-1]["state"] == "FAILED" and out[-1]["quiet"]
    assert not c.status()["paused"] and r.pauses[-1] is False


def test_abort_only_own_running_cycle(g):
    c, r, out, jobs, do = g
    assert do("ABORT") == [("REJECTED", "NO_CYCLE")]
    r.cyc = True
    assert do("ABORT") == [("DONE", "")]
    r.own = False
    assert do("ABORT") == [("REJECTED", "EXTERNAL")]


def test_stale_pause_released_when_external_cycle_ends(g):
    c, r, out, jobs, do = g
    r.cyc = True
    do("PAUSE")
    assert c.status()["paused"]
    r.cyc = False                                                         # pick_place chạy từ terminal bị Ctrl+C
    assert not c.status()["paused"] and r.pauses[-1] is False


def test_pick_answer_unknown_and_garbage(g):
    c, r, out, jobs, do = g
    assert do("PICK_OK", ref="7") == [("DONE", "")] and do("PICK_SKIP", ref="6") == [("REJECTED", "PICK_EXPIRED")]
    assert do("NHAY") == [("REJECTED", "UNSUPPORTED")]
    out.clear()
    for x in ("hỏng", "[]", "{}", '{"id": 1}'):
        c.handle(x)
    assert out == []


def run_cycle(tmp_path, monkeypatch, body, args="", saw=False):
    (tmp_path / "robot7dof_bridge").mkdir()
    (tmp_path / "robot7dof_bridge" / "__init__.py").write_text("")
    (tmp_path / "robot7dof_bridge" / "pick_loop.py").write_text(body)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    monkeypatch.chdir(tmp_path)
    got, cy = [], hg.Cycle(args, tmp_path / "log", lambda t0: saw)
    cy.start(lambda *a: got.append(a))
    t = time.time()
    while not got and time.time() - t < 10:
        time.sleep(0.02)
    return got[0], cy


@pytest.mark.parametrize("body,ok,code", [
    ("print('xong')", True, ""),
    ("import sys; print('DỪNG: không có nghiệm IK cho vật'); sys.exit(1)", False, None),
    ("import sys; sys.exit(3)", False, "STOPPED"),
    ("import sys; sys.exit(2)", False, "CONFIG")])
def test_cycle_process_result(tmp_path, monkeypatch, body, ok, code):
    r, cy = run_cycle(tmp_path, monkeypatch, body, saw=True)
    assert r[0] is ok and not cy.running() and (code is None or r[1] == code)
    if not ok:
        assert r[2] and r[3] is True


def test_cycle_process_abort(tmp_path, monkeypatch):
    (tmp_path / "robot7dof_bridge").mkdir()
    (tmp_path / "robot7dof_bridge" / "__init__.py").write_text("")
    (tmp_path / "robot7dof_bridge" / "pick_loop.py").write_text("import time\nprint('x', flush=True)\ntime.sleep(30)")
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    monkeypatch.chdir(tmp_path)
    got, cy = [], hg.Cycle("", tmp_path / "log", lambda t0: False)
    assert cy.abort() is False
    cy.start(lambda *a: got.append(a))
    time.sleep(1.0)
    assert cy.abort() is True
    t = time.time()
    while not got and time.time() - t < 5:
        time.sleep(0.02)
    assert got[0][:2] == (False, "CANCELLED") and got[0][3] is True and not cy.running()


def test_cycle_bad_args(tmp_path):
    with pytest.raises(hg.Refuse) as e:
        hg.Cycle('--x "', tmp_path, lambda t: False).start(None)
    assert e.value.code == "CONFIG"
