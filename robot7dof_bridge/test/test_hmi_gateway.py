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

    def presets(self):
        return ["Nền", "Camera"]

    def start(self, on_end, d):
        self.cyc, self.on_end, self.asked = True, on_end, (d["preset"], d["runs"])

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


def run_cycle(tmp_path, monkeypatch, body, saw=False):
    (tmp_path / "robot7dof_bridge").mkdir()
    (tmp_path / "robot7dof_bridge" / "__init__.py").write_text("")
    (tmp_path / "robot7dof_bridge" / "pick_loop.py").write_text(body)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    monkeypatch.chdir(tmp_path)
    got, cy = [], hg.Cycle(tmp_path / "log", lambda t0: saw)
    cy.start([], lambda *a: got.append(a))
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
    got, cy = [], hg.Cycle(tmp_path / "log", lambda t0: False)
    assert cy.abort() is False
    cy.start([], lambda *a: got.append(a))
    time.sleep(1.0)
    assert cy.abort() is True
    t = time.time()
    while not got and time.time() - t < 5:
        time.sleep(0.02)
    assert got[0][:2] == (False, "CANCELLED") and got[0][3] is True and not cy.running()


def test_start_picks_preset_and_runs(g):
    c, r, out, jobs, do = g
    assert c.status()["presets"] == ["Nền", "Camera"]
    for kw, want in ((dict(), ("Nền", None)), (dict(preset="", runs=0), ("Nền", None)), (dict(preset="Camera", runs=3), ("Camera", 3))):
        assert do("START", **kw) == [("ACCEPTED", "")] and r.asked == want
        r.cyc = False
    for kw in (dict(preset="Lạ"), dict(runs=51), dict(runs=-1), dict(runs="2"), dict(runs=True)):
        assert do("START", **kw) == [("REJECTED", "CONFIG")] and not r.cyc


def test_presets_from_config():
    ok, bad = hg.parse_presets(["A | --scene S01", "A | --scene S02", "không có dấu", 'B | --x "', "C |", " D |--from-yolo -n 4 "], "-n 2 --scene X")
    assert ok == [("Cấu hình riêng", ["-n", "2", "--scene", "X"]), ("A", ["--scene", "S01"]), ("D", ["--from-yolo", "-n", "4"])] and len(bad) == 4
    assert hg.with_runs(["--from-yolo", "-n", "4"], None) == ["-n", "4", "--from-yolo"]
    assert hg.with_runs(["--from-yolo", "-n", "4"], 2) == ["-n", "2", "--from-yolo"] and hg.with_runs(["--scene", "X"], None)[:2] == ["-n", "1"]


def test_shipped_presets_are_valid():
    """Mọi chế độ chạy giao kèm phải có thật: kịch bản tồn tại, tham số pick_place đọc được."""
    import yaml
    root = Path(__file__).resolve().parents[1]
    prm = yaml.safe_load((root / "config" / "hmi.yaml").read_text(encoding="utf-8"))["hmi_gateway"]["ros__parameters"]
    ok, bad = hg.parse_presets(prm["cycle_presets"], prm["cycle_args"])
    src = (root / "robot7dof_bridge" / "pick_place.py").read_text(encoding="utf-8")
    assert len(ok) >= 5 and not bad and ok[0][1] == ["--scene", "D01_ban_tinh"]
    for name, a in ok:
        assert len(name) <= 28, name                                      # vừa ô chọn trên màn hình
        for i, x in enumerate(a):
            assert not x.startswith("--") or f'"{x}"' in src, x
            assert x != "--scene" or (root / "config" / "scenes" / f"{a[i + 1]}.yaml").exists()


# ---------------------------------------------------------------- xem trước tư thế đích
class Arm:
    def __init__(self):
        self.q, self.n_ik, self.ok, self.b = np.zeros(7), 0, True, ""

    def busy(self):
        return self.b

    def limits(self, d):
        return hg.joint_target(hg.numbers(d, "q", 7))

    def pose(self, d):
        return hg.numbers(d, "xyz", 3), hg.numbers(d, "rpy", 3)

    def arm_q(self):
        return self.q.copy()

    def ik(self, xyz, rpy):
        self.n_ik += 1
        return None if xyz[0] > 900 else np.full(7, 0.1 * self.n_ik)

    def check(self, q):
        return self.ok, "" if self.ok else "link3 chạm wall", 0.042 if self.ok else None

    def links(self, q):
        return [("link1", (0.1, 0.2, 0.3), (0, 0, 0, 1))]


def test_preview():
    from robot7dof_bridge.hmi_preview import Preview
    a = Arm()
    p = Preview(a, None, hg.Refuse)
    r = p.answer(dict(id="1", kind="FK", q=[10.0] * 7))
    assert r["ok"] and r["q"] == [10.0] * 7 and r["d_mm"] == 42.0 and r["links"] == [dict(n="link1", p=[0.1, 0.2, 0.3], r=[0.0, 0.0, 0.0, 1.0])]
    a.ok = False
    r = p.answer(dict(id="2", kind="FK", q=[10.0] * 7))
    assert not r["ok"] and r["code"] == "GOAL_COLLISION" and r["detail"] == "link3 – wall" and r["links"] and r["d_mm"] == -1.0
    assert p.answer(dict(id="3", kind="FK", q=[500.0] * 7))["code"] == "JOINT_LIMIT"
    assert p.answer(dict(id="4", kind="IK", xyz=[1000, 0, 0], rpy=[0, 0, 0]))["code"] == "NO_IK"
    a.b = "BUSY"
    r = p.answer(dict(id="5", kind="FK", q=[0.0] * 7))
    assert r["code"] == "BUSY" and not r["links"]
    a.b, a.links = "", lambda q: 1 / 0
    assert p.answer(dict(id="6", kind="FK", q=[0.0] * 7))["code"] == "SOFTWARE"


def test_ik_goes_to_the_previewed_solution():
    from robot7dof_bridge.hmi_preview import Preview
    a = Arm()
    p = Preview(a, None, hg.Refuse)
    d = dict(id="1", kind="IK", xyz=[300, 100, 200], rpy=[180, 0, 0])
    q = p.answer(d)["q"]
    assert p.answer(d)["q"] == q and a.n_ik == 1                           # xem lại cùng đích: không nhảy sang nhánh khác
    assert np.allclose(np.degrees(p.recall([300, 100, 200], [180, 0, 0])), q, atol=0.01)
    assert p.recall([300, 100, 201], [180, 0, 0]) is None
    a.q[2] = 0.1                                                          # robot đã rời chỗ
    assert p.recall([300, 100, 200], [180, 0, 0]) is None


def test_preview_keeps_only_the_newest_request():
    import threading
    from robot7dof_bridge.hmi_preview import Preview
    a, out = Arm(), []
    p = Preview(a, out.append, hg.Refuse)
    for x in ("hỏng", "[]", '{"id": 1}'):
        p.ask(x)
    assert p.slot is None
    for k in range(20):
        p.ask(json.dumps(dict(id=k, kind="FK", q=[0.0] * 7)))
    threading.Thread(target=p.loop, daemon=True).start()
    time.sleep(0.2)
    assert [r["id"] for r in out] == ["19"]
