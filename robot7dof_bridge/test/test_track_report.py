"""v0.30: TRAJ_REPORT, hộp đen, tuổi vị trí, thời điểm đo. Không mở UART, không ROS.

Chạy:  python3 -m pytest robot7dof_bridge/test/test_track_report.py"""
import json
import math
import struct
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
if "serial" not in sys.modules:
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.modules["serial"] = types.SimpleNamespace(Serial=None)
import kin  # noqa: E402
import pc_tool as pc  # noqa: E402
import robot_bridge as rb  # noqa: E402
import track_log as tl  # noqa: E402
from mcu_time import JointAligner, McuClock  # noqa: E402


# ------------------------------------------------------------------ đồng hồ
def test_clock_min_filter_drift_and_wrap():
    rng = np.random.default_rng(0)
    c, off = McuClock(wire_s=0.002), 1.7e9
    t0 = pc_wrap = (1 << 32) - 5000                                    # quay vòng 32 bit sau 5 s
    err = []
    for k in range(3000):                                              # 60 s, thạch anh lệch 50 ppm, trễ USB 0..15 ms
        ms = k * 20
        true_pc = off + ms / 1000.0 * (1 + 50e-6)
        rx = true_pc + 0.002 + (rng.uniform(0, 0.015) if rng.random() > 0.1 else 0.0)
        m = c.update(rx, (t0 + ms) % (1 << 32))
        if k > 200:
            err.append(c.to_pc(m) - true_pc)
    assert m == pc_wrap + 2999 * 20
    assert -0.0005 < min(err) and max(err) < 0.003                      # giờ nhận thẳng thì sai tới 17 ms


def test_clock_mcu_reset():
    c = McuClock()
    for k in range(50):
        c.update(100.0 + k * 0.02, 900000 + k * 20)
    m = c.update(105.0, 40)                                            # MCU khởi động lại
    assert m == 40 and abs(c.to_pc(40) - 105.0) < 1e-9


def test_aligner_same_instant_beats_raw():
    f = lambda t, j: (10 + 5 * j) * math.sin(t / 400.0 + j)            # noqa: E731
    a, worst_raw, worst = JointAligner(), 0.0, 0.0
    last = [0] * 6
    for t in range(0, 3000, 20):
        for j in range(6):
            if t % 40 == (0 if j < 3 else 20):                         # nhịp 10 ms của firmware: 3 khớp mỗi nhịp
                last[j] = t - 3 - j
        a.feed(t, [f(x, j) for j, x in enumerate(last)], [t - x for x in last])
        ts, q = a.snapshot()
        if t > 100:
            assert t - 60 <= ts <= t
            worst = max(worst, max(abs(q[j] - f(ts, j)) for j in range(6)))
            worst_raw = max(worst_raw, max(abs(f(last[j], j) - f(t, j)) for j in range(6)))
            v = a.velocity()
            assert max(abs(v[j] - 1000 * (f(last[j] + 1, j) - f(last[j] - 1, j)) / 2) for j in range(6)) < 5.0
    assert worst < 0.05 < worst_raw


def test_aligner_stale_joint_does_not_hold_time_back():
    a = JointAligner()
    a.feed(1000, [1.0] * 6, [5] * 6)
    a.feed(1600, [2.0] * 6, [5, 5, 255, 5, 5, 5])                      # J3 im lặng
    t, q = a.snapshot()
    assert t == 1595 and q[2] == 1.0 and q[0] == 2.0
    assert JointAligner().snapshot() is None


# ------------------------------------------------------------------ giao thức
def rep_bytes(n=7, end=4, dt=20, dur=4300, lag=32, fl=1, dev=12, idx=88):
    p = struct.pack(pc.TRAJ_REPORT_HEAD, 1, n, end, dt, dur, lag, fl)
    for j in range(6):
        p += struct.pack(pc.TRAJ_REPORT_JOINT, 200, 130, dev if j == 2 else 4, 3, -2, min(lag + j, 255), 21, idx)
    return p


def test_parse_report():
    r = pc.parse_traj_report(rep_bytes())
    assert (r["n"], r["done"], r["lag_ms"], r["dur_ms"]) == (7, True, 32, 4300)
    assert r["joints"][2]["max_dev"] == 0.12 and r["joints"][0]["final_err"] == -0.02
    assert pc.parse_traj_report(rep_bytes(lag=255, fl=0))["lag_ms"] is None
    assert pc.parse_traj_report(rep_bytes(end=5, fl=13))["silent"]
    for bad in (b"", rep_bytes()[:-1], b"\x02" + rep_bytes()[1:]):
        with pytest.raises(pc.ProtocolMismatchError):
            pc.parse_traj_report(bad)


def test_telemetry_ages():
    p = bytearray(92)
    p[79], p[84:92] = 4, bytes([1, 2, 3, 4, 5, 255, 40, 7])
    t = pc.parse_telemetry(bytes(p))
    assert t["age_ms"] == [1, 2, 3, 4, 5, 255, 40] and t["cmd_age_ms"] == 7 and t["rec_fault"]
    assert "age_ms" not in pc.parse_telemetry(bytes(p[:84]))           # firmware v0.29


def item(t, q=0):
    return struct.pack(pc.REC_ITEM_FMT, t & 0xFFFFFFFF, 5, 6 | 2 << 4, 3, *([q] * 6 + [pc.REC_NO_CMD]), *[q + 1] * 7, *range(7), 4, 0xFF, 180)


class FakeLink(pc.RobotLink):
    """RobotLink thật (request, rec_download...), chỉ thay cổng UART bằng hàm trả lời như firmware."""

    def __init__(self):
        self.items = [item(0xFFFFFFF0 + 20 * k, k) for k in range(5)]
        self.st, self.why, self.gen, self.lose, self.cleared, self.rep, self.on_event = 2, 6, 3, 0, 0, None, None

    def request(self, name, payload=b"", timeout=0.5):
        if name == "TRAJ_REPORT":
            return ("OK", self.rep) if self.rep else ("ERR_PARAM", b"")
        if name != "REC":
            return "OK", b""
        if payload[0] == 1:
            if self.lose:
                self.lose -= 1
                raise TimeoutError
            k, = struct.unpack_from("<H", payload, 1)
            return "OK", struct.pack("<HB", k, self.gen) + (b"".join(self.items[k:k + 2]) if self.st == 2 else b"")
        if payload[0] == 2:
            self.st, self.cleared = 0, self.cleared + 1
        if payload[0] == 3:
            self.st, self.why = 2, 3
        return "OK", struct.pack(pc.REC_INFO_FMT, 1, self.st, self.why if self.st else 0, 4, 20, 5000, len(self.items), 46, 20, self.gen, 0)


def test_recorder_download_and_csv(tmp_path):
    L = FakeLink()
    L.lose = 2                                                          # mất vài trả lời: hỏi lại
    info, items = L.rec_download()
    assert len(items) == 5 and items[1]["q_meas"][0] == 0.02 and items[0]["q_cmd"][6] is None
    assert pc.rec_reason_text(info) == "driver báo kẹt (J3)"
    pc.write_rec_csv(tmp_path / "r.csv", info, items)
    ln = (tmp_path / "r.csv").read_text(encoding="utf-8").splitlines()
    assert len(ln) == 7 and ln[2].startswith("-36,5,6,RUN,3,") and ln[4].startswith("4,")      # t = 0 lúc sự cố, qua chỗ quay vòng 32 bit
    assert len({x.count(",") for x in ln[1:]}) == 1
    L.st = 0
    with pytest.raises(RuntimeError, match="chưa đóng băng"):
        L.rec_download()


def test_recorder_overwritten_while_reading():
    L = FakeLink()
    orig = L.request

    def req(name, payload=b"", timeout=0.5):
        r = orig(name, payload, timeout)
        if payload[:1] == b"\x01":
            L.gen += 1
        return r
    L.request = req
    with pytest.raises(RuntimeError, match="ghi lại"):
        L.rec_download()


# Do chính firmware (monitor.c, robot.c) tạo ra trong tests/test_motion_sim.c, không gõ tay
G_DONE = bytes.fromhex("010b000414e70c000026019d003d00030001000000261557009d003d00030001000000261656009e003c000300"
                      "01000000261558009d003c00030001000000261555009d003c00040001000000261559009d003c000500020000"
                      "0024156300")
G_INFO = bytes.fromhex("01020100bf1c11000b21110000012e140500")
G_ITEM = bytes.fromhex("5a1c1100e0002608a905a905a905a905a905a905a905af05ae05ae05ae05b205b105a4050201010114132800ff"
                      "b4")
G_TLM = bytes.fromhex("e3751100ff513f3f1c0800008103fc021d0800008103fc021d0800008103fc021e0800008103fc021f08000081"
                      "03fc02210800008103fc02700800006d060807023f00001d0000005c0000007a06000300080706030303030201"
                      "2809")


def test_golden_bytes_from_firmware():
    r = pc.parse_traj_report(G_DONE)
    assert (r["n"], r["done"], r["dt_ms"], r["lag_ms"], r["stall"], r["silent"]) == (11, True, 20, 38, False, False)
    assert all(156 <= x["n"] <= 158 and x["max_raw"] in (0.6, 0.61) for x in r["joints"])
    assert max(x["max_dev"] for x in r["joints"]) == 0.05 and r["joints"][0]["lag_ms"] == 38
    i = pc.parse_rec_info(G_INFO)
    assert (i["state"], i["count"], i["period_ms"], pc.rec_reason_text(i)) == (2, 256, 20, "STOP khi đang chạy")
    assert 1000 <= i["now_ms"] - i["t_ms"] <= 1200
    x = pc.parse_rec_item(G_ITEM)
    assert x["traj"] == 2 and x["state"] == 6 and x["q_cmd"][0] == 14.49 and x["grip_us"] == 1800 and x["stall"] == 0
    assert all(abs(a - b) < 0.1 for a, b in zip(x["q_cmd"][:6], x["q_meas"][:6])) and x["age"][6] == 40
    t = pc.parse_telemetry(G_TLM)
    assert [j["deg"] for j in t["joints"]] == [20.76, 20.77, 20.77, 20.78, 20.79, 20.81]
    assert t["age_ms"] == [3, 3, 3, 3, 2, 1, 40] and t["cmd_age_ms"] == 9 and not t["rec_fault"]


# ------------------------------------------------------------------ sai số đầu công cụ
def make_traj(T=3.0, dt=0.02):
    ts = np.arange(0, T + 1e-9, dt)
    s = np.sin(np.pi * ts / T) ** 2
    return ts, np.stack([s * a for a in (30, -20, 25, 40, -50, 15, 60)], axis=1)


def samples_of(ts, qs, lag, off=None, dt=0.02):
    out = []
    for k in range(3, len(ts)):
        for ph in (4,):
            t = ts[k] + ph / 1000.0
            q = [np.interp(t - lag / 1000.0, ts, qs[:, j]) for j in range(6)]
            if off is not None and 1.2 < t < 1.8:
                q[2] += off
            out.append((1000 + round(1000 * t), q, 1000 + round(1000 * ts[k]), k))
    return out


def test_tool_error():
    ts, qs = make_traj()
    r = tl.tool_error(ts, qs, samples_of(ts, qs, 35), 35)
    assert r["max_mm"] < 0.2 < 5 < r["raw_max_mm"]                       # trễ thuần: không lệch đường
    r = tl.tool_error(ts, qs, samples_of(ts, qs, 35, off=1.0), 35)
    q = np.radians(np.r_[[np.interp(1.5, ts, qs[:, j]) for j in range(7)]])
    dq = q.copy()
    dq[2] += math.radians(1.0)
    want = 1000 * np.linalg.norm(kin.fk(dq)[:3, 3] - kin.fk(q)[:3, 3])
    assert abs(r["max_mm"] - want) < 0.25 * want + 0.3
    assert tl.tool_error(ts, qs, [], 35) is None


def test_summary_and_file(tmp_path):
    f = tmp_path / "x" / "track.jsonl"
    r = pc.parse_traj_report(rep_bytes())
    for mm in (1.2, 2.6):
        tl.append(r, dict(max_mm=mm, rms_mm=0.5, raw_max_mm=9.0, n=100), "traj", f)
    tl.append(pc.parse_traj_report(rep_bytes(fl=5, end=5)), None, "traj", f)
    with open(f, "a") as h:
        h.write('{"time": "2026')                                       # dòng cuối bị cắt
    rows = tl.load(f)
    s = tl.summary(rows)
    assert len(rows) == 3 and "3 quỹ đạo, 2 chạy hết" in s and "báo kẹt: 1" in s and "--e-track 3" in s
    assert "ĐẠT" in tl.summary(rows[:1]) and tl.summary(rows[2:]).startswith("1 quỹ đạo, 0")
    assert "J3 0.12°" in tl.describe(r)


# ------------------------------------------------------------------ RobotBridge: từ telemetry tới log
def tlm(tick, q, age, state, played, cmd_age, fault=0):
    p = struct.pack("<IBBBB", tick, 0xFF, 0x40, 0, 0x3F)
    for j in range(6):
        p += struct.pack("<iBBBB", round(q[j] * 100), 1, 3, 0, 0)
    p += struct.pack("<iHH", 0, 1485, 1800) + struct.pack("<BBHIIHBB", state, 5, 0, played, played + 5, 1485, 1, 3 | fault)
    return p + struct.pack("<BHB", 4, 1800, 6 if state == 2 else 5) + bytes(list(age) + [40, cmd_age])


@pytest.fixture
def bridge(monkeypatch, tmp_path):
    monkeypatch.setenv("ROBOT7DOF_LOG_DIR", str(tmp_path))
    monkeypatch.setattr(pc, "RobotLink", lambda *a, **k: FakeLink())
    b = rb.RobotBridge("COM_GIA")
    b.logs = []
    b.on_log = lambda m, bad: b.logs.append((m, bad))
    return b


def wait_for(f, s=4.0):
    t = time.time() + s
    while time.time() < t:
        if f():
            return True
        time.sleep(0.02)
    return False


def test_bridge_measures_whole_trajectory(bridge, tmp_path):
    b, (ts, qs) = bridge, make_traj(T=1.0)
    b.link.st = 0
    b._trk_traj, b._trk_samples, b._trk_ok = types.SimpleNamespace(_t=ts, _q=qs), [], True
    b.link.rep = rep_bytes(n=3)
    b._trk_n = 2
    lag = 32
    for k in range(len(ts)):                                             # telemetry 20 ms, đọc 4 ms sau lô lệnh
        tk = 5000 + 20 * k
        q = [np.interp((20 * k + 4 - lag) / 1000.0, ts, qs[:, j]) for j in range(6)]
        b._on_event(pc.EVT_TELEMETRY, tlm(tk + 10, q, [6] * 6, 2, k + 1, 10))
        s = b.state()
        assert s.meas_stamp <= s.stamp and abs((s.cmd_stamp - s.meas_stamp) * 1000 + 4) < 1e-2
    b._on_event(pc.EVT_TELEMETRY, tlm(5000 + 20 * len(ts), qs[-1], [6] * 6, 4, len(ts), 30))
    assert wait_for(lambda: b.logs)
    r = b.last_track
    assert r["n"] == 3 and r["tool"]["max_mm"] < 0.4 < 3 < r["tool"]["raw_max_mm"] and r["tool"]["n"] >= 40
    row = json.loads((tmp_path / "track.jsonl").read_text(encoding="utf-8"))
    assert row["kind"] == "traj" and row["tool"] == r["tool"] and "đầu công cụ" in b.logs[0][0]


def test_bridge_fetches_recorder_once_when_idle(bridge, tmp_path):
    b = bridge
    b._runner = threading.Thread(target=time.sleep, args=(0.5,))         # robot đang chạy: chưa được tải
    b._runner.start()
    for k in range(5):
        b._on_event(pc.EVT_TELEMETRY, tlm(100 + 20 * k, [0] * 6, [5] * 6, 2, 1, 5, fault=4))
    time.sleep(0.2)
    assert not list(tmp_path.glob("rec_*.csv"))
    assert wait_for(lambda: b.logs)
    assert len(list(tmp_path.glob("rec_*_6.csv"))) == 1 and b.link.cleared == 1
    assert b.logs[0][1] and "driver báo kẹt" in b.logs[0][0]


def test_bridge_old_firmware_unchanged(bridge):
    b = bridge
    b._on_event(pc.EVT_TELEMETRY, tlm(100, [1] * 6, [5] * 6, 2, 1, 5)[:84])
    b._on_event(pc.EVT_TELEMETRY, tlm(120, [2] * 6, [5] * 6, 4, 1, 5)[:84])
    s = b.state()
    assert s.meas_stamp == 0.0 and s.position_deg[0] == 2.0 and abs(s.velocity_dps[0] - 50.0) < 1e-6
    time.sleep(0.2)
    assert not b.logs


def test_close_stops_reader_before_port():
    """Lỗi 23/12: 'Bad file descriptor' khi linkdiag in xong. Cổng giả báo lỗi nếu bị đóng lúc luồng đọc còn đang đọc."""
    class Port:
        reading, closed, bad = False, False, False

        in_waiting = 0

        def read(self, _n):
            self.reading = True
            time.sleep(0.05)
            if self.closed:
                Port.bad = True
            self.reading = False
            return b""

        def close(self):
            if self.reading:
                Port.bad = True
            self.closed = True
    old = pc.serial.Serial
    pc.serial.Serial = lambda *a, **k: Port()
    try:
        L = pc.RobotLink("x")
        time.sleep(0.12)
        L.close()
        time.sleep(0.12)
        assert not Port.bad and not L._rx.is_alive()
    finally:
        pc.serial.Serial = old


def test_bridge_ignores_played_of_previous_trajectory(bridge):
    """23/12: 42/175 quỹ đạo báo sai số đầu công cụ 80-300 mm vì telemetry đầu tiên còn mang "played" của quỹ đạo trước."""
    b, (ts, qs) = bridge, make_traj(T=1.0)
    b.link.st, b.link.rep, b._trk_n = 0, rep_bytes(n=3), 2
    b._trk_traj, b._trk_samples, b._trk_ok = types.SimpleNamespace(_t=ts, _q=qs), [], True
    b._on_event(pc.EVT_TELEMETRY, tlm(4960, qs[0], [6] * 6, 4, len(ts) // 2, 100))       # DONE của quỹ đạo trước
    b._on_event(pc.EVT_TELEMETRY, tlm(4980, qs[0], [6] * 6, 1, 0, 120))                  # FILL
    for k in range(len(ts)):
        q = [np.interp((20 * k + 4 - 32) / 1000.0, ts, qs[:, j]) for j in range(6)]
        b._on_event(pc.EVT_TELEMETRY, tlm(5010 + 20 * k, q, [6] * 6, 2, k + 1, 10))
    b._on_event(pc.EVT_TELEMETRY, tlm(5000 + 20 * len(ts), qs[-1], [6] * 6, 4, len(ts), 30))
    assert wait_for(lambda: b.logs)
    assert b.last_track["tool"]["max_mm"] < 0.4
