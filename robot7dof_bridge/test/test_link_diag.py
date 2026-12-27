"""v0.24: kiểm tra offline LINK_DIAG (0x2B), bộ đếm telemetry mất và baud mặc định. Không mở UART.

Chạy:  python3 -m pytest robot7dof_bridge/test/test_link_diag.py   (hoặc python3 <file>)
Bố cục byte được dựng theo đúng thứ tự ghi trong build_link_diag() (firmware/App/Src/pc_link.c).
"""
import importlib
import queue
import struct
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
if "serial" not in sys.modules:
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.modules["serial"] = types.SimpleNamespace(Serial=None)
pc = importlib.import_module("pc_tool")


def page0(uart, frame, servo, can, up_ms=123456, baud=460800):
    b = struct.pack("<BBII", 0, 1, up_ms, baud)
    b += struct.pack("<10I", *uart) + struct.pack("<7I", *frame)
    b += struct.pack("<4H", *servo) + struct.pack("<2H", *can)
    return b


def page1(state, dt, cyc, age, gap, lat, late, sent, peak, up_ms=1000):
    b = struct.pack("<BBI", 1, 1, up_ms) + struct.pack("<BH", state, dt)
    b += struct.pack("<6I", *cyc) + struct.pack("<6H", *age) + struct.pack("<6H", *gap)
    b += struct.pack("<IIIB", lat, late, sent, peak)
    return b


def page2(batch, cfg_ms, mask, sends, err, tec, rec, tecm, recm, psr, boff, up_ms=2000, trips=0):
    """v0.25: trang 2, theo thứ tự ghi trong build_link_diag()."""
    b = struct.pack("<BBI", 2, 1, up_ms) + struct.pack("<4I", *batch)
    b += struct.pack("<BBIB", cfg_ms, mask, sends, trips)
    b += struct.pack("<IBBBBBI", err, tec, rec, tecm, recm, psr, boff)
    return b


def page3(irq, lec, first, last, patch=1, up_ms=3000):
    """v0.25.1: trang 3. first/last: (t_ms, tx_id, lec, act, tec, rec, code, pend) hoặc None."""
    b = struct.pack("<BBI", 3, 1, up_ms) + struct.pack("<BBI", patch, 1 if first else 0, irq)
    b += struct.pack("<8H", *lec)
    for r in (first or (0,) * 8, last or (0,) * 8):
        b += struct.pack("<IIBBBBBB", *r)
    return b


def page6(bus=(1000, 0, 0, 0), rx=1, echo=1, j7=(500, 0, 0, 3000, 2400, 0, 0, 0, 0), gr=(500, 0, 0, 3000, 2400, 0, 0, 0, 0), up_ms=6000):
    return struct.pack("<BBI4IBB", 6, 1, up_ms, *bus, rx, echo) + b"".join(struct.pack("<5I4H", *s) for s in (j7, gr))


def page5(rows, up_ms=5000):
    return struct.pack("<BBI", 5, 1, up_ms) + b"".join(struct.pack("<BBH", *r) for r in rows)


def page4(v8=(3, 2100, 0, 12, 9000, 900, 420, 1), ua=4, uc=0xFD, pb=(12000, 36000, 0), up_ms=4000):
    """v0.26: trang 4."""
    return struct.pack("<BBI", 4, 1, up_ms) + struct.pack("<8I", *v8) + struct.pack("<BB", ua, uc) + struct.pack("<3I", *pb)


class ParseTests(unittest.TestCase):
    def test_page6_layout_and_verdict(self):
        p = page6(bus=(10, 2, 1, 3), j7=(4, 5, 6, 7, 8, 9, 10, 11, 12))
        self.assertEqual(len(p), 80)
        d = pc.parse_link_diag(p)
        self.assertEqual((d["frames"], d["echo_bad"], d["reinit"], d["late"], d["rx_level"], d["echo_on"]), (10, 2, 1, 3, 1, 1))
        self.assertEqual(d["servos"][0], dict(reads_ok=4, reads_miss=5, lost_ms_max=6, reply_max_us=7, reply_mean_us=8,
                                              miss_run=9, lost_n=10, resend=11, moving_miss=12))
        with self.assertRaises(pc.ProtocolMismatchError):
            pc.parse_link_diag(p[:-1])
        dead = (500, 90, 60000, 3000, 2400, 90, 1, 0, 0)

        def v(**k):
            return pc.servo_verdict(pc.parse_link_diag(page6(**k)))
        self.assertEqual(v()[0], "ok")
        self.assertEqual(v(j7=(500, 3, 700, 3000, 2400, 0, 1, 0, 0))[0], "warn")
        lvl, t = v(j7=dead, gr=dead)
        self.assertEqual(lvl, "bad")
        self.assertIn("SAU MCU", t)
        self.assertIn("DÂY BUS", v(j7=dead, gr=dead, bus=(1000, 900, 5, 0), rx=0)[1])
        self.assertIn("mức THẤP", v(j7=dead, gr=dead, echo=0, rx=0)[1])      # mạch của robot: không có echo
        self.assertIn("mức cao", v(j7=dead, gr=dead, echo=0, rx=1)[1])
        old = p[:24] + p[24:48] + p[52:76]                                    # v0.28.0: 72 byte
        self.assertEqual(pc.parse_link_diag(old)["servos"][0]["lost_n"], 10)

    def test_bridge_never_reports_dead_servo_as_ok(self):
        from types import SimpleNamespace
        from robot_bridge import RobotBridge
        br = RobotBridge.__new__(RobotBridge)
        st = SimpleNamespace(online=0xFF, gripper_us=0, raw=dict(grip_state=5))
        br.state = lambda: st
        self.assertIsNone(br.servo_problem("j7", 0))
        self.assertTrue(br.gripper_result(0)[0])                   # đang kẹp vật
        st.raw = dict(grip_state=1)
        self.assertFalse(br.gripper_result(0)[0])                  # hết giờ mà vẫn "đang chạy"
        st.raw = dict(grip_state=7)
        self.assertFalse(br.gripper_result(0)[0])                  # bị chặn / không nhúc nhích
        for pos, ok in ((1990, True), (1800, False), (2050, False)):    # lệnh 2020: vật chặn sớm 30 µs là kẹp được, còn ở chỗ mở thì không
            st.raw, st.gripper_us = dict(grip_state=7, grip_cmd_us=2020), pos
            self.assertEqual(br.gripper_result(0)[0], ok)
        st.online = 0x3F
        self.assertIn("J7", br.servo_problem("j7", 0))
        self.assertIn("gripper", br.servo_problem("gripper", 0))
        self.assertFalse(br.gripper_result(0)[0])

    def test_page5_layout(self):
        p = page5([(3, 0x37, 8), (2, 0x37, 8), (1, 0x13, 8), (0xFF, 0, 0), (0, 0, 8), (4, 0x4F, 20)])
        self.assertEqual(len(p), 30)
        d = pc.parse_link_diag(p)["drives"]
        self.assertEqual([r["resp"] for r in d], [3, 2, 1, None, 0, 4])
        self.assertEqual((d[0]["done"], d[0]["inpos_deg"], d[3]["inpos_deg"], d[5]["inpos_deg"]), (0x37, 0.8, None, 2.0))
        with self.assertRaises(pc.ProtocolMismatchError):
            pc.parse_link_diag(p[:-1])

    def test_response_verdict(self):
        def v(rows):
            return pc.response_verdict(pc.parse_link_diag(page5(rows))["drives"])[0]
        both, rec = (3, 0x37, 8), (1, 0x13, 8)
        self.assertEqual(v([rec] * 6), "ok")
        self.assertEqual(v([both] * 6), "ready")
        self.assertEqual(v([both] * 5 + [rec]), "ready")                 # đổi dần từng driver
        self.assertEqual(v([both] * 5 + [(2, 0x37, 8)]), "ready")        # J4 của robot đang ở Reached
        self.assertEqual(v([both] * 5 + [(3, 0x00, 8)]), "wait")         # chưa homing
        self.assertEqual(v([both] * 5 + [(3, 0x36, 8)]), "wait")         # driver không bao giờ báo cờ đang home
        self.assertEqual(v([both] * 5 + [(3, 0x35, 8)]), "wait")         # có 9F mà MCU không nhận biết được
        self.assertEqual(v([both] * 5 + [(3, 0x3F, 8)]), "bad")          # MCU kết luận trước 9F
        self.assertEqual(v([rec] * 5 + [(1, 0x1B, 8)]), "bad")
        self.assertEqual(v([both] * 5 + [(0xFF, 0, 0)]), "wait")
        self.assertEqual(v([both] * 5 + [(0, 0, 8)]), "wait")

    def test_page4_layout(self):
        p = page4()
        self.assertEqual(len(p), 52)
        d = pc.parse_link_diag(p)
        self.assertEqual((d["page"], d["defer_n"], d["defer_max_us"], d["timeout_read"], d["timeout_ctl"]),
                         (4, 3, 2100, 0, 12))
        self.assertEqual((d["reply_n"], d["reply_max_us"], d["reply_mean_us"]), (9000, 900, 420))
        self.assertEqual((d["unsol_n"], d["unsol_addr"], d["unsol_code"]), (1, 4, 0xFD))
        self.assertEqual((d["pb_cycles"], d["pb_reads"], d["pb_drop"]), (12000, 36000, 0))
        with self.assertRaises(pc.ProtocolMismatchError):
            pc.parse_link_diag(p + b"\0")

    def test_page3_layout(self):
        first = (1234, 0x300, 3, 3, 8, 0, 0xF1, 0b011)
        last = (1300, 0xFFFFFFFF, 5, 2, 120, 1, 0, 0)
        p = page3(16, (0, 0, 0, 15, 0, 1, 0, 0), first, last)
        self.assertEqual(len(p), 56)
        d = pc.parse_link_diag(p)
        self.assertEqual((d["page"], d["fw_patch"], d["irq_total"]), (3, 1, 16))
        self.assertEqual(d["lec_count"]["ACK"], 15)
        self.assertEqual(d["lec_count"]["bit0"], 1)
        self.assertEqual(d["first"], dict(t_ms=1234, tx_id=0x300, lec=3, act=3, tec=8, rec=0, code=0xF1, pend=3))
        s = pc.describe_can_err(d["first"])
        self.assertIn("ACK", s); self.assertIn("driver 3", s); self.assertIn("0xF1", s); self.assertIn("đang phát", s)
        s = pc.describe_can_err(d["last"])
        self.assertIn("không có khung chờ phát", s); self.assertIn("bit0", s)
        self.assertIn("broadcast", pc.describe_can_err(dict(d["first"], tx_id=0x000, code=0xFF)))
        d0 = pc.parse_link_diag(page3(0, (0,) * 8, None, None))
        self.assertIsNone(d0["first"])
        with self.assertRaises(pc.ProtocolMismatchError):
            pc.parse_link_diag(p[:-1])

    def test_page2_layout(self):
        p = page2((5000, 1400, 600, 2), 10, 0b111101, 7, 123, 3, 4, 9, 10, 0b011, 1, trips=2)
        self.assertEqual(len(p), 42)
        d = pc.parse_link_diag(p)
        self.assertEqual(d["page"], 2)
        self.assertEqual(d["batch"], dict(n=5000, max_us=1400, mean_us=600, late=2))
        self.assertEqual(d["auto"], dict(alive_mask=0b111101, sends=7))
        cb = d["can_bus"]
        self.assertEqual((cb["err_total"], cb["tec"], cb["rec"], cb["tec_max"], cb["rec_max"]), (123, 3, 4, 9, 10))
        self.assertEqual((cb["warning"], cb["passive"], cb["busoff_seen"], cb["busoff_total"]), (True, True, False, 1))
        with self.assertRaises(pc.ProtocolMismatchError):
            pc.parse_link_diag(p[:-1])
        with self.assertRaises(pc.ProtocolMismatchError):
            pc.parse_link_diag(p + b"\0")

    def test_page0_layout(self):
        p = page0(range(1, 11), range(11, 18), (21, 22, 23, 24), (31, 32))
        self.assertEqual(len(p), 90)
        d = pc.parse_link_diag(p)
        self.assertEqual(d["page"], 0)
        self.assertEqual(d["baud"], 460800)
        self.assertAlmostEqual(d["uptime_s"], 123.456)
        self.assertEqual(d["pc_uart"]["ore"], 1)
        self.assertEqual(d["pc_uart"]["rx_bytes"], 10)
        self.assertEqual(d["pc_frame"]["frames_ok"], 11)
        self.assertEqual(d["pc_frame"]["dup_dropped"], 16)
        self.assertEqual(d["pc_frame"]["txq_drop"], 17)
        self.assertEqual(d["servo_uart"], dict(ore=21, fe=22, ne=23, rx_restarts=24))
        self.assertEqual(d["can"], dict(rx_q_drop=31, rx_fifo_lost=32))

    def test_page1_layout(self):
        p = page1(2, 10, (1000, 9950, 10080, 10001, 3, 740), (5, 12, 0xFFFF, 30, 31, 32),
                  (40, 41, 42, 43, 44, 45), 1500, 2, 7000, 9)
        self.assertEqual(len(p), 70)
        d = pc.parse_link_diag(p)
        self.assertEqual(d["traj_state"], 2)
        self.assertEqual(d["dt_ms"], 10)
        self.assertEqual(d["cycle"], dict(n=1000, min_us=9950, max_us=10080, mean_us=10001, late=3, work_max_us=740))
        self.assertEqual(d["pos_age_ms"], [5, 12, None, 30, 31, 32])
        self.assertEqual(d["pos_gap_max_ms"], [40, 41, 42, 43, 44, 45])
        self.assertEqual(d["can_ctl"], dict(lat_max_us=1500, late=2, sent=7000, txq_peak=9))

    def test_rejects_bad_sizes(self):
        good0 = page0([0] * 10, [0] * 7, [0] * 4, [0] * 2)
        good1 = page1(0, 0, [0] * 6, [0] * 6, [0] * 6, 0, 0, 0, 0)
        for bad in (b"", good0[:-1], good0 + b"\0", good1[:-1], good1 + b"\0",
                    bytes([2, 1]) + bytes(68), bytes([0, 2]) + good0[2:]):
            with self.subTest(n=len(bad)):
                with self.assertRaises(pc.ProtocolMismatchError):
                    pc.parse_link_diag(bad)


class TelemetryCounterTests(unittest.TestCase):
    def test_counts_gaps_and_wrap(self):
        c = pc.TelemetryCounter()
        for s in [250, 251, 252, 254, 255, 0, 1, 5]:     # mất 253, 2, 3, 4
            c.update(s)
        self.assertEqual(c.received, 8)
        self.assertEqual(c.lost, 4)

    def test_legacy_firmware_seq_zero(self):
        c = pc.TelemetryCounter()
        for _ in range(50):
            c.update(0)                                    # firmware <= v0.23: SEQ telemetry luôn 0
        self.assertEqual(c.lost, 0)


class FakeSerial:
    """Trả lời PING; đẩy thêm các gói telemetry với SEQ cho trước."""

    def __init__(self, extra_rx=b"", replies=None):
        self.rx = queue.Queue()
        self.sent = []
        self.closed = False
        self.extra = extra_rx
        self.replies = replies or {}

    def write(self, frame):
        self.sent.append(frame)
        cmd, seq = frame[3], frame[4]
        if cmd == 0x01:
            ping = struct.pack("<BB6H", 0, 24, 1, 2, 3, 4, 5, 6)
            self.rx.put(pc.build_frame(0x81, seq, b"\x00" + ping) + self.extra)
            self.extra = b""
        elif cmd in self.replies:
            self.rx.put(pc.build_frame(cmd | 0x80, seq, self.replies[cmd](frame)))
        return len(frame)

    in_waiting = 0

    def read(self, size):
        try:
            return self.rx.get(timeout=0.01)
        except queue.Empty:
            return b""

    def close(self):
        self.closed = True


class RobotLinkTests(unittest.TestCase):
    def test_default_baud(self):
        self.assertEqual(pc.DEFAULT_BAUD, 460800)
        self.assertEqual(pc.CMD["LINK_DIAG"], 0x2B)
        self.assertTrue(all(v < 0x40 for v in pc.CMD.values()))

    def test_link_diag_request_and_tlm_loss(self):
        tlm = bytes(84)
        extra = b"".join(pc.build_frame(pc.EVT_TELEMETRY, s, tlm) for s in (10, 11, 14, 15))
        p0 = page0(range(10), range(7), (0,) * 4, (0,) * 2)
        p1 = page1(0, 10, (0,) * 6, (1,) * 6, (2,) * 6, 0, 0, 0, 0)
        seen = []

        def ld(frame):
            seen.append(bytes(frame[5:7]))
            return b"\x00" + (p0 if frame[5] == 0 else p1)
        fake = FakeSerial(extra, {0x2B: ld})
        with patch.object(pc.serial, "Serial", return_value=fake) as ser:
            link = pc.RobotLink("FAKE")
        try:
            self.assertEqual(ser.call_args[0][1], 460800)          # mặc định 460800
            self.assertEqual(link.ping()[0], "OK")                  # trả lời PING kèm 4 gói telemetry
            import time as _t
            _t.sleep(0.1)
            st, d = link.link_diag(0, clear=True)
            self.assertEqual(st, "OK")
            self.assertEqual(d["pc_uart"]["fe"], 1)
            st, d = link.link_diag(1)
            self.assertEqual(d["pos_age_ms"], [1] * 6)
            self.assertEqual(seen, [b"\x00\x01", b"\x01\x00"])      # [page, clear]
            self.assertEqual(link.tlm.received, 4)
            self.assertEqual(link.tlm.lost, 2)                       # SEQ 12, 13 mất
        finally:
            link.close()

    def test_page8_cpu(self):
        # đúng thứ tự App_BuildCpu: cửa sổ, tải, đỉnh, debug, 4 nhóm ngắt, 3 task, phần còn lại
        p = struct.pack("<BBI", 8, 1, 60000) + struct.pack("<IHHBB4HB3HH", 5000, 1234, 4550, 1, 4, 110, 220, 330, 40, 3, 500, 25, 7, 2)
        d = pc.parse_link_diag(p)
        self.assertEqual((d["window_s"], d["busy"], d["peak"], d["debug"], d["other"]), (5.0, 12.34, 45.5, True, 0.02))
        self.assertEqual(list(d["isr"].values()), [1.1, 2.2, 3.3, 0.4])
        self.assertEqual(d["tasks"], [5.0, 0.25, 0.07])
        on = pc.parse_link_diag(struct.pack("<BBI", 10, 1, 60000) + struct.pack("<IHHBB4HB3HH", 9000, 3000, 6000, 1, 4, 1, 1, 1, 1, 3, 100, 900, 7, 2))
        none = dict(d, page=9, window_s=0.0)
        text = pc.cpu_text({8: d, 9: none, 10: on}, ["traj", "canTx"])    # thiếu tên task thứ ba: vẫn in được
        self.assertIn("Debug", text[0]); self.assertIn("trực tuyến", text[1]); self.assertNotIn("nạp trước", text[1])
        self.assertEqual(text[3].split()[-2:], ["12.34", "30.00"])
        self.assertTrue(text[5].strip().startswith("canTx") and text[5].split()[-2:] == ["0.25", "9.00"], text)
        self.assertTrue(any("task 2" in r for r in text))
        self.assertIn("chưa có", pc.cpu_text({9: none}, [])[0])
        for bad in (p[:-1], p + b"\0", p[:12]):
            with self.assertRaises(pc.ProtocolMismatchError):
                pc.parse_link_diag(bad)

    def test_removed_commands_are_gone(self):
        for name in ("STREAM_POINT", "CAN_CFG"):
            self.assertNotIn(name, pc.CMD)

    def test_old_firmware_link_diag_unknown(self):
        fake = FakeSerial(replies={0x2B: lambda f: b"\x05"})        # ERR_UNKNOWN
        with patch.object(pc.serial, "Serial", return_value=fake):
            link = pc.RobotLink("FAKE")
        try:
            self.assertEqual(link.link_diag(0), ("ERR_UNKNOWN", None))
        finally:
            link.close()



class FakeLink:
    """MCU giả cho soak_link.py: phiên quỹ đạo phát 1 điểm / 10 ms theo đồng hồ thật."""

    def __init__(self, *a, **k):
        self.tlm = pc.TelemetryCounter()
        self.t0 = None
        self.nxt = 0
        self.calls = []

    def close(self): pass
    fw = "0.24"
    def ping(self): return "OK", dict(fw=self.fw, drivers=[200] * 6)
    def telemetry(self, ms): self.calls.append(("tlm", ms)); return "OK", b""

    def link_diag(self, page, clear=False):
        if page == 6:
            return "OK", pc.parse_link_diag(page6())
        if page == 5:
            return "OK", pc.parse_link_diag(page5([(3, 0x37, 8)] * 6))
        if page == 4:
            if self.fw < "0.26":
                return "ERR_PARAM", None
            return "OK", pc.parse_link_diag(page4())
        if page == 3:
            return "OK", pc.parse_link_diag(page3(2, (0, 0, 0, 2, 0, 0, 0, 0), (100, 0x200, 3, 3, 16, 0, 0xF1, 1),
                                                  (110, 0x200, 3, 3, 127, 0, 0xF1, 1)))
        if page == 2:
            assert self.fw >= "0.25"
            return "OK", pc.parse_link_diag(page2((100, 900, 500, 0), 10, 0x3F if self.fw < "0.26" else 0, 6, 0, 0, 0, 0, 0, 0, 0))
        if page == 0:
            return "OK", pc.parse_link_diag(page0([0] * 10, [0] * 7, [0] * 4, [0] * 2))
        return "OK", pc.parse_link_diag(page1(2, 10, (100, 9990, 10010, 10000, 0, 500), (5,) * 6, (35,) * 6,
                                              800, 0, 100, 3))

    def diag(self): return "OK", dict(can_busoff=0, can_txdrop=0, traj_txfail=0)

    def state(self):
        js = [dict(deg=float(i)) for i in range(6)]
        return "OK", dict(online=0xFF, joints=js, j7=1.5)

    def stream_setup(self, v, a): self.calls.append(("setup", v, a)); return "OK", b""
    def traj_begin(self, *a): self.calls.append(("begin",) + a); self.t0 = None; return "OK", dict(capacity=64)
    def safety_cfg(self, *a): self.calls.append(("safety",) + a); return "OK", {}

    def _played(self):
        import time as _t
        if self.t0 is None:
            if self.nxt < 4:
                return 0
            self.t0 = _t.perf_counter()
        return min(self.nxt, int((_t.perf_counter() - self.t0) / 0.01))

    def traj_points(self, first, pts, timeout=0.5):
        assert first <= self.nxt
        assert all(q == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 1.5] and g == 0 for q, g in pts)
        self.nxt = max(self.nxt, first + len(pts))
        return "OK", dict(state=2, fill=self.nxt - self._played(), next_index=self.nxt, played=self._played())

    def traj_status(self, timeout=0.5):
        return "OK", dict(state=2, played=self._played(), underruns=0)

    def traj_end(self): self.calls.append(("end",)); return "OK", None


class SoakScriptTests(unittest.TestCase):
    def test_hold_mode_offline(self):
        import importlib.util
        import tempfile
        spec = importlib.util.spec_from_file_location("soak_link", Path(__file__).with_name("soak_link.py"))
        soak = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(soak)
        fake = FakeLink()
        with tempfile.TemporaryDirectory() as td, \
                patch.object(soak.pc, "RobotLink", return_value=fake), \
                patch.object(sys, "argv", ["soak", "FAKE", "--minutes", "0.04", "--hold", "--csv", f"{td}/o.csv"]):
            rc = soak.main()
            rows = Path(f"{td}/o.csv").read_text().splitlines()
        self.assertEqual(rc, 0)
        self.assertGreaterEqual(len(rows), 2)                     # tiêu đề + >= 1 dòng mỗi giây
        names = [c[0] for c in fake.calls]
        self.assertEqual(names[:4], ["tlm", "setup", "begin", "safety"])
        self.assertEqual(fake.calls[2][1:], (10, 4))                   # dt 10 ms, đệm 4 điểm
        self.assertEqual(fake.calls[3][1:], (300, 100, 1))         # watchdog 300 ms, cờ ONLINE
        self.assertIn("end", names)
        self.assertGreater(fake.nxt, 150)                          # ~2.4 s x 100 điểm/s đã được gửi

    def test_hold_mode_offline_v025(self):
        """v0.25: soak đọc thêm trang 2 và ghi 5 cột mới vào CSV."""
        import importlib.util
        import tempfile
        spec = importlib.util.spec_from_file_location("soak_link", Path(__file__).with_name("soak_link.py"))
        soak = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(soak)
        fake = FakeLink()
        fake.fw = "0.25"
        with tempfile.TemporaryDirectory() as td, \
                patch.object(soak.pc, "RobotLink", return_value=fake), \
                patch.object(sys, "argv", ["soak", "FAKE", "--minutes", "0.03", "--hold", "--csv", f"{td}/o.csv"]):
            rc = soak.main()
            rows = Path(f"{td}/o.csv").read_text().splitlines()
        self.assertEqual(rc, 0)
        head = rows[0].split(",")
        self.assertEqual(head[-5:], ["batch_max_us", "batch_late", "auto_mask", "can_err", "tec_max"])
        self.assertEqual(rows[1].split(",")[-5:], ["900", "0", "63", "0", "0"])

    def test_hold_mode_offline_v026(self):
        """v0.26: soak đọc trang 4 và in dòng lập lịch CAN; lỗi CAN trong lần chạy là tiêu chí ĐẠT."""
        import contextlib
        import importlib.util
        import io
        import tempfile
        spec = importlib.util.spec_from_file_location("soak_link", Path(__file__).with_name("soak_link.py"))
        soak = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(soak)
        fake = FakeLink()
        fake.fw = "0.26"
        out = io.StringIO()
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(out), \
                patch.object(soak.pc, "RobotLink", return_value=fake), \
                patch.object(sys, "argv", ["soak", "FAKE", "--minutes", "0.03", "--hold", "--csv", f"{td}/o.csv"]):
            rc = soak.main()
        text = out.getvalue()
        self.assertEqual(rc, 0, text)
        self.assertIn("Lập lịch CAN", text)
        self.assertIn("Lỗi giao thức CAN (trong lần chạy)", text)
        self.assertIn("Driver đang tự gửi vị trí", text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
