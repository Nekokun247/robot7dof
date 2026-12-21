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


class ParseTests(unittest.TestCase):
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

    def test_old_firmware_link_diag_unknown(self):
        fake = FakeSerial(replies={0x2B: lambda f: b"\x05"})        # ERR_UNKNOWN
        with patch.object(pc.serial, "Serial", return_value=fake):
            link = pc.RobotLink("FAKE")
        try:
            self.assertEqual(link.link_diag(0), ("ERR_UNKNOWN", None))
        finally:
            link.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)


class FakeLink:
    """MCU giả cho soak_link.py: phiên quỹ đạo phát 1 điểm / 10 ms theo đồng hồ thật."""

    def __init__(self, *a, **k):
        self.tlm = pc.TelemetryCounter()
        self.t0 = None
        self.nxt = 0
        self.calls = []

    def close(self): pass
    def ping(self): return "OK", dict(fw="0.24", drivers=[200] * 6)
    def telemetry(self, ms): self.calls.append(("tlm", ms)); return "OK", b""

    def link_diag(self, page, clear=False):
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
        self.assertEqual(fake.calls[2][1:], (10, 4, 0, 3, 0, 0))   # dt 10 ms, chế độ 3
        self.assertEqual(fake.calls[3][1:], (300, 100, 1))         # watchdog 300 ms, cờ ONLINE
        self.assertIn("end", names)
        self.assertGreater(fake.nxt, 150)                          # ~2.4 s x 100 điểm/s đã được gửi
