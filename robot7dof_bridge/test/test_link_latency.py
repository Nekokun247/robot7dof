"""23/12/2026: trả lời của MCU phải tới tay chương trình ngay, không đợi gom đủ 256 byte hay hết 50 ms.

Dùng cổng nối tiếp ảo (pty) và RobotLink thật. Chạy:  python3 -m pytest robot7dof_bridge/test/test_link_latency.py"""
import os
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
serial = pytest.importorskip("serial")
pty = pytest.importorskip("pty")
import tty  # noqa: E402

import pc_tool as pc  # noqa: E402


class FakeMcu:
    """Telemetry 99 byte mỗi 20 ms + trả lời mọi lệnh sau 1 ms, như firmware lúc bridge chạy."""

    def __init__(self):
        self.m, sl = pty.openpty()
        tty.setraw(self.m)
        tty.setraw(sl)
        self.port, self.run, self.lock = os.ttyname(sl), True, threading.Lock()
        for f in (self._tx, self._rx):
            threading.Thread(target=f, daemon=True).start()

    def _write(self, cmd, seq, p):
        with self.lock:
            os.write(self.m, pc.build_frame(cmd, seq, p))

    def _tx(self):
        k = 0
        while self.run:
            self._write(pc.EVT_TELEMETRY, k & 255, bytes(92))
            k += 1
            time.sleep(0.02)

    def _rx(self):
        b = bytearray()
        while self.run:
            b += os.read(self.m, 4096)
            while len(b) >= 7 and len(b) >= 7 + b[2]:
                cmd, seq = b[3], b[4]
                del b[:7 + b[2]]
                time.sleep(0.001)
                self._write(cmd | 0x80, seq, bytes(1) + bytes([0, 30]) + bytes(12))


@pytest.fixture
def link():
    if not hasattr(serial, "Serial") or serial.Serial is None:
        pytest.skip("cần pyserial thật")
    mcu = FakeMcu()
    lk = pc.RobotLink(mcu.port)
    yield lk
    mcu.run = False
    lk.close()


def test_reply_is_not_held_back(link):
    v = sorted(pc.measure_rtt(link, 60))
    assert v[len(v) // 2] < 8.0, f"trung vị {v[len(v) // 2]:.1f} ms"        # trước khi sửa: ~47 ms
    assert v[int(0.9 * len(v))] < pc.RTT_OK_MS


def test_telemetry_complete_while_requesting(link):
    pc.measure_rtt(link, 60)
    c = link.tlm
    assert c.received > 20 and c.lost == 0
