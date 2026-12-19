import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from group_test import run, HEADER, AXIS, PROBE, passed, unpack, probe_passed
from hold_test import STATUS_FIELDS, STATUS
from monitor import packet, BASE, EXTRA


class Link:
    def __init__(self, powered=False):
        self.buf = bytearray()
        self.started = False
        self.powered = powered
        self.polls = 0

    def write(self, wire):
        cmd, seq = wire[3:5]
        if cmd == 4:
            payload = b"0.3.1"
        elif cmd == 8:
            status = dict(configured_node=int(self.powered), live=63, preop=63,
                          scan_state=2 if self.started else 0, scan_ok_count=216 if self.started else 0)
            payload = STATUS.pack(*(status.get(k, 0) for k in STATUS_FIELDS))
        elif cmd == 0x38:
            assert self.polls == 240 and wire[5:-2] == b"T10"
            self.probe_count = 0
            payload = b""
        elif cmd == 0x39:
            for i in range(5):
                self.probe_count += 1
                k = 1200 + self.probe_count
                extra = [k, k*10] + [0]*22
                extra[9] = self.probe_count
                self.buf += packet(0xc0, k % 256, bytes(BASE.size) + EXTRA.pack(*extra))
            done = int(self.probe_count == 1000)
            payload = PROBE.pack(6 if done else 3, 0, 0, 3, done, 63, 63, 63,
                                 1000, 1000, 6000, 1000, 999, 9998, 10002, 900, 2200, 3500, 5, 0,
                                 *([1000, 0x240]*6))
        elif cmd == 13:
            assert wire[5:-2] == b"T09" and not self.started and not self.powered
            self.started = True
            payload = b""
        else:
            assert cmd == 14 and self.started
            self.polls += 1
            for i in range(5):
                k = (self.polls - 1) * 5 + i + 1
                self.buf += packet(0xc0, k % 256, bytes(BASE.size) + EXTRA.pack(k, k*10, *([0]*22)))
            state = 3 if self.polls == 240 else 2
            payload = HEADER.pack(state, 0, 6, 0, 0x6064, k, k, 2) + AXIS.pack(0x240, 100, -12, 1)*6 + bytes(4)
        self.buf += packet(cmd | 128, seq, b"\0" + payload)
        return len(wire)

    def read(self, count):
        chunk = bytes(self.buf[:97])
        del self.buf[:97]
        return chunk


with patch("group_test.time.sleep"):
    log = {}
    run(Link(), log)
    assert passed(log["report"]) and log["report"]["axes"][0]["position"] == -12
    log["report"]["axes"][4]["samples"] -= 1
    assert not passed(log["report"])
    try:
        run(Link(True), {})
        raise AssertionError("accepted non-locked firmware")
    except ValueError as e:
        assert "LOCKED" in str(e)
    try:
        unpack(bytes(87))
        raise AssertionError("short frame")
    except ValueError:
        pass
print("PASS T09 UART fragments, locked build, incomplete axis and malformed report")


with patch("group_test.time.sleep"):
    log = {}
    run(Link(), log, True)
    assert probe_passed(log["probe"])
    for key, value in (("restored", 0), ("min_gap_us", 499), ("max_us", 10102), ("rpdo", 5999)):
        assert not probe_passed(dict(log["probe"], **{key: value}))
print("PASS T10 host fresh T09, UART continuity, timing, counts and PRE-OP verdict")
