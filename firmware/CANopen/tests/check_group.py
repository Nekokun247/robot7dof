import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from group_test import run, HEADER, AXIS, PROBE, DRIVE, drive_passed, passed, unpack, probe_passed
from hold_test import STATUS_FIELDS, STATUS
from monitor import packet, BASE, EXTRA


class Link:
    def __init__(self, powered=False, bench=0, stop=False):
        self.bench = bench
        self.stop = stop
        self.stopped = False
        self.probe_count = 0
        self.total = 787 if stop else (1000, 366, 1890)[bench]
        self.buf = bytearray()
        self.started = False
        self.powered = powered
        self.polls = 0

    def write(self, wire):
        cmd, seq = wire[3:5]
        if cmd == 4:
            payload = b"0.3.2"
        elif cmd == 8:
            status = dict(permit=int(self.started and bool(self.bench)), configured_node=int(self.powered), live=63, preop=63,
                          scan_state=2 if self.started else 0, scan_ok_count=216 if self.started else 0)
            payload = STATUS.pack(*(status.get(k, 0) for k in STATUS_FIELDS))
        elif cmd == 0x38:
            assert self.polls == 240 and wire[5:-2] == (b"T10", b"T11A", b"T11B")[self.bench]
            self.probe_count = 0
            payload = b""
        elif cmd in (0x3b, 0x12):
            if cmd == 0x12:
                assert self.stop and not self.stopped and self.probe_count == 515
                self.stopped = True
            done = int(self.probe_count == self.total)
            moved = min(300 if self.stop else 1324, max(0, self.probe_count-215)) if self.bench == 2 else 0
            held = 500 if self.bench == 2 and not self.stop else 300
            payload = DRIVE.pack(self.bench, 25 if done else 18 if self.probe_count else 0,
                                 7, 0, 63*done, 0, done, 0, held, moved,
                                 *([12, 8, 4]*6), self.stopped, 0 if done else 15)
        elif cmd == 0x39:
            for i in range(min(5, self.total-self.probe_count)):
                self.probe_count += 1
                k = 1200 + self.probe_count
                extra = [k, k*10] + [0]*22
                extra[9] = self.probe_count
                self.buf += packet(0xc0, k % 256, bytes(BASE.size) + EXTRA.pack(*extra))
            done = int(self.probe_count == self.total)
            payload = PROBE.pack(6 if done else 3, 0, 0, 3, done, 63, 63, 63,
                                 self.total, self.total, 6*self.total, self.total, self.total-1, 9998, 10002, 900, 2200, 3500, 5, 0,
                                 *([self.total, 0x240]*6))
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

with patch("group_test.time.sleep"):
    for build, stop in ((1, False), (2, False), (2, True)):
        log = {}
        link = Link(bench=build, stop=stop)
        run(link, log, bench=build, stop_test=stop)
        d = log["drive"]
        assert drive_passed(d, build, stop, link.total)
        for key, value in (("disabled", 31), ("held", 0), ("control", 7), ("finished", 0)):
            assert not drive_passed(dict(d, **{key: value}), build, stop, link.total)
        d["axes"][4]["drift"] = 17
        assert not drive_passed(d, build, stop, link.total)
    wrong = Link(bench=2)
    try:
        run(wrong, {}, bench=1)
        raise AssertionError("wrong image")
    except ValueError:
        assert not wrong.started
    bad = Link(bench=1)
    bad.buf += packet(4, 1, b"bad")[:-1] + b"x"
    log = {}
    try:
        run(bad, log, bench=1)
        raise AssertionError("ignored bad CRC")
    except ValueError:
        assert not bad.started and log["first_crc"]["command"] == 4
print("PASS T11 host: HOLD, motion, STOP, build mismatch, CRC, release masks and thresholds")
