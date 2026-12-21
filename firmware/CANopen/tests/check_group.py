import sys
import struct
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from group_test import (run, HEADER, AXIS, PROBE, DRIVE, drive_passed, passed, unpack, probe_passed,
                        STARTUP_FRAMES, synchronize)
from commission import DIAG
from hold_test import STATUS_FIELDS, STATUS
from monitor import packet, BASE, EXTRA, MOTION


def telem(k, sync=0, tick=None, fault=0, extended=True):
    extra = [k & 0xffffffff, (k*10 if tick is None else tick) & 0xffffffff] + [0]*22
    extra[9] = sync
    extra[6] = fault
    return packet(0xc0, k % 256, bytes(BASE.size) + EXTRA.pack(*extra) + (bytes(MOTION.size) if extended else b""))


def corrupt(wire):
    return wire[:-1] + bytes([wire[-1] ^ 0x80])


class Link:
    def __init__(self, powered=False, bench=0, stop=False, initial=None, fault=None):
        self.bench = bench
        self.stop = stop
        self.stopped = False
        self.probe_count = 0
        self.total = 787 if stop else (1000, 366, 1890)[bench]
        self.buf = bytearray(b"".join(telem(k) for k in range(1, STARTUP_FRAMES+1))
                             if initial is None else initial)
        self.writes = []
        self.fault = fault
        self.diag_reads = 0
        self.started = False
        self.powered = powered
        self.polls = 0

    def write(self, wire):
        cmd, seq = wire[3:5]
        self.writes.append(cmd)
        if cmd == 4:
            payload = getattr(self,"version",b"0.4.2") if hasattr(self,"pages") or hasattr(self,"readiness_pages") else b"0.3.2b"
            if self.fault == "handoff_crc":
                self.buf += corrupt(telem(STARTUP_FRAMES+1))
            if self.fault == "handoff_gap":
                self.buf += telem(STARTUP_FRAMES+2)
            if self.fault == "handoff_stale":
                self.buf += packet(0x8e, 255, b"\0")
            if self.fault == "handoff_noise":
                self.buf += b"noise!"
        elif cmd == 7:
            self.diag_reads += 1
            error = int(self.fault == "mcu_before" or
                        (self.fault == "mcu_after" and self.diag_reads == 2))
            payload = DIAG.pack(*([0]*7), error, len(self.writes))
        elif cmd == 8:
            status = dict(tx_idle=1, permit=int(self.started and bool(self.bench)), configured_node=int(self.powered), live=63, preop=63,
                          scan_state=2 if self.started else 0, scan_ok_count=216 if self.started else 0)
            payload = STATUS.pack(*(status.get(k, 0) for k in STATUS_FIELDS))
        elif cmd == 0x41:
            if wire[5]>=7 and hasattr(self,"readiness_pages"):
                payload=self.readiness_pages[wire[5]]
            elif wire[5]:
                payload=struct.pack("<8BHiiiIHHB",1,wire[5],1,1,0,0,1,0,50,-9000,9000,-15000,60000,333,60,10)
            else:
                terminal=self.probe_count==1000 if hasattr(self,"probe_count") else False
                failed=terminal and self.fault in ("follow","t22_follow")
                payload=struct.pack("<6BI",1,0,4 if failed else 2,13 if failed else 0,63,0,40)
                payload+=b"".join(struct.pack("<iH",0x301+j if getattr(self,"version",None) in (b"0.4.3",b"0.4.4",b"0.4.5",b"0.4.6") else -12,0x240) for j in range(6))
        elif cmd == 0x38:
            assert self.polls == 240 and wire[5:-2] == ((b"T22" if getattr(self,"characterize",False)==2 else b"T20C" if getattr(self,"characterize",False) else b"T20") if hasattr(self,"pages") else (b"T10", b"T11A", b"T11B")[self.bench])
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
        elif cmd == 0x39 and wire[5:-2]:
            assert self.probe_count==1000
            payload=self.pages[wire[5]]
        elif cmd == 0x39:
            for i in range(min(5, self.total-self.probe_count)):
                self.probe_count += 1
                k = STARTUP_FRAMES + 1200 + self.probe_count
                frame = telem(k, self.probe_count)
                self.buf += corrupt(frame) if self.fault == "probe_crc" and self.probe_count == 3 else frame
            done = int(self.probe_count == self.total)
            payload = PROBE.pack(6 if done else 3, 0, 0, 3, done, 63, 63, 63,
                                 self.total, self.total, 6*self.total, self.total, self.total-1, 9998, 10002, 900, 2200, 3500, 5, 0,
                                 *([self.total, 0x240]*6))
            if done and self.fault=="follow":
                payload=PROBE.pack(7,13,3,3,1,63,35,63,929,928,5574,929,928,10000,10006,
                                   1002,2186,2664,0,0x283,*([928,0x240]*6))
            if done and self.fault=="t22_follow":
                payload=PROBE.pack(7,13,3,3,1,63,3,63,151,150,906,151,150,10000,10006,
                                   1002,2186,2664,0,0x283,151,0x240,151,0x240,*([150,0x240]*4))
        elif cmd == 13:
            assert wire[5:-2] == b"T09" and not self.started and not self.powered
            self.started = True
            payload = b""
        else:
            assert cmd == 14 and self.started
            self.polls += 1
            for i in range(5):
                k = (self.polls - 1) * 5 + i + 1
                frame = telem(STARTUP_FRAMES+k)
                self.buf += corrupt(frame) if self.fault == "scan_crc" and k == 3 else frame
            state = 3 if self.polls == 240 else 2
            payload = HEADER.pack(state, 0, 6, 0, 0x6064, k, k, 2) + b"".join(AXIS.pack(0x240,100,0x301+j if getattr(self,"version",None) in (b"0.4.3",b"0.4.4",b"0.4.5",b"0.4.6") else -12,1) for j in range(6)) + bytes(4)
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
    bad = Link(bench=1, fault="handoff_crc")
    log = {}
    try:
        run(bad, log, bench=1)
        raise AssertionError("ignored bad CRC")
    except ValueError:
        assert not bad.started and log["first_crc"]["command"] == 4
print("PASS T11 host: HOLD, motion, STOP, build mismatch, CRC, release masks and thresholds")


def expect_fail(link, reason, **options):
    log = {}
    try:
        run(link, log, **options)
        raise AssertionError(f"Unexpected PASS: {reason}")
    except (ValueError, TimeoutError) as exc:
        assert reason in str(exc), str(exc)
    return log


with patch("group_test.time.sleep"):
    # Start in the middle of a telemetry frame, then find a CRC-bad candidate.
    # These bytes precede the first valid telemetry and remain visible in the log.
    initial = telem(0)[83:] + corrupt(telem(0)) + b"".join(telem(k) for k in range(1, 101))
    link = Link(initial=initial)
    log = {}
    run(link, log, probe=True)
    assert log["host_version"] == "0.5.0" and log["version"] == "0.3.2b"
    assert log["uart_startup"]["qualified"] and log["uart_startup"]["crc_errors"] >= 1
    assert log["uart_startup"]["discarded_bytes"] > 0
    assert log["uart"]["crc_errors"] == log["uart"]["discarded_bytes"] == 0
    assert all(log["mcu_uart_before"][k] == log["mcu_uart_after"][k] == 0
               for k in ("rx_crc_errors", "rx_overflow"))
    assert probe_passed(log["probe"])

    # Every possible initial offset of the 207-byte V3 payload frame.
    for extended in (False, True):
        clean = b"".join(telem(k, extended=extended) for k in range(1, 101))
        prior = telem(0, extended=extended)
        for offset in range(1, len(prior)):
            link = Link(initial=prior[offset:]+clean)
            log = {}
            with patch("builtins.print"):
                assert synchronize(link, bytearray(), log)[0] == 100
            assert log["uart_startup"]["qualified"] and not link.writes
    # Every fault after the first valid frame fails, even in the same serial read.
    for wire, reason in (
        (telem(1)+corrupt(telem(2))+telem(3), "framing failed"),
        (telem(1)+b"garbage!"+telem(2), "framing failed"),
        (telem(1)+telem(3), "sequence failed"),
        (telem(1)+telem(1), "sequence failed"),
        (telem(1)+telem(2, tick=10), "sequence failed"),
        (telem(1)+telem(2, fault=1), "MCU counters"),
        (telem(1)+packet(0x84, 1, b"stale"), "Unexpected UART response"),
    ):
        link = Link(initial=wire)
        log = expect_fail(link, reason, probe=True)
        assert not link.writes and not log["uart_startup"]["qualified"]

    # All 100 clean samples are required; a silent link cannot send an RPC.
    from itertools import count
    link = Link(initial=telem(1))
    ticks = count(step=.1)
    with patch("group_test.time.monotonic", side_effect=lambda: next(ticks)):
        log = expect_fail(link, "qualification timed out", probe=True)
    assert not link.writes and not log["uart_startup"]["qualified"]

    # 32-bit rollover in both timestamp and sequence, plus partial next frame.
    link = Link(initial=b"".join(telem(k, tick=0xfffffff0+10*(k-0xfffffffe))
                                 for k in range(0xfffffffe, 0xfffffffe+100)) + telem(98)[:4])
    buf = bytearray()
    log = {}
    assert synchronize(link, buf, log)[0] == 97
    assert buf == telem(98)[:4]
    assert log["uart_startup"]["qualified"]

    # No CRC/gap/garbage exemption after qualification (including first RPC).
    for fault in ("handoff_crc", "handoff_gap", "handoff_noise", "scan_crc", "probe_crc"):
        for bench in (0, 1):
            link = Link(bench=bench, fault=fault)
            log = expect_fail(link, "UART integrity failed", probe=not bench, bench=bench)
            assert log["uart_startup"]["qualified"]
            if fault.startswith("handoff"):
                assert link.writes == [4]
            elif fault == "scan_crc":
                assert 0x38 not in link.writes
            else:
                assert link.writes.count(0x39) == 1

    for fault in ("mcu_before", "mcu_after"):
        link = Link(fault=fault)
        log = expect_fail(link, "MCU UART diagnostic errors", probe=True)
        assert log["mcu_uart_before" if fault == "mcu_before" else "mcu_uart_after"]["rx_crc_errors"]
        assert (0x38 in link.writes) == (fault == "mcu_after")

print("PASS v0.3.2b passive UART qualification, startup-only CRC separation, continuity, rollover, fail-closed T09/T10/T11 and MCU diagnostics")

with patch("group_test.time.sleep"):
    link = Link(fault="handoff_stale")
    log = expect_fail(link, "Unexpected UART response", probe=True)
    assert link.writes == [4] and log["last_rpc"] == dict(command=4, seq=1, count=1, tx_bytes=7)
    assert log["unexpected_response"] == dict(expected_cmd=0x84, expected_seq=1, received_hex="8eff00")
print("PASS stale CRC-valid response still fails, exact RPC and received bytes logged")

# Full T12 UART host flow, modeling 20 ms/active RPC and all 1000 real
# epoch notifications. The native C tests independently cover the same ring.
import struct
import shadow_test as sh

class ShadowLink(Link):
    def __init__(self, fault=None):
        super().__init__()
        self.shadow_fault = fault
        self.active = False
        self.head = self.tail = self.held = self.ticks = self.peak = 0
        self.low = 64
        self.hash = sh.HASH_INIT
        self.ended = False
        self.state = 0
        self.aborted = False

    def consume(self):
        if not self.active or self.aborted:
            return
        for _ in range(min(2, 1000-self.ticks)):
            self.ticks += 1
            if self.state == 4:
                self.held += 1
            elif self.tail == self.head:
                self.state = 5
            else:
                self.state = 2
                for b in sh.point(self.tail):
                    self.hash = ((self.hash ^ b)*16777619) & 0xffffffff
                self.tail += 1
                self.low = min(self.low,self.head-self.tail)
                if self.ended and self.tail==self.head:
                    self.state=4
            self.buf += telem(STARTUP_FRAMES+1200+self.ticks,self.ticks)

    def write(self,wire):
        cmd,seq=wire[3:5]
        p=wire[5:-2]
        if cmd not in (4,0x12,0x34,0x35,0x36,0x38,0x39,0x3c):
            return super().write(wire)
        self.writes.append(cmd)
        self.consume()
        if cmd==4:
            data=b"0.3.3"
        elif cmd==0x34:
            assert p==struct.pack("<HBHBBB",10,32,0,3,0,60)
            self.state=1
            data=bytes([64,3])
        elif cmd==0x35:
            first,=struct.unpack_from("<I",p)
            assert first==self.head and 1<=len(p[4:])//30<=3
            n=len(p[4:])//30
            assert p[4:]==b"".join(sh.point(i) for i in range(first,first+n))
            self.head+=n
            self.peak=max(self.peak,self.head-self.tail)
            assert self.head-self.tail<=64
            data=sh.SHORT.pack(self.state,self.head-self.tail,self.head,self.tail)
        elif cmd==0x36:
            self.ended=True
            data=sh.SHORT.pack(self.state,self.head-self.tail,self.head,self.tail)
        elif cmd==0x38:
            assert p==b"T12" and self.polls==240 and self.head==60
            self.active=True
            data=b""
        elif cmd==0x12:
            self.aborted=True
            self.state=5
            data=b""
        elif cmd==0x39:
            done=int(self.ticks==1000 or self.aborted)
            data=PROBE.pack(7 if self.aborted else 6 if done else 3,15 if self.aborted else 0,3 if self.aborted else 0,3,done,63,63,63,
                self.ticks,self.ticks,6*self.ticks,self.ticks,max(0,self.ticks-1),
                9998,10002,900,2200,3500,5,0,*([self.ticks,0x240]*6))
        else:
            err=int(self.state==5 or (self.shadow_fault=="underflow" and self.active))
            digest=self.hash ^ int(self.shadow_fault=="hash" and self.ticks==1000)
            data=sh.REPORT.pack(self.state,err,10 if self.state else 0,32 if self.state else 0,
                               self.head,self.tail,self.ticks,self.held,self.peak,self.low,digest)
        self.buf += packet(cmd|128,seq,b"\0"+data)
        return len(wire)

with patch("group_test.time.sleep"):
    log={}
    with patch("builtins.print"):
        run(ShadowLink(),log,probe=True,shadow=True)
    assert sh.passed(log["shadow"]) and probe_passed(log["probe"])
    for fault, reason in (("underflow","shadow/CAN fault"),("hash","shadow terminal")):
        with patch("builtins.print"):
            link=ShadowLink(fault)
            badlog=expect_fail(link,reason,probe=True,shadow=True)
            assert badlog["after_probe"]["preop"]==63 and "mcu_uart_after" in badlog
            if fault=="underflow":
                assert "first_shadow_failure" in badlog and 0x12 in link.writes
                assert not set(link.writes[link.writes.index(0x12)+1:]) & {0x34,0x35,0x36}

    with patch("builtins.print"):
        expect_fail(Link(),"requires firmware 0.3.3",probe=True,shadow=True)
print("PASS T12 host concurrent streaming, credit, version, hash and error gates")

if len(sys.argv)==2:
    all_pages=[bytes.fromhex(x) for x in Path(sys.argv[1]).read_text().splitlines()
               if x and all(c in "0123456789abcdef" for c in x)]
    pages=all_pages[:8]
    with patch("group_test.time.sleep"):
        link=Link()
        link.pages=pages
        log={}
        run(link,log,probe=True,wire=True)
        assert len(log["profiles"])==6 and log["first_rx_fault"] is None
        assert log["home_wire"]["replies"]==48 and len(log["wire_values_raw"])==6
        assert not log["motion_authorized"]
        for page,offset,why in [(0,4,"Incomplete"),(1,1,"invalid page"),(6,2,"invalid driver")]:
            link=Link()
            link.pages=list(pages)
            data=bytearray(pages[page])
            data[offset]^=1
            link.pages[page]=bytes(data)
            failed=expect_fail(link,why,probe=True,wire=True)
            assert "mcu_uart_after" in failed
        link=Link(fault="follow")
        link.pages=list(pages)
        header=bytearray(pages[0])
        header[2:6]=bytes([47,47,47,7])
        link.pages[0]=bytes(header)
        link.pages[7]=struct.pack("<4B3H2BHiii",1,7,1,2,929,35,0x283,8,1,0x240,-5,-3,1)
        failed=expect_fail(link,"failed or unstable",probe=True,wire=True)
        assert failed["first_rx_fault"]["velocity_nonzero"]
        assert failed["wire_values_raw"][5]["603F"] is None
        assert "mcu_uart_after" in failed and failed["after_probe"]["preop"]==63
        expect_fail(Link(),"T20 requires firmware",probe=True,wire=True)
    with patch("group_test.time.sleep"):
        for version,mode in ((b"0.4.3",False),(b"0.4.3",True),(b"0.4.4",False),(b"0.4.4",True),(b"0.4.5",False),(b"0.4.5",True)):
            link=Link()
            link.version=version
            link.characterize=mode
            link.pages=all_pages[15:30] if mode else all_pages[:15]
            log={}
            run(link,log,probe=True,wire=True,characterize=mode)
            assert log["feedback_characterization"]["complete"]
            assert log["feedback_characterization"]["all_velocity_samples_zero"] != mode
            assert log["runtime_after"]["state"]==2
            if mode:
                assert log["transport_completed"] and not log["standstill_qualified"]
                assert log["feedback_characterization"]["axes"][1]["positive"]==1
        link=Link()
        link.version=b"0.4.3"
        link.characterize=True
        link.pages=list(all_pages[15:30])
        link.pages[8]=all_pages[8] # wrong mode must fail
        failed=expect_fail(link,"policy mismatch",probe=True,wire=True,characterize=True)
        assert not failed["transport_completed"] and "mcu_uart_after" in failed
        # Terminal failure: an actual out-of-policy sample must remain visible
        # even when 48 uploads and all paired PDOs did not complete.
        link=Link(fault="follow")
        link.version=b"0.4.3"
        link.characterize=True
        link.pages=list(all_pages[15:30])
        header=bytearray(link.pages[0])
        header[2:6]=bytes([47,47,47,7])
        link.pages[0]=bytes(header)
        anchor=0x303
        link.pages[7]=struct.pack("<4B3H2BHiii",1,7,1,2,929,35,0x283,8,1,0x240,anchor,anchor,2)
        for j in range(6):
            a=0x301+j
            fault_axis=j==2
            link.pages[9+j]=struct.pack("<2B6H5i2I",1,9+j,929 if fault_axis else 928,
                int(fault_axis),0,int(fault_axis),929 if fault_axis else 0,929 if fault_axis else 0,
                a,a,a,0,2 if fault_axis else 0,0,0)
        failed=expect_fail(link,"failed or unstable",probe=True,wire=True,characterize=True)
        assert failed["first_rx_fault"]["velocity_raw"]==2
        assert failed["feedback_characterization"]["axes"][2]["vel_max"]==2
        assert not failed["feedback_characterization"]["complete"]
        assert failed["runtime_after"]["state"]==4 and "mcu_uart_after" in failed
        assert not failed["transport_completed"] and not failed["standstill_qualified"]
        link=Link()
        link.pages=pages
        failed=expect_fail(link,"requires firmware 0.4.3",probe=True,wire=True,characterize=True)
        assert 0x38 not in link.writes
    with patch("group_test.time.sleep"):
        link=Link()
        link.version=b"0.4.5"
        link.characterize=2
        link.pages=all_pages[30:130]
        log={}
        run(link,log,probe=True,wire=True,characterize=2)
        q=log["feedback_qualification"]
        assert q["replay_verified"] and q["trace_complete"] and q["raw_quiet_candidate"]
        assert q["group_tail"]==849 and len(q["trace"])==1000
        assert q["axes"][3]["nonzero"]==20 and q["axes"][2]["changes"]==2
        assert log["transport_completed"] and not log["standstill_qualified"] and not log["motion_authorized"]
        # v0.4.6 exposes the same completed T22 trace as history only.
        link=Link()
        link.version=b"0.4.6"
        link.characterize=2
        link.pages=all_pages[30:130]
        link.readiness_pages={7:struct.pack("<10B2H",1,7,2,0,63,0,63,63,0,0,1000,q["group_tail"])}
        for j,a in enumerate(q["axes"]):
            link.readiness_pages[8+j]=struct.pack("<2B6H",1,8+j,8191,19,0,a["tail"],a["changes"],a["nonzero"])
        newest={}
        run(link,newest,probe=True,wire=True,characterize=2)
        assert newest["commissioning_readiness"]["historical_group_tail"]==849
        assert not newest["commissioning_readiness"]["homing_ready"]
        link=Link()
        link.version=b"0.4.5"
        link.characterize=2
        link.pages=all_pages[130:230]
        activity={}
        run(link,activity,probe=True,wire=True,characterize=2)
        assert activity["transport_completed"] and not activity["feedback_qualification"]["raw_quiet_candidate"]
        assert activity["feedback_qualification"]["group_tail"]==0 and not activity["standstill_qualified"]
        for page,offset,reason in [(15,6,"replay mismatch"),(16,5,"invalid sample code"),(16,2,"invalid trace page"),(99,5,"replay mismatch")]:
            link=Link()
            link.version=b"0.4.5"
            link.characterize=2
            link.pages=list(all_pages[30:130])
            data=bytearray(link.pages[page])
            data[offset]=255 if page==16 and offset==5 else data[offset]^1
            link.pages[page]=bytes(data)
            failed=expect_fail(link,reason,probe=True,wire=True,characterize=2)
            assert not failed["transport_completed"] and "mcu_uart_after" in failed
            assert not failed["feedback_qualification"]["raw_quiet_candidate"]
        link=Link(fault="t22_follow")
        link.version=b"0.4.5"
        link.characterize=2
        link.pages=all_pages[230:259]
        failure=expect_fail(link,"failed or unstable",probe=True,wire=True,characterize=2)
        assert failure["failure_domain"]=="raw_observation_envelope"
        assert failure["feedback_qualification"]["replay_verified"]
        assert len(failure["feedback_qualification"]["trace"])==150
        assert failure["first_rx_fault"]["velocity_raw"]==2
        assert not failure["transport_completed"] and not failure["standstill_qualified"]
        assert "mcu_uart_after" in failure and failure["runtime_after"]["state"]==4
        link=Link()
        link.version=b"0.4.4"
        link.pages=all_pages[30:130]
        failed=expect_fail(link,"T22 requires firmware 0.4.5",probe=True,wire=True,characterize=2)
        assert 0x38 not in link.writes
    print("PASS T22 full C-to-UART trace replay, raw candidate without motion, corrupted header/page/code and old firmware refusal")
    print("PASS T20C host completed characterization, mode mismatch, old firmware refusal")
    print("PASS T20 C terminal pages through Python UART, version, corrupted pages and driver status")

from home_wire import read_fault
for position,velocity,flags in [(-3,1,2),(-10,0,1),(-10,-1,3),(-1,-1,2)]:
    log={"probe":dict(error=13,fault_id=0x283,cycles=929)}
    packed=struct.pack("<4B3H2BHiii",1,7,1,flags,929,65535,0x283,8,1,0x240,-5,position,velocity)
    read_fault(lambda cmd,page: packed,log)
    fault=log["first_rx_fault"]
    assert fault["position_raw"]==position and fault["velocity_raw"]==velocity
    assert fault["position_exceeded"]==bool(flags&1)
    try:
        read_fault(lambda cmd,page: packed[:3]+bytes([flags^1])+packed[4:],log)
    except ValueError:
        pass
    else:
        raise AssertionError("accepted bad FOLLOW flags")
print("PASS synthetic J3 FOLLOW diagnosis and rejected inconsistent flags")

with patch("group_test.time.sleep"):
    link=Link()
    link.version=b"0.4.6"
    link.readiness_pages={7:struct.pack("<10B2H",1,7,2,0,63,1,63,0,0,0,0,0)}
    for j in range(8,14):
        link.readiness_pages[j]=struct.pack("<2B6H",1,j,8191,19,0,0,0,0)
    log={}
    run(link,log,readiness=True)
    assert log["commissioning_readiness"]["config_blocked_mask"]==63
    assert not log["homing_ready"] and not log["motion_authorized"]
    assert set(link.writes)<={4,7,8,13,14,0x41}
    link=Link()
    link.version=b"0.4.5"
    link.readiness_pages={}
    expect_fail(link,"T23 requires firmware",readiness=True)
    assert 13 not in link.writes
print("PASS T23 serial locked inventory and read-only evidence, no probe or actuation request")

class HomeLink(Link):
    def __init__(self,valid=1):
        super().__init__()
        self.bench=3
        self.total=1500
        self.valid=valid

    def write(self,wire):
        cmd,seq=wire[3:5]
        if cmd==4:
            payload=b"0.4.7"
        elif cmd==0x38:
            assert wire[5:-2]==b"HOME\x10" and self.polls==240
            payload=b""
        elif cmd==0x3b:
            done=int(self.probe_count==self.total)
            payload=struct.pack("<8BH6iB",3,25 if done else 0,16,16*done,9*done,
                                5,63*done,done,300*done,0,0,0,0,12693*done,0,self.valid)
        else:
            return super().write(wire)
        self.writes.append(cmd)
        self.buf+=packet(cmd|128,seq,b"\0"+payload)
        return len(wire)

with patch("group_test.time.sleep"):
    for valid,mask in ((0,16),(1,8)):
        link=HomeLink(valid)
        expect_fail(link,"HOME locked",bench=3,home_mask=mask)
        assert 13 not in link.writes and 0x38 not in link.writes
    log={}
    run(HomeLink(),log,bench=3,home_mask=16)
    assert log["drive"]["zero_raw"][4]==12693
print("PASS HOME host rejects empty/mismatched installation before T09, explicit mask and terminal report")

class PersistentHomeLink(HomeLink):
    def write(self, wire):
        cmd, seq = wire[3:5]
        if cmd == 4:
            payload = b"0.4.8"
        elif cmd in (0x3b, 0x12):
            if cmd == 0x12:
                assert self.probe_count == 1495 and not self.stopped
                self.stopped = True
            homed = self.probe_count >= 1485
            done = self.probe_count == self.total
            assert not done or self.stopped
            payload = struct.pack("<8BH6iB", 3, 25 if done else 18 if homed else 0,
                                  16, 16*homed, 9*homed, 5, 63*done, done,
                                  11*homed, 0, 0, 0, 0, 12693*homed, 0, 1)
        else:
            return super().write(wire)
        self.writes.append(cmd)
        self.buf += packet(cmd|128, seq, b"\0"+payload)
        return len(wire)

with patch("group_test.time.sleep"):
    link = PersistentHomeLink()
    log = {}
    run(link, log, bench=3, home_mask=16, home_stop=lambda: link.probe_count >= 1495)
    assert link.stopped and link.writes.count(0x12) == 1
    assert log["drive"]["finished"] and log["drive"]["zero_raw"][4] == 12693
print("PASS v0.4.8 HOME host holds after homing, sends explicit STOP and verifies disabled PRE-OP")

class LocalHomeStatusLink(Link):
    def write(self, wire):
        cmd, seq = wire[3:5]
        if cmd == 4:
            payload = b"0.5.0"
        elif cmd == 0x3b:
            payload = struct.pack("<8BH6i7B", 4, 26, 63, 63, 9, 5, 0, 0, 100,
                                  -21333, 46933, 39822, -33920, 12693, -12480,
                                  1, 63, 4, 3, 3, 0, 0)
            payload+=struct.pack("<BBHBIBBBHHiiiBHHB",0,0,0,0,0,8,4,3,0x2237,12,16906,16000,16904,3,1485,1500,3)
        elif cmd == 0x39:
            self.buf += telem(STARTUP_FRAMES+1, 500)
            payload = PROBE.pack(3, 0, 0, 3, 0, 63, 63, 63,
                                 500, 499, 3000, 500, 499, 9998, 10002,
                                 900, 2200, 3500, 5, 0, *([500, 0x237]*6))
        elif cmd == 14:
            payload = HEADER.pack(4,11,4,0,0x606c,0,0,0) + AXIS.pack(0,0,0,0)*6 + struct.pack("<I",2)
        else:
            raise AssertionError(f"Local status emitted an unexpected RPC {cmd:#x}")
        self.writes.append(cmd)
        self.buf += packet(cmd|128, seq, b"\0"+payload)
        return len(wire)

link = LocalHomeStatusLink()
log = {}
run(link, log, local_status=True)
assert link.writes == [4, 0x3b, 0x39, 14]
assert log["local"]["enabled"] == log["local"]["homed"] == 63
assert log["local"]["group"]["detail"] == 2 and log["local"]["group"]["index"] == 0x606c
assert log["local"]["home_error"]==8 and log["local"]["home_fault_actual"]==16906 and log["local"]["servo_online"]==3
assert log["local"]["parked"] and log["local"]["servo_lock_ack"] == 3
print("PASS local HOME status snapshot is read-only and decodes torque and park state")

class RobotLinkStatus(LocalHomeStatusLink):
    def write(self,wire):
        result=super().write(wire)
        if wire[3]==0x39:
            old=telem(STARTUP_FRAMES+1,500)
            self.buf=self.buf.replace(old,packet(0xc0, (230+STARTUP_FRAMES)%256,
                                       struct.pack("<I",STARTUP_FRAMES*20)+bytes(80)))
        return result

initial=b"".join(packet(0xc0,(230+k)%256,struct.pack("<I",20*k)+bytes(80))
                 for k in range(STARTUP_FRAMES))
link=RobotLinkStatus(initial=initial)
log={}
run(link,log,local_status=True)
assert log["local"]["zero_raw"][5]==-12480 and link.writes==[4,0x3b,0x39,14]
print("PASS read-only local status on ROS telemetry with 8-bit rollover and J6 PP offset")
