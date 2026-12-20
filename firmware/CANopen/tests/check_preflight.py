"""Replay installed T14 raw values, substituting four synthetic OD values per node."""
import json
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, "tools")
import home_preflight as pf
from group_test import run, STARTUP_FRAMES
from hold_test import STATUS, STATUS_FIELDS
from commission import DIAG, load_eds
from monitor import packet, BASE, EXTRA, MOTION

transport = "--transport" in sys.argv
shadow = len(sys.argv)==4
installed = transport or "--installed" in sys.argv
rows = json.loads(Path("tests/t16_raw.json" if installed else "tests/t14_raw.json").read_text())
if shadow:
    rows = json.loads(Path("tests/t18_raw.json").read_text())
for j, row in enumerate(rows):
    if transport and not shadow:
        row[3:7] = [0,1000+j,2000+j,3000+j]
        row[12] = 8 if j!=3 else 6
    if not installed: row[3:7] = [j % 2, 0xfffffffe, 14, 1]
eds = load_eds()
lines = []
for i, (idx, sub, width) in enumerate(pf.TRANSPORT if transport else pf.OBJECTS):
    key = f"{idx:04X}" + (f"sub{sub:X}" if sub else "")
    obj = eds[next(k for k in eds.sections() if k.lower() == key.lower())]
    assert {2:1,3:2,4:4,5:1,6:2,7:4}[int(obj["DataType"],0)] == width
    lines.extend(f"{idx} {sub} {width} {row[i]}" for row in rows)
data = subprocess.check_output(([sys.argv[1], "T18"] if transport else [sys.argv[1]]), input="\n".join(lines), text=True)
if shadow:
    for case in range(8):
        reply = subprocess.check_output([sys.argv[3],str(case)],input="\n".join(lines).encode())
        if not case:
            report = reply
initial, done, *pages, failed = map(bytes.fromhex, data.splitlines())
assert len(pages) == 30


class Link:
    def __init__(self, fault):
        self.buf = bytearray()
        self.fault = fault
        self.started = self.count = 0
        for i in range(1, STARTUP_FRAMES+1):
            self.buf += packet(0xc0, i, bytes(BASE.size) + EXTRA.pack(i,10*i,*([0]*22)) + bytes(MOTION.size))

    def read(self, count):
        chunk = bytes(self.buf[:73])
        del self.buf[:73]
        return chunk

    def write(self, wire):
        cmd, seq = wire[3:5]
        p = wire[5:-2]
        if cmd == 4:
            if transport:
                result = b"0.3.8" if self.fault=="old" else (b"0.4.0" if shadow else b"0.3.9")
            else:
                result = b"0.3.6a" if self.fault == "old" else (b"0.3.8" if installed else b"0.3.7")
        elif cmd == 7:
            result = DIAG.pack(*([0]*9))
        elif cmd == 8:
            status = dict(live=63, preop=63, tx_idle=1, permit=int(self.started and self.fault=="permit"))
            result = STATUS.pack(*(status.get(k,0) for k in STATUS_FIELDS))
        else:
            assert cmd == 0x3f
            if p == (b"T18!" if transport else b"T16!"):
                self.started += 1
                result = b""
            elif shadow and p == b"T19!":
                assert self.count == 30
                result = b""
            elif shadow and p == b"\x02":
                result = report
            elif p == b"\0":
                result = done if self.started else initial
                if self.started and self.fault == "foreign": result = initial
                if self.started and self.fault == "timeout": raise TimeoutError("UART timeout")
                if self.count == 30 and self.fault == "reset":
                    result = failed
            else:
                assert self.started == 1 and p == bytes([1,1+self.count//5,self.count%5])
                result = bytearray(pages[self.count])
                if self.count == 0:
                    if self.fault == "abi": result[0] = 1
                    if self.fault == "abort": result[4+3*9+4] = 3
                    if self.fault == "width": result[4+3*9+7] = 1
                    if self.fault == "drift": result[4+2*9+5] += 5
                self.count += 1
        self.buf += packet(cmd|128,seq,b"\0"+result)
        return len(wire)


with patch("group_test.time.sleep"):
    for fault in (None, "old", "foreign", "timeout", "reset", "permit", "abi", "abort", "width", "drift"):
        link, log = Link(fault), {}
        try:
            run(link,log,audit=True,preflight=not transport,transport=transport,home_shadow=shadow)
        except (ValueError, TimeoutError):
            assert fault and not log.get("acquisition_complete"), log
        else:
            assert not fault and log["acquisition_complete"] and link.count == 30
            assert log["timeout_conflicts"] == [4,5,6] and not log["t14_changed_nodes"]
            assert log["period_setup_nodes"] == [1,2,3,4,5,6]
            assert [r["timeout_candidate_ms"] for r in log["home_summary"]] == [50000]*3+[45000,30000,30000]
            assert [[entry["raw"] for entry in node] for node in log["home_rows"]] == rows
            for j, row in enumerate(log["home_summary"]):
                if shadow:
                    assert log["home_shadow"]["epochs"]==4157 and log["synthetic_feedback"]
                    assert not log["mode_mismatch_nodes"]
                    continue
                if transport:
                    assert log["mode_mismatch_nodes"] == [4]
                    assert "s_postdp_raw" not in row and "identity" not in row
                    assert not row["profile_units_confirmed"] and row["controlword_raw"]==0
                    assert row["profile_velocity_raw"]==1000+j
                    assert row["profile_acceleration_raw"]==2000+j and row["profile_deceleration_raw"]==3000+j
                    continue
                if installed:
                    assert row["position_internal"] == [0,8,8,-4,0,-2][j] and row["s_postdp_raw"] == 1
                else:
                    assert row["position_internal"] == -2 and row["s_postdp_raw"] == j%2
                assert "identity" not in row and row["window_consistent_with_51200"]
                assert not row["mapping_confirmed"] and not row["physical_scale_confirmed"]
        assert link.started == int(fault != "old")
        assert not log.get("motion_authorized") and not log.get("homing_ready")
print("PASS", "T19 installed T18 replay and locked simulation" if shadow else "synthetic T18" if transport else "installed T16 replay" if installed else "T14 synthetic", "C scanner to UART host, 216 EDS reads, rollover, T14 comparison, lock and fault injection")
