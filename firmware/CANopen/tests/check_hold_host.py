import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from hold_test import STATUS, decode_status, wait_reason, output_paths, CommandRejected, admission_name
from tempfile import TemporaryDirectory
payload=STATUS.pack(1,0,0,0,0,0,0,0,0,0,0,0,0,0,*([127]*6),*([0]*6),*([0xffffffff]*6),2,0,216,0,255,255,1,63,63,1,0)
assert len(payload)==80
s=decode_status(payload)
assert s["configured_node"]==1 and s["guard_age_ms6"]==0xffffffff
r=dict(flags=0xbf,phase=0,error=0,bus_error=0,permit=1)
assert "stable" in wait_reason(r,s)
r["permit"]=0
assert "START" in wait_reason(r,s)
r["flags"]=0x81
assert "Missing CAN heartbeat" in wait_reason(r,s)
r["flags"]=0xbf
s["nmt3"]=5
assert "nodes [3]" in wait_reason(r,s)
print("PASS v0.1.3b status decoding and host diagnostic reasons")

r["permit"]=1;s["nmt3"]=127;s["admission"]=5
assert "SDO errors" in wait_reason(r,s)
assert s["scan_state"]==2 and s["scan_ok_count"]==216
assert "BUSY" in str(CommandRejected(0x50,3,bytes.fromhex("d01303")))
assert "quiet" in admission_name(6)
with TemporaryDirectory() as d:
    p=Path(d)/"capture.csv"
    p.write_text("original")
    q,j=output_paths(p)
    assert q.name=="capture_r02.csv" and j.name=="capture_r02.hold.json"
    j.write_text("original report")
    q,j=output_paths(p)
    assert q.name=="capture_r03.csv" and p.read_text()=="original"
print("PASS admission status, explicit NACK decoding, collision-free output naming")

# Exercise the actual host run path using a scripted UART, including the exact
# rejected request from T04a and a lost START ACK. No real UART is opened.
import io
import csv
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch
from hold_test import run, STATUS_FIELDS
from monitor import packet, BASE, EXTRA, BASE_FIELDS, EXTRA_FIELDS

class FakeLink:
    def __init__(self, behavior):
        self.behavior=behavior
        self.clock=0.0
        self.counter=0
        self.in_waiting=0
        self.replies=[]
        self.commands=[]
        self.after_start=False
    def write(self, wire):
        cmd,seq=wire[3:5]
        self.commands.append(cmd)
        if cmd==4:
            tail=b"\0"+b"0.1.3b"
        elif cmd==8:
            values=dict.fromkeys(STATUS_FIELDS,0)
            values.update(configured_node=1,scan_state=2,scan_ok_count=216,
                          permit=1,live=63,preop=63,tx_idle=1,
                          last_start_reason=255,last_start_status=255)
            values.update({f"nmt{i}":127 for i in range(1,7)})
            if self.behavior=="badscan":
                values.update(scan_ok_count=215,admission=5)
            elif self.after_start and self.behavior=="reject":
                values.update(admission=3,last_start_reason=3,last_start_status=3)
            tail=b"\0"+STATUS.pack(*(values[k] for k in STATUS_FIELDS))
        elif cmd==0x50:
            self.after_start=True
            if self.behavior=="lost":
                return len(wire)
            assert self.behavior=="reject"
            tail=b"\x03"
        elif cmd==0x55:
            tail=b"\x02"
        else:
            raise AssertionError(cmd)
        self.replies.append(packet(cmd|0x80,seq,tail))
        return len(wire)
    def read(self,n):
        self.clock+=0.01
        self.counter+=1
        base=dict.fromkeys(BASE_FIELDS,0)
        base.update(permit=1,flags=0xbf)
        extra=dict.fromkeys(EXTRA_FIELDS,0)
        extra.update(telemetry_seq=self.counter,mcu_tick_ms=self.counter*10,mcu_us=self.counter*10000)
        wire=packet(0xc0,self.counter&255,BASE.pack(*(base[k] for k in BASE_FIELDS))+EXTRA.pack(*(extra[k] for k in EXTRA_FIELDS)))
        wire+=b"".join(self.replies);self.replies.clear()
        return wire

for behavior,expected,stops,starts in (("reject","rejected",0,1),("lost","uncertain",1,1),("badscan","not_sent",0,0)):
    link=FakeLink(behavior)
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
        result=run(SimpleNamespace(node=1),link,csv.writer(io.StringIO()))
    assert result["result"]=="FAIL" and result["start_state"]==expected,result
    assert link.commands.count(0x55)==stops and link.commands.count(0x50)==starts,link.commands
    if behavior=="reject":
        assert "BUSY" in result["reason"] and "Commissioning running" in result["reason"]
print("PASS host mocked UART: explicit NACK vs lost ACK, no automatic HOLD retry, failed scan blocks START")
