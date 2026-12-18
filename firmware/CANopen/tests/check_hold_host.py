import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from hold_test import STATUS, decode_status, wait_reason, output_paths, CommandRejected, admission_name
from tempfile import TemporaryDirectory
payload=STATUS.pack(1,0,0,0,0,0,0,0,0,0,0,0,0,0,*([127]*6),*([0]*6),*([0xffffffff]*6),2,0,216,0,255,255,1,63,63,1,0,0,0,0,0,0,0,0,0)
assert len(payload)==95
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
print("PASS v0.1.7 status decoding and host diagnostic reasons")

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
from hold_test import run, STATUS_FIELDS, POST_STATUS
from monitor import packet, BASE, EXTRA, MOTION, BASE_FIELDS, EXTRA_FIELDS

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
            tail=b"\0"+b"0.1.7"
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
        wire=packet(0xc0,self.counter&255,BASE.pack(*(base[k] for k in BASE_FIELDS))+EXTRA.pack(*(extra[k] for k in EXTRA_FIELDS))+MOTION.pack(0,0,0,0,0,0,0))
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

class MotionLink(FakeLink):
    def __init__(self, direction, enabled=True, frozen=False, fault=None, profile="linear"):
        super().__init__("motion")
        self.direction=direction
        self.enabled=enabled
        self.frozen=frozen
        self.cycle=0
        self.fault=fault
        self.profile=profile
        self.ramp=512 if profile=="quintic" else 256
        self.total=300+2*self.ramp
        self.status_reads=0
    def write(self, wire):
        cmd,seq=wire[3:5]
        self.commands.append(cmd)
        if cmd==4:
            tail=b"\0"+b"0.1.7"
        elif cmd==8:
            values=dict.fromkeys(STATUS_FIELDS,0)
            values.update(configured_node=1,permit=1,live=63,preop=63,tx_idle=1,
                          motion_enabled=int(self.enabled),last_start_reason=255,last_start_status=255)
            values.update({f"nmt{i}":127 for i in range(1,7)})
            if self.fault is not None and self.cycle>=148:
                self.status_reads+=1
                values.update(stage=25,error=15,node=1,reference=123,hold_cycles=144,cycles=148,
                              nmt=5,direction_raw=self.direction&255,emergency_attempted=1,emergency_queued=1,
                              recovery=2 if self.status_reads==1 else (5 if self.fault else 6),
                              recovery_sw_valid=int(self.status_reads>1 and self.fault),
                              recovery_sw=64 if self.status_reads>1 and self.fault else 0)
            elif self.cycle>=self.total+56:
                values.update(stage=24,node=1,reference=123,hold_cycles=self.total,cycles=self.total+56,nmt=127,profile=int(self.profile=="quintic"),
                              guard_mask=62,guard_reads=self.total+6,direction_raw=self.direction&255)
                values.update({f"guard_sw{i}":64 for i in range(2,7)})
            tail=b"\0"+STATUS.pack(*(values[k] for k in STATUS_FIELDS))
        elif cmd==9:
            tail=b"\0"+POST_STATUS.pack(1,1,0,50,50,123,123,0,0,0,0) if self.fault is None else b"\0"+POST_STATUS.pack(0,0,0,0,0,0,0,0,0,0,0)
        elif cmd==0x50:
            assert wire[5:11]==(b"QUIN" if self.profile=="quintic" else b"MOVE")+bytes([1,self.direction&255])
            self.after_start=True
            tail=b"\0"
        elif cmd in (0x57,0x55):
            tail=b"\0"
        else:
            raise AssertionError(cmd)
        self.replies.append(packet(cmd|0x80,seq,tail))
        return len(wire)
    def read(self,n):
        self.clock+=0.01; self.counter+=1
        base=dict.fromkeys(BASE_FIELDS,0)
        base.update(permit=1,flags=0xbf)
        extra=dict.fromkeys(EXTRA_FIELDS,0)
        extra.update(telemetry_seq=self.counter,mcu_tick_ms=self.counter*10,mcu_us=self.counter*10000)
        sample=MOTION.pack(0,0,0,0,0,0,0)
        if self.after_start:
            self.cycle=min(148 if self.fault is not None else self.total+56,self.cycle+1)
            k=max(0,self.cycle-4)
            def excursion(t):
                t=max(0,min(self.ramp,t))
                if self.profile=="linear":return t
                u=t/self.ramp
                return round(256*(10*u**3-15*u**4+6*u**5))
            offset=excursion(k-100) if k<100+self.ramp+100 else 256-excursion(k-200-self.ramp)
            base.update(step=25 if self.fault is not None and self.cycle==148 else 24 if self.cycle==self.total+56 else 18, cycle=self.cycle,
                        pos1=123+(0 if self.frozen else self.direction*offset),
                        sw1=64 if self.cycle==self.total+56 else 39)
            sample=MOTION.pack(123+self.direction*offset,self.cycle,1,18,2,0,0)
            if self.cycle>=self.total+6:
                base.update(pos1=123,sw1=64,step=24 if self.cycle==self.total+56 else 26)
                sample=MOTION.pack(123,self.cycle,0,21 if self.cycle==self.total+6 else 26,4,0,0)
            base["node"]=1
            base["vel1"]=3 if offset and not self.frozen else 0
            extra.update(sync_events=self.cycle,sync_periods=self.cycle-1,
                         sync_min_us=9990,sync_max_us=10010)
        wire=packet(0xc0,self.counter&255,BASE.pack(*(base[k] for k in BASE_FIELDS))+EXTRA.pack(*(extra[k] for k in EXTRA_FIELDS))+sample)
        wire+=b"".join(self.replies);self.replies.clear()
        return wire

for direction,enabled,frozen,want in [(1,True,False,"PASS"),(-1,True,False,"PASS"),
                                      (1,True,True,"FAIL"),(1,False,False,"FAIL")]:
    link=MotionLink(direction,enabled,frozen)
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
        result=run(SimpleNamespace(node=1,direction=direction),link,csv.writer(io.StringIO()))
    assert result["result"]==want,result
    assert link.commands.count(0x50)==int(enabled)
print("PASS mocked T05 host: both directions, frozen feedback refused, motion-locked build refused")

for confirmed in (True,False):
    link=MotionLink(1,fault=confirmed)
    output=io.StringIO()
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(output):
        result=run(SimpleNamespace(node=1,direction=1),link,csv.writer(io.StringIO()))
    assert result["result"]=="FAIL" and result["status"]["error"]==15
    assert result["status"]["recovery"]==(5 if confirmed else 6)
    assert link.status_reads>=2 and link.commands.count(0x50)==1
    assert ("reported disabled Statusword" in output.getvalue())==confirmed
    assert "use independent cutoff immediately" in output.getvalue()
print("PASS mocked T05 fault: wait for bounded recovery result, original failure retained, never claim physical safety")

for direction in (1,-1):
    link=MotionLink(direction,profile="quintic")
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
        result=run(SimpleNamespace(node=1,direction=direction,profile="quintic"),link,csv.writer(io.StringIO()))
    assert result["result"]=="PASS" and result["status"]["hold_cycles"]==1324,result
    assert result["equivalent_peak_lag_ms"] is None and result["profile"]=="quintic"
print("PASS mocked quintic host both directions, profile/cycle verification, no linear lag estimate")

# Separate passive release diagnostics from active tracking metrics.
class ReleaseLink(MotionLink):
    def __init__(self, drift, stable):
        super().__init__(-1,profile="quintic")
        self.drift=drift;self.stable=stable
    def write(self,wire):
        if wire[3]==9:
            self.commands.append(9)
            self.replies.append(packet(0x89,wire[4],b"\0"+POST_STATUS.pack(
                1,1,1,50,self.stable,123,123-self.drift,self.drift,self.drift,self.drift,6)))
            return len(wire)
        return super().write(wire)
for drift,stable,want in ((12,10,"PASS"),(17,10,"FAIL"),(12,9,"FAIL")):
    link=ReleaseLink(drift,stable)
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
        result=run(SimpleNamespace(node=1,direction=-1,profile="quintic"),link,csv.writer(io.StringIO()))
    assert result["result"]==want and result["motion_result"]=="PASS" and result["release_warning"],result
    assert result["post_disable_result"]==want
print("PASS host separates active motion and post-disable acceptance including release warning and unstable/excess drift")
