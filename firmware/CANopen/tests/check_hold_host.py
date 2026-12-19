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
print("PASS v0.3.2b status decoding and host diagnostic reasons")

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
from hold_test import run, STATUS_FIELDS, POST_STATUS, TRACE_RECORD, read_can_trace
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
            tail=b"\0"+b"0.3.2b"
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
            tail=b"\0"+b"0.3.2b"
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
                return int(256*(10*u**3-15*u**4+6*u**5)+0.5)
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

from hold_test import SESSION_STATUS, PHASE_STATUS
# Reproduce T07 failure: 10,114 us actual SOF interval; distinguish a delayed
# frame from compare timing. Example competitor is synthetic, not measured.
def make_trace_pages(fault=False,cycle=800,error=None):
    r=[
        (1000,799,0,0x80,0,3452,2,31),
        (1100,799,1,0x80,3453,3503,3,31),
        (11000,800,0,0x80,0,8453,2,32),
        (11200,800,1,0x80,8510,8553,3,32),
    ]
    if fault:r.extend([(11201,800,10,0,0,8553,5,12),
                        (11205,800,0,0x705,8420,8555,4,1)])
    if error is None:error=12 if fault else 0
    r.append((11300,800,25 if error else 24,0,0,8603,6,error))
    r=[(x[0],x[1]+cycle-800,*x[2:]) for x in r]
    return [bytes([1,len(r),i//4,len(r[i:i+4])])+b"".join(TRACE_RECORD.pack(*x) for x in r[i:i+4])
            for i in range(0,len(r),4)]
trace=read_can_trace(lambda cmd,p:make_trace_pages(True)[p[0]])
assert trace["fault"]["origin"]=="PERIOD"
assert trace["sync_events"][-1]["period_us"]==10114
assert trace["sync_events"][-1]["request_to_sof_us"]==114
assert trace["records"][-2]["can_id"]==0x705
try:
    read_can_trace(lambda cmd,p:make_trace_pages(True)[p[0]][:-1])
except ValueError:pass
else:raise AssertionError("Truncated trace accepted")
print("PASS CAN trace host: exact 10114 us period, request/SOF split, malformed page rejection")

class SessionLink(FakeLink):
    """Mock a timed UART session with two complete profiles and explicit OFF."""
    def __init__(self, failure=None):
        super().__init__("session")
        self.brake=0;self.anchor=123
        self.failure=failure;self.cycle=0;self.stage=0;self.k=0;self.completed=0
        self.hold_n=0;self.total_hold=0;self.holds=0;self.stop=False;self.off=False
        self.post_n=0;self.q=123;self.target=123;self.sw=0;self.status_reads=0
        self.sample_stage=0;self.sample_sup=0;self.delta=0
    def write(self,wire):
        cmd,seq=wire[3:5];self.commands.append(cmd)
        if cmd==4: tail=b"\0"+b"0.3.2b"
        elif cmd==8:
            v=dict.fromkeys(STATUS_FIELDS,0)
            v.update(configured_node=1,permit=1,live=63,preop=63,tx_idle=1,motion_enabled=1,
                     last_start_reason=255,last_start_status=255)
            v.update({f"nmt{i}":127 for i in range(1,7)})
            if self.after_start:
                v.update(stage=self.stage,error=(12 if self.failure in ("phasefault","earlylate") else 20) if self.stage==25 else 0,node=1,reference=123,
                         hold_cycles=self.k,cycles=self.cycle,nmt=127 if self.stage==24 else 5,
                         profile=1,guard_mask=62,guard_reads=self.cycle,direction_raw=255,
                         recovery=5 if self.stage==25 else 0,recovery_sw_valid=int(self.stage==25),
                         recovery_sw=64 if self.stage==25 else 0)
                v.update({f"guard_sw{i}":64 for i in range(2,7)})
                if self.stage!=24:v["nmt1"]=5
            tail=b"\0"+STATUS.pack(*(v[k] for k in STATUS_FIELDS))
        elif cmd==9:
            tail=b"\0"+POST_STATUS.pack(int(not self.brake and self.completed>0),int(self.failure!="earlylate"),int(self.failure=="release"),self.post_n,
                self.post_n if self.failure!="release" else 0,self.anchor,self.anchor,0,0,0,0)
        elif cmd==10:
            tail=b"\0"+SESSION_STATUS.pack(1,self.completed,self.holds,int(self.stop),int(self.off),
                self.hold_n,self.total_hold,0,9990,10114 if self.failure=="earlylate" else 10010,self.cycle-self.post_n-1,
                9784 if self.failure=="timing" else 10000,9990,10010,max(0,self.post_n-1))
        elif cmd==12:
            assert self.stage in (24,25)
            if wire[5]&128:
                period=10114 if self.failure=="earlylate" else 9784 if self.failure in ("timing","phasefault") else 10010
                if self.failure=="badpeak":period=10012
                records=[(0,99,1,128,65000,0,3,99),
                         (period,100,1,128,(65000+period//2)&65535,0,3,100),
                         (0,100,period,0,0,0,7,0)]
                tail=bytes([0,1,3,0,3])+b"".join(TRACE_RECORD.pack(*r) for r in records)
            else:tail=b"\0"+make_trace_pages(self.failure in ("phasefault","earlylate"),self.cycle, (12 if self.failure in ("phasefault","earlylate") else 20) if self.stage==25 else 0)[wire[5]]
        elif cmd==11:
            tail=b"\0"+PHASE_STATUS.pack(12 if self.failure in ("phasefault","earlylate") else 0,700,self.cycle,int(self.failure in ("phasefault","earlylate")),5,self.cycle-self.post_n,
                self.cycle-self.post_n,620,690,65000,65320)
        elif cmd==0x50:
            if not self.after_start:
                self.continuous=wire[5:9]==b"CONT"
                assert wire[5:11] in (b"SESS\x01\xff",b"CONT\x01\xff")
                self.after_start=True;self.stage=15
            elif wire[5:10]==b"BRAK\x01":
                assert self.stage==18 and self.completed==1 and self.k==350
                self.stop=True;self.brake=1;self.k-=1
            else:
                assert wire[5:10]==b"NEXT\x01" and self.stage==27 and self.hold_n>=(600 if self.continuous else 100) and 1<=self.completed<=(2 if self.continuous else 1)
                self.stage=18;self.k=0
            tail=b"\0"
        elif cmd==0x55:
            assert self.stage==27 and self.completed==(3 if self.continuous else 2)
            self.stop=True;tail=b"\0"
        elif cmd==0x56:
            assert self.stop and self.stage==27
            self.off=True;self.stage=19;tail=b"\0"
        elif cmd==0x57:tail=b"\0"
        else:raise AssertionError(cmd)
        self.replies.append(packet(cmd|0x80,seq,tail));return len(wire)
    def read(self,n):
        self.clock+=0.01; self.counter+=1
        base=dict.fromkeys(BASE_FIELDS,0);base.update(permit=1,flags=0xbf)
        extra=dict.fromkeys(EXTRA_FIELDS,0)
        extra.update(telemetry_seq=self.counter,mcu_tick_ms=self.counter*10,mcu_us=self.counter*10000)
        sample=MOTION.pack(0,0,0,0,0,0,0)
        if self.after_start:
            if self.stage not in (24,25):
                self.cycle+=1;self.sample_stage=self.stage;self.sample_sup=1;self.target=self.anchor;old=self.q
                if self.stage in (15,16,17):
                    self.sw={15:0x21,16:0x23,17:0x27}[self.stage];self.stage+=1
                elif self.stage==18 and self.brake:
                    t=min(self.brake,20)
                    u=(self.k+1-100+round(t-t*t/40))/512
                    self.target=self.anchor=123-round(256*u**3*(10-15*u+6*u*u))
                    self.sample_sup=2 if self.brake<=20 else 3 if self.brake<=70 else 1
                    if self.brake==120:self.stage=27;self.hold_n=0
                    self.brake+=1
                elif self.stage==18:
                    self.k+=1;self.sw=0x27
                    def offset(t):
                        u=max(0,min(512,t))/512
                        return int(256*(10*u**3-15*u**4+6*u**5)+0.5)
                    k=self.k
                    d=offset(k-100) if k<=712 else 256-offset(k-712)
                    self.target=123-d;self.sample_sup=2 if 100<k<=612 or 712<k<=1224 else 1
                    if self.failure=="earlylate" and self.cycle==800:self.stage=25
                    elif self.k==1324:self.completed+=1;self.stage=27;self.hold_n=0
                elif self.stage==27:
                    self.sw=0x27;self.hold_n+=1;self.total_hold+=1
                    if self.hold_n==100:self.holds+=1
                elif self.stage in (19,20,21):
                    self.sw={19:0x23,20:0x21,21:0x40}[self.stage]
                    if self.stage==21:self.stage=26;self.sample_sup=4
                    else:self.stage+=1
                elif self.stage==26:
                    self.sw=0x40;self.sample_sup=4;self.post_n+=1
                    if self.failure in ("release","phasefault"):self.stage=25
                    elif self.post_n==50:self.stage=24
                self.q=self.target;self.delta=abs(self.q-old)
            base.update(step=self.stage,cycle=self.cycle,pos1=self.q,sw1=self.sw,node=1,
                        error=(12 if self.failure in ("phasefault","earlylate") else 20) if self.stage==25 else 0)
            extra.update(sync_events=self.cycle,sync_periods=self.cycle-1,
                         sync_min_us=9784 if self.failure in ("timing","phasefault") and self.post_n else 9990,sync_max_us=10114 if self.failure=="earlylate" and self.stage==25 else 10010)
            sample=MOTION.pack(self.target,self.cycle,self.delta,self.sample_stage,self.sample_sup,0,0)
        wire=packet(0xc0,self.counter&255,BASE.pack(*(base[k] for k in BASE_FIELDS))+EXTRA.pack(*(extra[k] for k in EXTRA_FIELDS))+sample)
        wire+=b"".join(self.replies);self.replies.clear();return wire

for issue,want in ((None,"PASS"),("release","FAIL"),("timing","FAIL"),("phasefault","FAIL")):
    link=SessionLink(issue)
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
        result=run(SimpleNamespace(node=1,direction=-1,profile="quintic",session=True),link,csv.writer(io.StringIO()))
    assert result["result"]==want and result["motion_result"]=="PASS" and result["session_hold_result"]=="PASS",result
    assert link.commands.count(0x50)==2 and link.commands.count(0x55)==1 and link.commands.count(0x56)==1
    assert result["active_timing_result"]=="PASS"
    assert result["can_trace"] and result["can_trace_error"] is None
    if issue in ("timing","phasefault"): assert result["all_sync_timing_result"]=="FAIL"
    if issue=="release":
        assert result["all_sync_timing_result"]=="INCOMPLETE"
        assert result["post_disable_result"]=="FAIL"
        assert result["driver_status_result"]=="DISABLED_STATUS_OBSERVED"
        assert result["driver_status_evidence"]=="RECOVERY_SDO_6041"
        assert result["shutdown_sequence_result"]=="INCOMPLETE"
    elif issue is None:
        assert result["driver_status_evidence"]=="TERMINAL_PAIRED_TPDO"
        assert result["shutdown_sequence_result"]=="PASS"
print("PASS host session: two continuous profiles, STOP then OFF, separate motion/HOLD/release/timing verdicts")

link=SessionLink(None)
with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
    result=run(SimpleNamespace(node=1,direction=-1,profile="quintic",session=True,stop_test=True),link,csv.writer(io.StringIO()))
assert result["result"]=="PASS" and result["hold_target_counts"]==link.anchor!=123 and result["controlled_stop_result"]=="PASS",result
assert link.commands.count(0x50)==3 and link.commands.count(0x56)==1
print("PASS T07 host: reconstructed braking targets and stationary HOLD through explicit OFF")

link=SessionLink("earlylate")
with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
    result=run(SimpleNamespace(node=1,direction=-1,profile="quintic",session=True,stop_test=True),link,csv.writer(io.StringIO()))
assert result["result"]=="FAIL" and "LATE" in result["reason"],result
assert result["active_timing_result"]=="FAIL" and result["controlled_stop_result"]=="NOT_RUN"
assert result["post_disable_result"]=="NOT_RUN" and result["session_hold_result"]=="NOT_RUN"
assert result["can_trace"]["fault"]["origin"]=="PERIOD"
assert link.commands.count(0x50)==1 and 0x56 not in link.commands
print("PASS T07 early LATE at cycle 800: fault retained, unexecuted phases NOT_RUN")

for issue in (None,"release","badpeak"):
    link=SessionLink(issue)
    with patch("hold_test.time.monotonic",lambda:link.clock),redirect_stdout(io.StringIO()):
        result=run(SimpleNamespace(node=1,direction=-1,profile="quintic",session=True,continuous=True),link,csv.writer(io.StringIO()))
    assert result["result"]==("PASS" if issue is None else "FAIL"),result
    assert result["active_csp_result"]=="PASS" and link.completed==3
    assert link.commands.count(0x50)==3 and link.commands.count(0x56)==1
    assert min(result["session_hold_sample_counts"])>=600
    if issue=="release":assert result["post_disable_result"]=="FAIL"
    if issue=="badpeak":assert result["peak_trace_error"]
    else:assert result["peak_trace"]["sync_events"][-1]["period_us"]==10010
print("PASS T08 host: NEXT x2, split OFF verdict, independent peak trace validation")
