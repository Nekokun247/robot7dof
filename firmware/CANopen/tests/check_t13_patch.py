"""Regression for the exact asynchronous T13 terminal failure and frozen trace."""
import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from group_test import live_probe, read_probe_trace, PROBE
from hold_test import TRACE_RECORD, STATUS, STATUS_FIELDS
from commission import DIAG
import shadow_test as sh

# Wrap both clocks; SOF 10114 us apart, request exactly 10000 us apart.
records = [
    (0xfffffff0,999,0,0x80,0,65000,2,231),
    (84,999,0,0x80,65004,65050,3,231),
    (9984,1000,9984,0x80,0,4464,1,232),
    (9984,1000,0,0x80,0,4464,2,232),
    (10198,1000,0,0x80,(65004+5057)&0xffff,4571,3,232),
    (10200,1000,0,0x705,4500,4572,4,1),
    (11000,1000,0x302,0x80,0,4900,5,13),
    (11000,1000,10114,0,0,4900,6,13),
]

def trace_payload(page, entries=records):
    batch=entries[4*page:4*page+4]
    return bytes([1,len(entries),page,len(batch)])+b"".join(TRACE_RECORD.pack(*r) for r in batch)

trace=read_probe_trace(lambda cmd,p: trace_payload(p[0]))
assert trace["fault_period_us"]==10114
assert trace["fault"]["failed_state"]==3 and trace["fault"]["failed_phase"]==2
assert trace["syncs"][-1]["sof_period_us"]==10114
assert trace["syncs"][-1]["request_period_us"]==10000
assert trace["syncs"][-1]["request_to_sof_us"]==122
try:
    read_probe_trace(lambda cmd,p: trace_payload(p[0],records[:-1]))
except ValueError:
    pass
else:
    raise AssertionError("Incomplete trace accepted")

class Rpc:
    def __init__(self):
        self.calls=[]
        self.polls=0
    def __call__(self,cmd,data=b""):
        self.calls.append(cmd)
        if cmd==0x38:
            assert data==b"T13"
            return b""
        if cmd==0x39:
            self.polls+=1
            if self.polls==1: # old snapshot before fault
                return PROBE.pack(3,0,0,3,0,63,55,63,999,998,5994,999,998,
                                  9998,10008,1032,2184,2492,3,0,*([998,0x240]*6))
            return PROBE.pack(7,13,3,2,1,0,0,63,1000,999,6000,1000,999,
                              9998,10114,1032,2184,2492,3,0x80,*([999,0x240]*6))
        if cmd==0x3c:
            return sh.REPORT.pack(5,4,10,32,900,900,999,99,60,0,3029160592)
        if cmd==0x3d:
            return sh.MODEL.pack(6,7,0,1,999,900,99,0,*sh.model_raw(899))
        if cmd==0x3e:
            return trace_payload(data[0])
        if cmd==8:
            st={"preop":63,"live":63}
            return STATUS.pack(*(st.get(k,0) for k in STATUS_FIELDS))
        if cmd==7:
            return DIAG.pack(*([0]*8),50)
        raise AssertionError(f"Unexpected command {cmd:#x}")

r=Rpc()
log={"version":"0.3.4a"}
with patch("group_test.time.sleep"):
    try:
        live_probe(r,log,shadow=True,model=True)
    except ValueError as e:
        assert "probe_error=13" in str(e) and "0x080" in str(e)
    else:
        raise AssertionError("Late terminal passed")
assert log["probe"]["cycles"]==1000 and log["probe"]["restored"]
assert log["after_probe"]["preop"]==63 and log["model"]["ticks"]==999
assert log["probe_trace"]["fault_period_us"]==10114 and "mcu_uart_after" in log
assert log["first_shadow_failure"]["probe"]["cycles"]==999
assert r.calls==[0x38,0x39,0x3c,0x39,8,0x3c,0x3d,0x3e,0x3e,7]
print("PASS T13 asynchronous final fault: full frozen trace, final report, model, PRE-OP, UART; no extra points or STOP")

class SuccessfulRpc(Rpc):
    def __init__(self, bad_trace=False):
        super().__init__()
        self.bad_trace=bad_trace
        self.ended=False
    def __call__(self,cmd,data=b""):
        if cmd==0x39:
            self.calls.append(cmd)
            self.polls+=1
            ticks=900 if self.polls==1 else 1000
            done=self.polls>1
            return PROBE.pack(6 if done else 3,0,0,3,int(done),63,63,63,ticks,ticks,
                              6*ticks,ticks,ticks-1,9998,10008,1032,2184,2492,3,0,*([ticks,0x240]*6))
        if cmd==0x3c:
            self.calls.append(cmd)
            ticks=900 if self.polls==1 else 1000
            return sh.REPORT.pack(4,0,10,32,900,900,ticks,ticks-900,60,0,sh.digest(900))
        if cmd==0x36:
            self.calls.append(cmd)
            self.ended=True
            return sh.SHORT.pack(4,0,900,900)
        if cmd==0x3d:
            self.calls.append(cmd)
            return sh.MODEL.pack(1,0,0,1,1000,900,100,sh.model_digest(),*sh.model_raw(899))
        if cmd==0x3e:
            self.calls.append(cmd)
            return b"" if self.bad_trace else trace_payload(data[0],[
                (100,1000,0,0x80,10,50,3,232),
                (1000,1000,0,0,0,500,6,0)])
        return super().__call__(cmd,data)

for invalid in (False,True):
    rpc=SuccessfulRpc(invalid)
    log={"version":"0.3.4a","uart":{"samples":2700,"crc_errors":0,"discarded_bytes":0,"gaps":0,"resets":0},
         "t09_uart_samples":1600,"last_telemetry":{"sync_events":1000}}
    with patch("group_test.time.sleep"):
        try:
            live_probe(rpc,log,shadow=True,model=True)
        except ValueError as exc:
            assert invalid and "probe_trace" in str(exc)
        else:
            assert not invalid and rpc.ended and "probe_trace" in log
print("PASS T13 successful terminal requires valid frozen trace; missing trace fails closed")
