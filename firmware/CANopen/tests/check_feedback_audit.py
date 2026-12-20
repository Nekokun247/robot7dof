"""Actual C terminal pages through the group-test UART parser (not hardware)."""
import struct
import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, "tools")
from feedback_audit import AXES, ROUNDS, FIELDS, TOTAL, HEADER, decode_header
from group_test import run, STARTUP_FRAMES
from hold_test import STATUS, STATUS_FIELDS
from commission import DIAG, load_eds
from monitor import packet, BASE, EXTRA, MOTION

eds=load_eds()
for idx,width in ((0x6041,2),(0x6040,2),(0x603f,2),(0x6063,4),(0x6064,4),(0x606c,4)):
    obj=eds[next(k for k in eds.sections() if k.lower()==f"{idx:04x}")]
    assert {2:1,3:2,4:4,5:1,6:2,7:4}[int(obj["DataType"],0)]==width

data=[bytes.fromhex(line) for line in Path(sys.argv[1]).read_text().splitlines()
      if not line.startswith("PASS")]
count=AXES*ROUNDS
done, pages=data[0],data[1:1+count]
failed, failed_pages=data[1+count],data[2+count:]
assert decode_header(done)["received"]==TOTAL
assert len(failed_pages)==7 and decode_header(failed)["reason"]==6
idle=HEADER.pack(1,0,0,AXES,ROUNDS,len(FIELDS),0,0,0,0,0,0,0,0)

class Link:
    def __init__(self, fault, version=b"0.4.4"):
        self.fault=fault
        self.version=version
        self.started=self.count=self.diag=0
        self.buf=bytearray()
        for i in range(1,STARTUP_FRAMES+1):
            self.buf+=packet(0xc0,i,bytes(BASE.size)+EXTRA.pack(i,10*i,*([0]*22))+bytes(MOTION.size))
    def read(self,n):
        data=bytes(self.buf[:73]);del self.buf[:73];return data
    def write(self,wire):
        cmd,seq=wire[3:5];p=wire[5:-2]
        if cmd==4:
            result=b"0.4.3" if self.fault=="old" else self.version
        elif cmd==7:
            self.diag+=1
            result=DIAG.pack(*([0]*7),int(self.fault=="uart" and self.diag==2),0)
        elif cmd==8:
            status=dict(live=63,preop=63,tx_idle=1,permit=int(self.started and self.fault=="permit"))
            result=STATUS.pack(*(status.get(k,0) for k in STATUS_FIELDS))
        else:
            assert cmd==0x3f
            if p==b"T21!":
                assert not self.started;self.started=1;result=b""
            elif p==b"\0":
                result=(failed if self.fault=="drift" else done) if self.started else idle
                if self.count==count and self.fault=="unstable":result=failed
            else:
                assert self.started and p==b"\x01"+struct.pack("<H",self.count)
                result=bytearray((failed_pages if self.fault=="drift" else pages)[self.count])
                if self.count==1 and self.fault=="page":result[1]^=1
                if self.count==1 and self.fault=="time":result[4:8]=b"\0"*4
                if self.count==1 and self.fault=="status":result[8:12]=b"\0"*4
                self.count+=1
        self.buf+=packet(cmd|128,seq,b"\0"+result)
        return len(wire)

with patch("time.sleep"):
    for fault in (None,"old","drift","permit","uart","unstable","page","time","status"):
        link=Link(fault);log={}
        try:
            run(link,log,feedback=True)
        except (ValueError, OSError, struct.error):
            assert fault is not None, log
            assert not log["acquisition_complete"]
            if fault=="old":assert not link.started
            if fault=="drift":
                assert len(log["feedback_rows"])==7 and log["feedback_guard_violations"]
                assert "mcu_uart_after" in log and log["feedback_audit"]["reason"]==6
        else:
            assert fault is None and log["acquisition_complete"]
            assert link.count==count and all(a["velocity_samples"]==ROUNDS and
                a["velocity_nonzero"]==ROUNDS and a["velocity_min"]==-1 and a["velocity_max"]==1
                for a in log["feedback_summary"])
            assert log["feedback_rows"][0]["values"]["position_internal"]["raw"]==-(1<<31)
        assert not log["standstill_qualified"] and not log["motion_authorized"]
with patch("time.sleep"):
    log={}
    run(Link(None,b"0.4.5"),log,feedback=True)
    assert log["acquisition_complete"] and not log["standstill_qualified"]
print("PASS T21 C-to-UART evidence, signed raw values, complete/partial report, corrupt pages, terminal interlocks, old firmware and UART fault")
