import re
import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import home_audit as h
from commission import load_eds
from hold_test import STATUS_FIELDS, STATUS, decode_status

eds=load_eds()
src=(Path(__file__).resolve().parents[1]/"App/Src/home_audit.c").read_text()
table=src.split("home_audit_objects[HOME_AUDIT_COUNT]=",1)[1].split("};",1)[0]
assert [(int(i,16),int(s),int(w)) for i,s,w in re.findall(r"\{(0x[0-9a-f]+),(\d+),(\d+)\}",table)]==h.OBJECTS
for idx,sub,size in h.OBJECTS:
    name=f"{idx:04X}"+(f"sub{sub:X}" if sub else "")
    section=next(x for x in eds.sections() if x.lower()==name.lower())
    assert eds[section]["AccessType"] in ("rw","ro")
    assert {2:1,3:2,4:4,5:1,6:2,7:4}[int(eds[section]["DataType"],0)]==size
    assert idx not in (0x2000,0x6040) and (idx,sub)!=(0x2004,1)

class Rpc:
    def __init__(self,fail=False):
        self.calls=[];self.started=False;self.fail=fail
    def __call__(self,cmd,p=b""):
        self.calls.append((cmd,p))
        if cmd==0x3f:
            if p==b"T14!":
                assert not self.started;self.started=True;return b""
            if p==b"\0":
                return h.REPORT.pack(1,2 if self.started else 0,0,1,36 if self.started else 0,0,36,6,
                                     216 if self.started else 0,int(self.fail and self.started),0,3700 if self.started else 0)
            assert len(p)==3 and p[0]==1 and self.started
            _,node,page=p
            first=page*8;slots=h.OBJECTS[first:first+8]
            rows=[]
            for i,(idx,sub,s) in enumerate(slots,first):
                val=0x240 if i in (0,35) else 0xfffffffe if i in (2,33) else 0xfc if i==9 else 0
                status=1
                if self.fail and i==9 and node==6: status=3;val=0x06020000
                rows.append(h.ENTRY.pack(idx,sub,s,status,val))
            return bytes([1,node,page,len(rows)])+b"".join(rows)
        if cmd==8:
            st=dict(preop=63,live=63)
            return STATUS.pack(*(st.get(k,0) for k in STATUS_FIELDS))
        raise AssertionError("T14 sent non-audit command")

for fail in (False,True):
    rpc=Rpc(fail)
    log={}
    with patch("home_audit.time.sleep"):
        try: h.run_inventory(rpc,log,decode_status)
        except ValueError: assert fail
        else: assert not fail
    assert len(log["home_rows"])==6 and all(len(x)==36 for x in log["home_rows"])
    assert log["motion_authorized"] is False
    assert log["home_summary"][0]["homing_method"]==-4
    assert log["home_summary"][0]["position_first"]==-2
    assert log["legacy_home_order"]==[4,6,2,1,3,5]
    assert all(not x["mapping_confirmed"] and not x["homing_method_confirmed"] for x in log["home_summary"])
    assert len([x for x in rpc.calls if len(x[1])==3])==30
    assert h.completed(log["home_audit"],log["home_rows"])== (not fail)
print("PASS T14 host/EDS whitelist widths, signed decode, all pages even unsupported OD, no motion authorization")
