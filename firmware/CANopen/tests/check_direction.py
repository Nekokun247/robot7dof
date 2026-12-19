import copy
import re
import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import direction_audit as d
import home_audit as h
from hold_test import STATUS, STATUS_FIELDS, decode_status

eds=h.load_eds()
src=(Path(__file__).resolve().parents[1]/"App/Src/home_audit.c").read_text()
table=src.split("home_direction_objects[HOME_DIRECTION_COUNT]=",1)[1].split("};",1)[0]
assert [(int(i,16),int(s),int(w)) for i,s,w in re.findall(r"\{(0x[0-9a-f]+),(\d+),(\d+)\}",table)]==d.OBJECTS
for i,sub,size in d.OBJECTS:
    key=next(x for x in eds.sections() if x.lower()==(f"{i:04X}"+(f"sub{sub:X}" if sub else "")).lower())
    assert {2:1,3:2,4:4,5:1,6:2,7:4}[int(eds[key]["DataType"],0)]==size

class Rpc:
    def __init__(self,poses,optional=False):
        self.index=-1;self.poses=poses;self.optional=optional;self.calls=[]
    def __call__(self,cmd,p=b""):
        self.calls.append((cmd,p))
        if cmd==8:
            return STATUS.pack(*(dict(preop=63,live=63).get(k,0) for k in STATUS_FIELDS))
        assert cmd==0x3f
        if p==b"T15A":
            self.index+=1;assert self.index<len(self.poses);return b""
        if p==b"\0":
            if self.index<0:
                return h.REPORT.pack(1,0,0,1,0,0,36,6,0,0,0,0)
            t=100+2000*self.index
            return h.REPORT.pack(2,2,0,1,12,0,12,6,72,int(self.optional),t,t+1440)
        assert len(p)==3 and p[0]==1
        _,node,page=p
        rows=[]
        for i,(idx,sub,size) in enumerate(d.OBJECTS[page*8:(page+1)*8],page*8):
            val=0x40 if i in (0,11) else self.poses[self.index][node-1] if i in (2,6,9) else 8 if i==4 else 512 if i==7 else 36 if i==8 else 0
            status=1
            if self.optional and node==1 and i==6:status=3;val=0x06020000
            rows.append(h.ENTRY.pack(idx,sub,size,status,val%(1<<(32 if status==3 else 8*size))))
        return bytes([2,node,page,len(rows)])+b"".join(rows)

# Both J1 and J6, signed raw values, optional read unavailable, incidental
# drift tolerated when selected movement clearly dominates, no angle input.
rpc=Rpc([[0]*6,[1000,10,0,0,0,0],[-100,11,0,0,0,0],[-100,11,0,0,0,-600],[-100,11,0,0,0,100]],True)
log={}
with patch.object(d,"prompt",return_value=""):
    d.run_direction(rpc,log,decode_status,[1,6])
assert log["direction_pass_requested"] and not log["direction_pass_all_six"]
assert [x["sign_candidate"] for x in log["direction_results"]]==[1,-1]
assert log["direction_steps"][0]["reason"]=="OK_WITH_DRIFT"
assert all(r["consistent_with_nominal"] for r in log["window_evidence"])
assert not log["mapping_confirmed"] and not log["motion_authorized"] and not log["physical_scale_confirmed"]
assert sum(p==b"T15A" for _,p in rpc.calls)==5
a,b=log["snapshots"][:2]
bad=copy.deepcopy(b);bad["rows"][1][9]["value"]=1000
assert d.compare(a,bad,1,1,"")["reason"]=="OTHER_AXIS_AMBIGUOUS"
assert d.compare(a,b,1,1,"?")["sign_candidate"] is None
assert d.compare(a,b,1,1,"s")["sign_candidate"] is None
assert d.compare(a,a,1,1,"")["reason"]=="INSUFFICIENT_DELTA"
bad=copy.deepcopy(b);bad["rows"][0][5]["value"]=1
try:d.compare(a,bad,1,1,"")
except ValueError:pass
else:raise AssertionError("changed config accepted")
steps=[dict(node=1,requested_urdf_sign=1,sign_candidate=1,reason="OK"),dict(node=1,requested_urdf_sign=-1,sign_candidate=-1,reason="OK")]
assert not d.summarize(steps,[1])[0]["bidirectional_consistent"]
bad=copy.deepcopy(a["rows"]);bad[0][8]["value"]=0
assert d.window_evidence(bad)[0]["consistent_with_nominal"] is None
print("PASS T15A host: exact 72-object snapshot, selected axes, signs both directions, optional evidence, drift/ambiguity and no motion authorization")
