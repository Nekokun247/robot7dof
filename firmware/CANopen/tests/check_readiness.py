"""Real T19/T22 reduced evidence, independently replayed in C and Python."""
import copy
import json
from pathlib import Path
import subprocess
import sys

sys.path.insert(0,"tools")
from commissioning_evidence import review
from readiness import read_readiness

d=json.loads(Path("tests/commissioning_observed.json").read_text())
i,f=d["inventory"],d["feedback"]
q=f["feedback_qualification"]
codes=bytes.fromhex(q.pop("trace_hex"))
q["trace"]=[list(codes[n:n+6]) for n in range(0,len(codes),6)]
r=review(i,f)
assert r["historical_epochs"]==1000 and r["historical_group_tail"]==631
assert [x["node"] for x in r["axes"] if x["timeout_conflict"]]==[4,5,6]
assert all(not x["schedule_match"] and x["historical_method"]==-4 for x in r["axes"])
assert not r["homing_ready"] and not r["motion_authorized"]
assert [x["historical_raw_window"]["tail"] for x in r["axes"]]==[1000,1000,631,1000,1000,1000]

def fails(fn):
    try:
        fn()
    except (ValueError,KeyError):
        return
    raise AssertionError("Malformed evidence accepted")

a=copy.deepcopy(i)
a["home_rows"][0][20]["value"]=1
fails(lambda:review(a,f))
a=copy.deepcopy(f)
a["feedback_qualification"]["trace"][346][2]^=1
fails(lambda:review(i,a))
a=copy.deepcopy(f)
a["probe"]["paired"]=999
fails(lambda:review(i,a))
pages=list(map(bytes.fromhex,subprocess.check_output([sys.argv[1]],input=" ".join(map(str,codes)),text=True).splitlines()))
assert len(pages)==14
for offset,h in ((0,None),(7,q)):
    def rpc(cmd,p):
        assert cmd==0x41
        return pages[offset+p[0]-7]
    log={}
    read_readiness(rpc,log,history=h)
    v=log["commissioning_readiness"]
    assert v["historical_epochs"]==(1000 if h else 0)
    assert v["historical_raw_candidate_mask"]==(63 if h else 0)
    assert not v["homing_ready"] and all(len(a["blockers"])==13 for a in v["axes"])
    for page,byte in ((7,8),(7,7),(8,6),(10,8),(13,4)):
        def broken(cmd,p):
            b=bytearray(rpc(cmd,p))
            if p[0]==page: b[byte]^=1
            return bytes(b)
        fails(lambda:read_readiness(broken,{},history=h))
print("PASS real T19/T22 evidence, complete 6000-code C/Python replay, conflict masks, unknown calibration, malformed evidence and ABI rejection")
