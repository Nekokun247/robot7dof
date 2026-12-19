import copy
import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import coordinate_audit as c

assert c.angles("0, -2, ? 10 -1 0")==[0,-2,None,10,-1,0]
for bad in ("0 0 0 0 0", "0 0 0 0 0 nan","0 0 0 0 0 66","inf 0 0 0 0 0"):
    try: c.angles(bad)
    except ValueError: pass
    else: raise AssertionError(bad)
a={"independent_joint_deg":[0]*6,"home_rows":[[{"value":0} for _ in range(36)] for _ in range(6)]}
b=copy.deepcopy(a)
b["independent_joint_deg"]=[9,9,0,None,0.1,-9]
for j,n in enumerate([64000,-64000,0,50,3,19200]): b["home_rows"][j][33]["value"]=n
r=c.candidates(a,b)
assert r[0]["candidate_joint_sign"]==1 and r[1]["candidate_joint_sign"]==-1
assert r[0]["candidate_raw_per_motor_rev"]==51200 and r[5]["candidate_raw_per_motor_rev"]==51200
assert r[2]["candidate_joint_sign"] is None and r[3]["candidate_joint_sign"] is None and r[4]["candidate_joint_sign"] is None
assert all(not x["mapping_confirmed"] for x in r)
b["home_rows"][0][16]["value"]=1
try:c.candidates(a,b)
except ValueError:pass
else:raise AssertionError("configuration change accepted")
b["home_rows"][0][16]["value"]=0
r0={"state":0}
r1={"state":2,"started":100,"completed":4400}
r2={"state":2,"started":4500,"completed":8800}
def inventory(rpc, snap, decode_status, repeat):
    assert repeat
    prev=inventory.calls
    snap.update(copy.deepcopy(a if prev==0 else b))
    snap["home_initial"]=r0 if prev==0 else r1
    snap["home_audit"]=r1 if prev==0 else r2
    inventory.calls+=1
inventory.calls=0
with patch.object(c,"await_pose",side_effect=[a["independent_joint_deg"],b["independent_joint_deg"]]),patch.object(c,"run_inventory",side_effect=inventory),patch.object(c,"decode_report",side_effect=[{"state":0,"replies":0,"aborts":0},r2]):
    log={};c.run_coordinate(lambda cmd,data: b"",log,None)
    assert len(log["snapshots"])==2 and not log["mapping_confirmed"] and not log["motion_authorized"]
print("PASS T15 host: signed scale candidate, unknown/small delta, config change, session and no authorization")
