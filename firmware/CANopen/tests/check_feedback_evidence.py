"""Reduced actual T21/T20C captures, no interpolation into PDO epochs."""
import json
from pathlib import Path

d=json.loads(Path("tests/feedback_observed.json").read_text())
r=d["t21_rows"]
assert len(r)==288 and all(x["round"]==i//6+1 and x["node"]==i%6+1 for i,x in enumerate(r))
assert all(x["elapsed_ms"][0]<x["elapsed_ms"][1]<x["elapsed_ms"][2] for x in r)
# Candidate -25/32 with nearest integer: all observations fit, but only
# five distinct input values. Never convert to physical units or promote.
def candidate(v):
    a=abs(v)*25
    q=(a+16)//32
    return -q if v>=0 else q
assert all(candidate(x["raw"][0])==x["raw"][1] for x in r)
assert len({x["raw"][0] for x in r})==5
nonzero=[x for x in r if x["raw"][2]]
assert len(nonzero)==1 and (nonzero[0]["node"],nonzero[0]["round"],nonzero[0]["raw"][2])==(2,14,1)
assert all(839<=r[i+6]["elapsed_ms"][2]-r[i]["elapsed_ms"][2]<=841 for i in range(len(r)-6))
c=d["t20c_fault"]
assert d["t20c_paired"]==150 and c["epoch"]==151 and c["velocity_raw"]==-1 and c["drift_counts"]==0
assert d["t20c_axes"][1]["first_nonzero"]==95 and d["t20c_axes"][2]["max_run"]==2
print("PASS observed T21 288 sparse SDO pairs fit coordinate candidate only; T20C event epochs/signs used in synthetic PDO replay")
