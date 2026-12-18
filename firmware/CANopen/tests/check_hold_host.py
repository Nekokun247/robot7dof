import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from hold_test import STATUS, decode_status, wait_reason
payload=STATUS.pack(1,0,0,0,0,0,0,0,0,0,0,0,0,0,*([127]*6),*([0]*6),*([0xffffffff]*6))
assert len(payload)==68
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
print("PASS v0.1.3a status decoding and host diagnostic reasons")
