import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from calibrate_csp import fit
from shadow_test import model_passed, model_decode, model_raw, model_digest, MODEL
import copy
poses=[]
for i,q in enumerate((0,1000,500)):
    poses.append(([q]*6,[1]*6,[1000+(-1)**j*(10+j)*q for j in range(6)],Path(str(i))))
maps=fit(poses)
assert [m["sign"] for m in maps]==[1,-1,1,-1,1,-1]
assert [m["num"] for m in maps]==list(range(10,16))
bad=copy.deepcopy(poses); bad[2][2][3]+=10000
try: fit(bad)
except ValueError: pass
else: raise AssertionError("independent validation failed open")
try: fit([poses[0], poses[1], poses[1]])
except ValueError: pass
else: raise AssertionError("duplicate capture accepted")
m=model_decode(MODEL.pack(1,0,0,1,1000,900,100,model_digest(),*model_raw(899)))
assert model_passed(m)
m["hash"]^=1
assert not model_passed(m)
print("PASS CSP offline calibration candidate and independent model digest")
