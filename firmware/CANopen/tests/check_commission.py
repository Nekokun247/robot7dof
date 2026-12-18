import sys, re, tempfile, csv, contextlib, io
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from commission import *
from monitor import packet, frames, BASE_FIELDS, EXTRA_FIELDS, HOST_FIELDS
from analyze_capture import analyze

src=Path(__file__).resolve().parents[1]/"App/Src/co_scan.c"
obj=[(int(a,16),int(b),int(c)) for a,b,c in re.findall(r"\{(0x[0-9a-f]+),(\d+),(\d+)\}",src.read_text())]
assert obj==OBJECTS and len(obj)==36
eds=load_eds()
types={"0x0002":1,"0x0005":1,"0x0006":2,"0x0004":4,"0x0007":4}
sections={k.lower():k for k in eds.sections()}
for i,s,z in obj:
    key=f"{i:04x}sub{s:x}"
    if key not in sections: key=f"{i:04x}"
    assert types[eds[sections[key]]["DataType"]]==z

def page(n,p,state=2):
    start=p*8
    data=OBJECTS[start:start+8]
    wire=bytearray(PAGE.pack(state,n,p,len(data),1,127,15,len(OBJECTS)))
    for i,s,z in data:
        val=expected_value(eds,n,i,s)
        wire.extend(ENTRY.pack(i,s,z,1,(val or 0)&((1<<(8*z))-1)))
    return bytes(wire)

s,r=decode_page(page(1,1),1,1,eds)
assert s==2 and r[3]["value_signed"]==-3 and r[3]["verdict"]=="PASS"
try: decode_page(page(1,0)[:-1],1,0,eds)
except ValueError: pass
else: raise AssertionError("truncated page accepted")

class Serial:
    def write(self,b):
        out,=list(frames(bytearray(b)))
        self.cmd,self.seq=out[:2]
        self.args=out[2:]
        assert self.cmd in (4,5,6,7)
        return len(b)

with tempfile.TemporaryDirectory() as folder:
    folder=Path(folder)
    c=Commission(folder/"sdo.csv",packet)
    link=Serial()
    now=100
    for _ in range(50):
        now+=0.3
        c.tick(link,now)
        if c.pending:
            payload={4:b"0.1.2",5:b"",7:DIAG.pack(*([0]*9))}.get(link.cmd)
            if link.cmd==6: payload=page(*link.args)
            c.receive(bytes([link.cmd|0x80,link.seq,0])+payload,now)
        if c.finished: break
    assert c.finished and not c.error and len(c.rows)==216
    assert c.diag_path.exists()
    path=folder/"capture.csv"
    fields=["host_ns"]+BASE_FIELDS+EXTRA_FIELDS+HOST_FIELDS
    rows=[]
    for i in range(5):
        row=dict.fromkeys(fields,0)
        row.update(host_ns=i*10000000,flags=63,mcu_us=i*10000,mcu_tick_ms=i*10,telemetry_seq=i)
        rows.append(row)
    def check(expected):
        with path.open("w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
        with contextlib.redirect_stdout(io.StringIO()):
            assert analyze(path,5)==expected
    check(True)
    rows[2]["host_crc_errors"]=1
    check(False)
print("PASS EDS whitelist/types, page decode, host scan handshake and capture analyzer")
