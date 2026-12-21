"""Host-side read-only commissioning controller for monitor.py (CO01 v0.1.2/v0.1.3/v0.1.3a/v0.1.3b/v0.1.4/v0.1.5/v0.1.6/v0.1.7/v0.1.8/v0.1.9/v0.2.0/v0.2.1/v0.2.2/v0.3.0 read-only)."""
import csv
import json
import struct
import time
from pathlib import Path
from configparser import ConfigParser

PAGE = struct.Struct("<6BIB")
ENTRY = struct.Struct("<HBBBI")
DIAG = struct.Struct("<9I")
DIAG_FIELDS = "ore fe ne pe dma_errors rx_restart_errors rx_overflow rx_crc_errors rx_frames_ok".split()
STATUS = ["UNREAD", "OK", "TIMEOUT", "SDO_ABORT", "FORMAT", "BUS"]
# Fixed EDS object types table; order checked against firmware in tests.
OBJECTS = [(0x1000,0,4),(0x1017,0,2)] + [(0x1018,s,4) for s in range(1,5)] + [
    (0x6041,0,2),(0x6061,0,1),(0x6064,0,4),(0x606c,0,4),(0x60c2,1,1),(0x60c2,2,1),(0x2002,5,2)
] + [(i,s,4 if s==1 else 1) for i in (0x1400,0x1401,0x1402,0x1800,0x1801) for s in (1,2)] + [
    (i,s,1 if s==0 else 4) for i,n in ((0x1600,1),(0x1601,2),(0x1602,1),(0x1a00,2),(0x1a01,2)) for s in range(n+1)
]
PAGES = (len(OBJECTS)+7)//8
FIELDS = ("node page state live nmt_state heartbeat_age_ms index sub size status value_raw "
          "value_signed expected verdict").split()


def load_eds():
    eds = ConfigParser(strict=False, interpolation=None)
    if not eds.read(Path(__file__).resolve().parents[1]/"tests/ZDT-X.eds", encoding="utf-8-sig"):
        raise ValueError("Missing EDS")
    return eds


def expected_value(eds, node, idx, sub):
    # Actual identity, position, velocity, mode, heartbeat period, speed limit and interpolation period
    # are observations, not necessarily EDS defaults.
    if idx not in (0x1000,0x60c2,0x1400,0x1401,0x1402,0x1800,0x1801,
                   0x1600,0x1601,0x1602,0x1a00,0x1a01) or (idx==0x60c2 and sub==1):
        return None
    sections = {k.lower():k for k in eds.sections()}
    key = f"{idx:04x}sub{sub:x}" if f"{idx:04x}sub{sub:x}" in sections else f"{idx:04x}"
    s = eds[sections[key]]["DefaultValue"]
    if s.startswith("$NODEID+"):
        return node + int(s.split("+")[1], 0)
    return int(s,0)


def decode_page(data, node, page, eds):
    if len(data)<PAGE.size:
        raise ValueError("Short page")
    state,n,p,count,live,hb,age,total = PAGE.unpack_from(data)
    first=page*8
    if (n,p,total)!=(node,page,len(OBJECTS)) or state not in (0,1,2,3) or live not in (0,1) or count!=min(8,total-first) or len(data)!=PAGE.size+count*ENTRY.size:
        raise ValueError("Bad page metadata")
    rows=[]
    for k in range(count):
        idx,sub,size,status,value=ENTRY.unpack_from(data,PAGE.size+k*ENTRY.size)
        if (idx,sub,size)!=OBJECTS[first+k] or status>=len(STATUS):
            raise ValueError("Unexpected scan record")
        signed = idx in (0x6061,0x6064,0x606c) or (idx==0x60c2 and sub==2)
        actual=int.from_bytes(value.to_bytes(4,"little")[:size],"little",signed=signed) if status==1 else None
        exp=expected_value(eds,node,idx,sub)
        verdict="FAIL" if status!=1 else ("OBSERVE" if exp is None else ("PASS" if actual==exp else "MISMATCH"))
        # Statusword is not a default comparison: enabled/fault is a commissioning failure.
        if status==1 and idx==0x6041 and (value & 0x0c):
            verdict="FAIL"
        rows.append(dict(zip(FIELDS,(node,page,state,live,hb,age,f"0x{idx:04X}",sub,size,
            STATUS[status],value,actual,exp,verdict))))
    return state,rows


class Commission:
    """One outstanding UART RPC, no retry after ambiguous response; never sends a motion command."""
    def __init__(self,path,packet):
        self.path=Path(path)
        self.diag_path=self.path.with_suffix(".uart.json")
        if self.path.exists() or self.diag_path.exists():
            raise FileExistsError("Commission output already exists")
        self.packet=packet
        self.eds=load_eds()
        self.seq=0
        self.pending=None
        self.next_at=0.0
        self.stage="version"
        self.deadline=0.0
        self.node=1
        self.page=0
        self.rows=[]
        self.diag={}
        self.error=None
        self.finished=False

    def tick(self,link,now):
        if self.finished:
            return
        if self.pending:
            if now>=self.deadline:
                raise TimeoutError(f"UART commissioning timeout in {self.stage}")
            return
        if now<self.next_at:
            return
        if self.stage=="poll" and now>=self.scan_deadline:
            raise TimeoutError("CAN scan deadline exceeded")
        cmd,payload={"version":(4,b""),"diag_before":(7,b""),"start":(5,b""),
                     "poll":(6,b"\x01\x00"),"page":(6,bytes([self.node,self.page])),
                     "diag_after":(7,b"")}[self.stage]
        self.seq=(self.seq+1)&255
        wire=self.packet(cmd,self.seq,payload)
        if link.write(wire)!=len(wire):
            raise IOError("Short UART command write")
        self.pending=(cmd|0x80,self.seq)
        self.deadline=now+2

    def receive(self,msg,now):
        if not self.pending or tuple(msg[:2])!=self.pending:
            return
        if len(msg)<3 or msg[2]!=0:
            raise ValueError(f"Commission command rejected in {self.stage}: {msg.hex()}")
        self.pending=None
        payload=msg[3:]
        if self.stage=="version":
            if payload not in (b"0.1.2", b"0.1.3", b"0.1.3a", b"0.1.3b", b"0.1.4", b"0.1.5", b"0.1.6", b"0.1.7", b"0.1.8", b"0.1.9", b"0.2.0", b"0.2.1", b"0.2.2", b"0.3.0", b"0.3.1", b"0.3.2", b"0.3.2b", b"0.3.3", b"0.3.4", b"0.3.4a", b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
                raise ValueError("Commissioning requires compatible locked firmware 0.1.2/0.1.3/0.1.3a/0.1.3b/0.1.4/0.1.5/0.1.6/0.1.7/0.1.8/0.1.9/0.2.0/0.2.1/0.2.2/0.3.0/0.3.1/0.3.2/0.3.2b/0.3.3/0.3.4/0.3.4a/0.3.5/0.3.6/0.3.6a/0.3.7/0.3.8/0.3.9/0.4.0/0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
            self.stage="diag_before"
        elif self.stage.startswith("diag_"):
            self.diag[self.stage]=dict(zip(DIAG_FIELDS,DIAG.unpack(payload)))
            if self.stage=="diag_before":
                self.stage="start"
            else:
                self.save()
                self.finished=True
        elif self.stage=="start":
            if payload:
                raise ValueError("Unexpected scan start reply")
            self.scan_deadline=now+40
            self.stage="poll"
        elif self.stage=="poll":
            state,_=decode_page(payload,1,0,self.eds)
            if state in (2,3):
                self.stage="page"
            elif state!=1:
                raise ValueError("Scan not running")
            self.next_at=now+0.25
        elif self.stage=="page":
            state,rows=decode_page(payload,self.node,self.page,self.eds)
            if state not in (2,3):
                raise ValueError("Scan results not terminal")
            self.rows.extend(rows)
            self.page+=1
            if self.page==PAGES:
                self.page=0
                self.node+=1
            if self.node==7:
                self.stage="diag_after"
        self.next_at=max(self.next_at,now+0.1)

    def save(self):
        with self.path.open("x",encoding="utf-8",newline="") as f:
            w=csv.DictWriter(f,fieldnames=FIELDS)
            w.writeheader()
            w.writerows(self.rows)
        with self.diag_path.open("x",encoding="utf-8") as f:
            json.dump(self.diag,f,indent=2)
        bad=[r for r in self.rows if r["verdict"] in ("FAIL","MISMATCH") or not r["live"] or r["nmt_state"] not in (5,127) or r["state"]!=2]
        uart_bad=[k for k in DIAG_FIELDS[:-1] if self.diag["diag_before"][k]!=self.diag["diag_after"][k]]
        for n in range(1,7):
            rs=[r for r in self.rows if r["node"]==n]
            print(f"Node {n}: heartbeat={rs[0]['live']} NMT={rs[0]['nmt_state']} "
                  f"SDO_OK={sum(r['status']=='OK' for r in rs)}/{len(rs)} "
                  f"fail_or_mismatch={sum(r['verdict'] in ('FAIL','MISMATCH') for r in rs)}")
            observed={(r["index"],r["sub"]):r["value_signed"] for r in rs}
            print(f"  Statusword={observed.get(('0x6041',0))} mode={observed.get(('0x6061',0))} "
                  f"position={observed.get(('0x6064',0))} velocity={observed.get(('0x606C',0))} "
                  f"interp={observed.get(('0x60C2',1))} x 10^{observed.get(('0x60C2',2))} s "
                  f"speed_limit={observed.get(('0x2002',5))}")
        self.error=bool(bad or uart_bad or len(self.rows)!=6*len(OBJECTS))
        print(f"Commission {'FAIL' if self.error else 'PASS'}; results={self.path}; UART changes={uart_bad}")
