"""Read-only installed drive inventory. PASS means data acquisition, not homed/armed."""
import struct
import time
from commission import load_eds, STATUS

OBJECTS = [
    (0x6041,0,2),(0x606c,0,4),(0x6064,0,4),
    (0x1018,1,4),(0x1018,2,4),(0x1018,3,4),(0x1018,4,4),
    (0x6502,0,4),(0x6061,0,1),(0x6098,0,1),(0x6099,1,4),(0x6099,2,4),
    (0x2001,5,1),(0x2001,6,1),(0x2001,7,1),(0x2001,8,1),(0x2001,9,1),
    (0x2004,2,1),(0x2004,3,1),(0x2004,4,2),(0x2004,5,4),(0x2004,10,1),
    (0x60fd,0,4),(0x2009,5,1),(0x2009,6,1),(0x605a,0,2),(0x603f,0,2),
    (0x607a,0,4),(0x6080,0,4),(0x2002,5,2),(0x60c2,1,1),(0x60c2,2,1),(0x2004,11,4),
    (0x6064,0,4),(0x606c,0,4),(0x6041,0,2)
]
REPORT=struct.Struct("<8B2H2I")
ENTRY=struct.Struct("<HBBBI")
ORDER=[4,6,2,1,3,5]
OFFSET_MOTOR_CD=[-15000,33000,28000,-23850,8925,-8775]
GEAR=[50,50,50,30,15,15]
TIMEOUT_S=[60,60,60,45,30,30]


def decode_report(payload, objects=OBJECTS, version=1):
    r=dict(zip("version state reason node object pending count axes replies aborts started completed".split(),
               REPORT.unpack(payload)))
    if (r["version"]!=version or r["state"] not in range(4) or r["count"]!=len(objects)
            or r["axes"]!=6 or not 1<=r["node"]<=6 or not 0<=r["object"]<=len(objects)
            or not 0<=r["aborts"]<=len(objects)*6 or not 0<=r["replies"]<=len(objects)*6
            or r["pending"] not in (0,1)):
        raise ValueError("Invalid T14 report")
    return r


def decode_page(payload,node,page,eds,objects=OBJECTS,version=1):
    first=page*8
    if len(payload)<4 or first>=len(objects):
        raise ValueError("Invalid T14 page")
    n=min(8,len(objects)-first)
    if payload[:4]!=bytes([version,node,page,n]) or len(payload)!=4+n*ENTRY.size:
        raise ValueError("Invalid T14 page metadata")
    rows=[]
    for i in range(n):
        index,sub,size,status,raw=ENTRY.unpack_from(payload,4+i*ENTRY.size)
        if (index,sub,size)!=objects[first+i] or status>=len(STATUS):
            raise ValueError("Unexpected T14 object or status")
        name=f"{index:04X}"+(f"sub{sub:X}" if sub else "")
        # EDS keys preserve original capitalization; map case-insensitively.
        section=next((k for k in eds.sections() if k.lower()==name.lower()),None)
        if section is None:
            raise ValueError(f"Missing EDS object {name}")
        dtype=int(eds[section]["DataType"],0)
        signed=dtype in (2,3,4)
        if status==1 and raw>=1<<(8*size):
            raise ValueError("SDO value exceeds declared width")
        val=int.from_bytes(raw.to_bytes(4,"little")[:size],"little",signed=signed) if status==1 else None
        rows.append(dict(slot=first+i,index=f"0x{index:04X}",sub=sub,size=size,
                         name=eds[section]["ParameterName"],status=STATUS[status],raw=raw,value=val))
    return rows


def summary(rows,node):
    v=lambda i:rows[i]["value"]
    return dict(node=node, identity=[v(i) for i in range(3,7)], modes_raw=v(7),
                mode_display=v(8), homing_method=v(9), home_speed_x10rpm=[v(10),v(11)],
                pulse_port_raw=v(13), serial_port_raw=v(14), enable_raw=v(15), direction_raw=v(16),
                origin_mode_raw=v(17), origin_direction_raw=v(18), origin_speed_rpm=v(19),
                origin_timeout_ms=v(20), auto_home_raw=v(21), digital_inputs_raw=v(22),
                system_home_flags_raw=v(23), motor_limit_flags_raw=v(24),
                quick_stop_raw=v(25), drive_error_raw=v(26), target_position_raw=v(27),max_motor_speed_raw=v(28),configured_speed_limit_raw=v(29),
                interpolation_period_raw=v(30),interpolation_exponent=v(31),single_turn_origin_raw=v(32),
                position_first=v(2),position_last=v(33),
                legacy_gear=GEAR[node-1],legacy_offset_motor_cd=OFFSET_MOTOR_CD[node-1],
                legacy_home_timeout_s=TIMEOUT_S[node-1],mapping_confirmed=False,
                legacy_mode=3,homing_method_confirmed=False)


def completed(r,rows):
    if (r["state"]!=2 or r["reason"] or r["pending"] or r["replies"]!=6*len(OBJECTS)
            or r["aborts"] or len(rows)!=6):
        return False
    for axis in rows:
        if len(axis)!=len(OBJECTS) or any(x["status"]!="OK" for x in axis):
            return False
        v=lambda i:axis[i]["value"]
        if (v(0)&0x6f)!=0x40 or (v(35)&0x6f)!=0x40 or v(1) or v(34) or v(26) or abs(v(33)-v(2))>4:
            return False
    return True


def run_inventory(rpc,log,decode_status,repeat=False):
    eds=load_eds()
    initial=log["home_initial"]=decode_report(rpc(0x3f,b"\0"))
    if (initial["state"] not in ((0,2) if repeat else (0,)) or
            (initial["state"]==0 and initial["replies"]) or initial["aborts"]):
        raise ValueError("Requires fresh/continuous exclusive HOME_AUDIT build")
    rpc(0x3f,b"T15!" if repeat else b"T14!")
    end=time.monotonic()+18
    while time.monotonic()<end:
        time.sleep(.08)
        r=log["home_audit"]=decode_report(rpc(0x3f,b"\0"))
        if r["state"] in (2,3):
            break
    else:
        raise TimeoutError("T14 inventory timeout")
    rows=log["home_rows"]=[]
    for node in range(1,7):
        axis=[]
        rows.append(axis)
        for page in range((len(OBJECTS)+7)//8):
            axis.extend(decode_page(rpc(0x3f,bytes([1,node,page])),node,page,eds))
    log["home_summary"]=[summary(axis,j+1) for j,axis in enumerate(rows)]
    log["legacy_home_order"]=ORDER
    log["motion_authorized"]=False
    final=log["home_final"]=decode_status(rpc(8))
    if (not completed(r,rows) or final["live"]!=63 or final["preop"]!=63 or final["permit"]
            or final["motion_enabled"] or final["bus_fault"] or final["configured_node"]):
        raise ValueError("T14 incomplete inventory, unsafe state or missing object; review saved rows")
