"""T15: stationary read-only coordinate snapshots, not a calibration authority.
Never sends motion commands. Independent known joint angles use ROS/URDF
sign convention in degrees; '?' means unavailable. Do not reposition an
unsupported arm or perform a maneuver just to obtain this data.
"""
import math
import queue
import threading
import time
from home_audit import run_inventory, decode_report, GEAR

JOINT_LIMITS = [(-90,90),(-20,115),(-40,120),(-120,65),(-120,120),(-180,65)]
# Ignore observations that may legitimately change with angle. Require the
# persistent configuration to match across snapshots.
CONFIG_SLOTS = [*range(3,22),25,28,29,30,31,32]


def angles(line):
    fields=line.replace(",", " ").split()
    if len(fields)!=6:
        raise ValueError("Enter six signed angles in degrees or ? for unknown")
    result=[]
    for j,x in enumerate(fields):
        v=None if x=="?" else float(x)
        if v is not None and (not math.isfinite(v) or not JOINT_LIMITS[j][0]<=v<=JOINT_LIMITS[j][1]):
            raise ValueError(f"J{j+1}: invalid independent angle")
        result.append(v)
    return result


def candidates(a,b):
    result=[]
    for j,(x,y) in enumerate(zip(a["home_rows"],b["home_rows"])):
        if any(x[i]["value"]!=y[i]["value"] for i in CONFIG_SLOTS):
            raise ValueError(f"J{j+1} configuration changed between snapshots")
        delta=y[33]["value"]-x[33]["value"]
        p,q=a["independent_joint_deg"][j],b["independent_joint_deg"][j]
        degrees=None if p is None or q is None else q-p
        # Very small displacement is not useful for estimating scale.
        slope=None if degrees is None or abs(degrees)<1 or abs(delta)<=8 else delta/degrees
        result.append(dict(node=j+1,delta_raw=delta,delta_joint_deg=degrees,
                           candidate_raw_per_motor_rev=None if slope is None else abs(slope)*360/GEAR[j],
                           candidate_joint_sign=None if slope is None else (1 if slope>0 else -1),
                           nominal_delta_joint_deg_if_51200=delta*360/(GEAR[j]*51200),
                           mapping_confirmed=False))
    return result


def await_pose(rpc,decode_status,label,wait_s=600):
    print(f"{label}: only when arm is stationary, independently supported and drives disabled.",flush=True)
    print("Enter independently measured J1..J6 angles in ROS sign convention (degrees), ? if unknown; q cancels.",flush=True)
    replies=queue.Queue(maxsize=1)
    def reader():
        try:
            replies.put(input())
        except (EOFError,KeyboardInterrupt):
            replies.put("q")
    threading.Thread(target=reader,daemon=True).start()
    end=time.monotonic()+wait_s
    while time.monotonic()<end:
        status=decode_status(rpc(8))
        r=decode_report(rpc(0x3f,b"\0"))
        if (status["live"]!=63 or status["preop"]!=63 or status["permit"] or status["bus_fault"]
                or status["motion_enabled"] or status["configured_node"] or r["state"] not in (0,2)):
            raise ValueError("T15 continuity/interlock failed; no retry")
        try:
            line=replies.get(timeout=.1)
        except queue.Empty:
            continue
        if line.strip().lower()=="q":
            raise ValueError("T15 cancelled; no movement commanded")
        return angles(line)
    raise TimeoutError("T15 pose input timeout")


def run_coordinate(rpc, log, decode_status):
    log["motion_authorized"]=False
    log["snapshots"]=snapshots=[]
    initial=decode_report(rpc(0x3f,b"\0"))
    if initial["state"]!=0 or initial["replies"] or initial["aborts"]:
        raise ValueError("T15 requires fresh HOME_AUDIT boot")
    for label in ("Pose A","Pose B"):
        pose=await_pose(rpc,decode_status,label)
        snapshot={"independent_joint_deg":pose}
        snapshots.append(snapshot)
        run_inventory(rpc,snapshot,decode_status,repeat=True)
    a,b=snapshots
    if a["home_initial"]["state"]!=0 or b["home_initial"]["state"]!=2:
        raise ValueError("T15 requires two snapshots in one fresh continuous session")
    if b["home_initial"]!=a["home_audit"]:
        raise ValueError("T15 prior snapshot changed")
    # The same UART qualification spans both inventories and operator wait.
    # Also check monotonic audit ticks (modulo uint32 wrap).
    if not 0<(b["home_audit"]["started"]-a["home_audit"]["completed"])%2**32<2**31:
        raise ValueError("T15 nonmonotonic capture times")
    log["coordinate_candidates"]=candidates(a,b)
    final=decode_report(rpc(0x3f,b"\0"))
    if final!=b["home_audit"]:
        raise ValueError("T15 continuity lost after snapshot")
    log["mapping_confirmed"]=False
