"""T15A: guided read-only stationary snapshots, no angular measurements.
An operator labels physical direction relative to URDF. Neither a sign
candidate nor an OD-window cross-check grants motion authorization.
"""
import queue
import threading
import time
from home_audit import decode_page, decode_report, load_eds, GEAR

OBJECTS=[
    (0x6041,0,2),(0x606c,0,4),(0x6064,0,4),
    (0x603f,0,2),(0x6061,0,1),(0x2001,9,1),
    (0x6063,0,4),(0x6067,0,4),(0x2002,11,2),
    (0x6064,0,4),(0x606c,0,4),(0x6041,0,2)
]
OPTIONAL={6,7,8}
# Stationary brackets allow 4 counts each; <=8 between snapshots cannot
# establish displacement. Require >32 for selected-axis evidence.
QUIET=8
MIN_DELTA=32
NOMINAL=51200


def report(rpc):
    payload=rpc(0x3f,b"\0")
    if payload[:1]==b"\x01":
        r=decode_report(payload)
        if r["state"]!=0 or r["replies"] or r["aborts"] or r["object"] or r["pending"]:
            raise ValueError("T15A requires fresh HOME_AUDIT boot")
        return r
    return decode_report(payload,OBJECTS,2)


def healthy(rpc,decode_status):
    s=decode_status(rpc(8))
    if (s["live"]!=63 or s["preop"]!=63 or s["permit"] or s["bus_fault"] or
            s["motion_enabled"] or s["configured_node"] or s["stage"] or s["error"]):
        raise ValueError("T15A interlock/continuity failed")
    return s


def prompt(rpc,decode_status,previous,message,initial=False,wait_s=600):
    print(message,flush=True)
    print("Enter = confirmed and stationary; ? = direction unknown; s = skip (no movement); q = exit.",flush=True)
    replies=queue.Queue(maxsize=1)
    def reader():
        try:
            while True:
                line=input().strip().lower()
                if line=="q" or (initial and line=="") or (not initial and line in ("","?","s")):
                    replies.put(line)
                    break
                print("Enter to confirm, ? unknown, s skip, q exit." if not initial else "Enter to confirm baseline or q exit.",flush=True)
        except (EOFError,KeyboardInterrupt):
            replies.put("q")
    threading.Thread(target=reader,daemon=True).start()
    end=time.monotonic()+wait_s
    while time.monotonic()<end:
        healthy(rpc,decode_status)
        if report(rpc)!=previous:
            raise ValueError("T15A continuity lost while waiting")
        try:
            line=replies.get(timeout=.08)
        except queue.Empty:
            continue
        if line=="q":
            raise ValueError("T15A cancelled; no movement commanded")
        if line not in ("","?","s") or (initial and line!=""):
            raise ValueError("Invalid response; initial pose requires Enter, no motion command sent")
        return line
    raise TimeoutError("T15A input timeout")


def snapshot(rpc,decode_status,prior,out,eds):
    healthy(rpc,decode_status)
    if report(rpc)!=prior:
        raise ValueError("T15A previous report changed")
    out["before"]=prior
    rpc(0x3f,b"T15A")
    deadline=time.monotonic()+8
    while time.monotonic()<deadline:
        r=out["report"]=report(rpc)
        if r["version"]!=2:
            raise ValueError("Unexpected T15A report version")
        if r["state"] in (2,3):
            break
        time.sleep(.05)
    else:
        raise TimeoutError("T15A snapshot timeout")
    rows=out["rows"]=[]
    for node in range(1,7):
        axis=[]
        rows.append(axis)
        for page in range(2):
            axis.extend(decode_page(rpc(0x3f,bytes([1,node,page])),node,page,eds,OBJECTS,2))
    if (r["state"]!=2 or r["reason"] or r["pending"] or r["object"]!=len(OBJECTS)
            or r["replies"]!=len(OBJECTS)*6):
        raise ValueError("Incomplete T15A snapshot")
    aborts=0
    for axis in rows:
        for i,x in enumerate(axis):
            if x["status"]=="SDO_ABORT" and i in OPTIONAL:
                aborts+=1
            elif x["status"]!="OK":
                raise ValueError("Missing mandatory T15A read")
        v=lambda i:axis[i]["value"]
        if ((v(0)&0x6f)!=0x40 or (v(11)&0x6f)!=0x40 or v(1) or v(10) or v(3)
                or abs(v(9)-v(2))>4):
            raise ValueError("T15A snapshot not stationary or drive fault")
    if aborts!=r["aborts"]:
        raise ValueError("T15A abort count mismatch")
    if prior["version"]==2 and not 0<(r["started"]-prior["completed"])%2**32<2**31:
        raise ValueError("T15A nonmonotonic captures")
    out["final_status"]=healthy(rpc,decode_status)
    if report(rpc)!=r:
        raise ValueError("T15A continuity lost after capture")
    return r


def compare(a,b,node,requested,answer):
    delta=[]
    internal=[]
    for x,y in zip(a["rows"],b["rows"]):
        v=lambda axis,i:(axis[i]["status"],axis[i]["value"],axis[i]["raw"])
        # Mode, motor direction and both position-window values must
        # remain unchanged, including optional support/abort status.
        if any(v(x,i)!=v(y,i) for i in (4,5,7,8)):
            raise ValueError("T15A configuration changed")
        delta.append(y[9]["value"]-x[9]["value"])
        p,q=x[6]["value"],y[6]["value"]
        internal.append(None if p is None or q is None else q-p)
    n=node-1
    others=[i+1 for i,d in enumerate(delta) if i!=n and abs(d)>QUIET]
    # Small incidental motion on another mounted axis is useful diagnostic
    # evidence but need not invalidate a clearly dominant, operator-labelled
    # movement. Compare gear-normalized counts (heuristic, not a calibration).
    ambiguous=any(4*abs(delta[i-1])*GEAR[n]>=abs(delta[n])*GEAR[i-1] for i in others)
    reason=("SKIPPED" if answer=="s" else "DIRECTION_UNKNOWN" if answer=="?" else
            "RAW_DISCONTINUITY" if any(abs(d)>2**31-1 for d in delta) else
            "INSUFFICIENT_DELTA" if abs(delta[n])<=MIN_DELTA else
            "OTHER_AXIS_AMBIGUOUS" if ambiguous else "OK_WITH_DRIFT" if others else "OK")
    return dict(node=node,requested_urdf_sign=requested,operator_response=answer,delta_raw=delta,
                delta_internal=internal,other_axes_changed=others,reason=reason,
                sign_candidate=(requested*(1 if delta[n]>0 else -1)) if reason in ("OK","OK_WITH_DRIFT") else None)


def window_evidence(rows):
    result=[]
    for j,axis in enumerate(rows):
        wire=axis[7]["value"];vendor=axis[8]["value"]
        # If these OD entries reflect the same nonzero window, their
        # scaling should agree within one wire count (rounding/truncation).
        # Not proof of 6064 physical scaling, do not infer from zero/zero.
        error=None if wire is None or vendor is None or not vendor else abs(wire*3600-vendor*NOMINAL)
        result.append(dict(node=j+1,position_window_counts=wire,position_window_tenth_deg=vendor,
                           candidate_raw_per_rev=None if error is None else wire*3600/vendor,
                           consistent_with_nominal=None if error is None else error<=3600,
                           physical_scale_confirmed=False))
    return result


def summarize(steps,joints):
    result=[]
    for node in joints:
        events=[s for s in steps if s["node"]==node]
        signs=[s["sign_candidate"] for s in events if s["sign_candidate"] is not None]
        match=len(signs)==2 and signs[0]==signs[1] and {s["requested_urdf_sign"] for s in events}=={-1,1}
        result.append(dict(node=node,sign_candidate=signs[0] if signs and len(set(signs))==1 else None,
                           bidirectional_consistent=match,results=[s["reason"] for s in events],
                           mapping_confirmed=False))
    return result


def run_direction(rpc,log,decode_status,joints):
    if not joints or len(set(joints))!=len(joints) or any(j not in range(1,7) for j in joints):
        raise ValueError("Select unique joints 1..6")
    log.update(motion_authorized=False,mapping_confirmed=False,physical_scale_confirmed=False,
               requested_joints=list(joints),snapshots=[],direction_steps=[],direction_results=[])
    current=report(rpc)
    if current["version"]!=1:
        raise ValueError("T15A requires fresh boot")
    eds=load_eds()
    prompt(rpc,decode_status,current,"Baseline: confirm stationary, independently supported arm, drives disabled; START released.",initial=True)
    first={"label":"baseline"}
    log["snapshots"].append(first)
    current=snapshot(rpc,decode_status,current,first,eds)
    log["window_evidence"]=window_evidence(first["rows"])
    previous=first
    for node in joints:
        for direction in (1,-1):
            label="positive (+)" if direction==1 else "negative (-)"
            answer=prompt(rpc,decode_status,current,
                f"J{node}: only if safely supported, change ONLY this joint in URDF {label} direction. No measured angle needed; wait until stationary. Skip if unsuitable.")
            out={"label":f"J{node} {label}","operator_response":answer}
            log["snapshots"].append(out)
            current=snapshot(rpc,decode_status,current,out,eds)
            step=compare(previous,out,node,direction,answer)
            log["direction_steps"].append(step)
            log["direction_results"]=summarize(log["direction_steps"],joints)
            print(f"J{node} {label}: raw delta={step['delta_raw'][node-1]} result={step['reason']}",flush=True)
            previous=out
    if report(rpc)!=current:
        raise ValueError("T15A continuity lost at end")
    log["direction_pass_requested"]=all(x["bidirectional_consistent"] for x in log["direction_results"])
    log["direction_pass_all_six"]=len(joints)==6 and log["direction_pass_requested"]
    if not log["direction_pass_requested"]:
        raise ValueError("Incomplete or inconsistent direction evidence; inspect direction_results; repeat only affected joints if appropriate")
