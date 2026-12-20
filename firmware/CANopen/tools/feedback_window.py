"""Independent replay of complete T22 PDO epochs. Raw-only diagnostic evidence."""
import struct

WINDOW = 101
EPOCHS = 1000
AXES = 6
PAGE_EPOCHS = 12
HEADER = struct.Struct("<2B4H24H")
AXIS_KEYS = ("tail", "longest", "changes", "nonzero")


def replay(trace, anchors):
    if len(anchors)!=AXES or len(trace)>EPOCHS:
        raise ValueError("T22 invalid replay dimensions")
    axes = [dict.fromkeys(AXIS_KEYS,0) for _ in anchors]
    samples = [[] for _ in anchors]
    group_tail = group_max = 0
    prev = None
    for row in trace:
        if len(row)!=AXES or any(not isinstance(c,int) or not 0<=c<=26 for c in row):
            raise ValueError("T22 invalid sample code")
        for j,c in enumerate(row):
            p,v=anchors[j]+c//3-4,c%3-1
            if not -(1<<31)<=p<(1<<31):
                raise ValueError("T22 encoded position overflow")
            a=axes[j]
            if prev is not None and c//3!=prev[j]//3:
                a["changes"]+=1
            if v:
                a["nonzero"]+=1
                a["tail"]=0
            else:
                a["tail"]=a["tail"]+1 if prev is not None and c==prev[j] else 1
            a["longest"]=max(a["longest"],a["tail"])
            samples[j].append((p,v))
        group_tail=min(a["tail"] for a in axes)
        group_max=max(group_max,group_tail)
        prev=row
    observations=[]
    for j,s in enumerate(samples):
        pos=[p for p,v in s]
        vel=[v for p,v in s]
        events=[i+1 for i,v in enumerate(vel) if v]
        run=longest=0
        for v in vel:
            run=run+1 if v else 0
            longest=max(longest,run)
        observations.append(dict(samples=len(s),positive=sum(v>0 for v in vel),
            negative=sum(v<0 for v in vel),max_run=longest,
            first_nonzero=events[0] if events else 0,last_nonzero=events[-1] if events else 0,
            pos_min=min(pos,default=0),pos_max=max(pos,default=0),pos_last=pos[-1] if pos else 0,
            vel_min=min(vel,default=0),vel_max=max(vel,default=0),
            max_step=max((abs(a-b) for a,b in zip(pos,pos[1:])),default=0),
            max_drift=max((abs(p-anchors[j]) for p in pos),default=0)))
    return dict(epochs=len(trace),group_tail=group_tail,group_max=group_max,
                axes=axes,observations=observations)


def read_window(rpc, log):
    raw=rpc(0x39,b"\x0f")
    abi,page,window,epochs,tail,longest,*fields=HEADER.unpack(raw)
    expected=dict(epochs=epochs,group_tail=tail,group_max=longest,
                  axes=[dict(zip(AXIS_KEYS,fields[i:i+4])) for i in range(0,24,4)])
    result=log["feedback_qualification"]=dict(window_samples=window,
        complete_paired_epochs=epochs, group_tail=tail, group_max=longest,
        axes=expected["axes"], encoding="(position_raw-anchor+4)*3+(velocity_raw+1)",
        trace=[], raw_quiet_candidate=False, observation_only=True)
    probe=log["probe"]
    if (abi,page,window)!=(1,15,WINDOW) or epochs!=probe["paired"] or epochs>EPOCHS:
        raise ValueError("T22 inconsistent window header")
    for first in range(0,epochs,PAGE_EPOCHS):
        page=16+first//PAGE_EPOCHS
        n=min(PAGE_EPOCHS,epochs-first)
        data=rpc(0x39,bytes([page]))
        if len(data)!=5+AXES*n or struct.unpack("<2BHB",data[:5])!=(1,page,first+1,n):
            raise ValueError("T22 invalid trace page")
        result["trace"].extend([list(data[i:i+AXES]) for i in range(5,len(data),AXES)])
    anchors=[a[0] for a in log["runtime"]["t09_raw_status"]]
    actual=replay(result["trace"],anchors)
    obs=actual.pop("observations")
    if actual!=expected or raw!=rpc(0x39,b"\x0f"):
        raise ValueError("T22 firmware/host replay mismatch")
    # For a failed session, summary may include the next uncommitted epoch.
    # Exact replay is required on DONE; on FAIL, reject impossible prefixes.
    summary=log["feedback_characterization"]["axes"]
    if len(summary)!=AXES:
        raise ValueError("T22 missing feedback summary")
    for a,b in zip(obs,summary):
        n=a["samples"]
        if b["samples"] not in (n,n+1):
            raise ValueError("T22 inconsistent trace prefix length")
        if b["samples"]==n:
            if any(b[k]!=v for k,v in a.items()):
                raise ValueError("T22 inconsistent trace summary")
        elif (b["positive"] not in (a["positive"],a["positive"]+1)
                or b["negative"] not in (a["negative"],a["negative"]+1)
                or b["positive"]+b["negative"]-a["positive"]-a["negative"]>1
                or (n and (b["pos_min"]>a["pos_min"] or b["pos_max"]<a["pos_max"]
                           or b["vel_min"]>a["vel_min"] or b["vel_max"]<a["vel_max"]
                           or b["max_step"]<a["max_step"] or b["max_drift"]<a["max_drift"]))):
            raise ValueError("T22 inconsistent incomplete trace summary")
    # Descriptive last-window statistics, even when a quiet suffix does not
    # meet the conservative criterion. No calibrated threshold inferred.
    suffix=result["trace"][-WINDOW:]
    result["last_window_samples"]=len(suffix)
    last=[]
    for j in range(AXES):
        p=[row[j]//3-4 for row in suffix]
        v=[row[j]%3-1 for row in suffix]
        last.append(dict(node=j+1,position_span=max(p)-min(p) if p else None,
                         net_change=p[-1]-p[0] if p else None,
                         nonzero=sum(x!=0 for x in v),
                         max_abs_velocity=max((abs(x) for x in v),default=None)))
    result["last_window_axes"]=last
    result["replay_verified"]=True
    result["trace_complete"]=probe["state"]==6 and epochs==EPOCHS
    result["window_met_at_last_epoch"]=epochs>=WINDOW and tail>=WINDOW
