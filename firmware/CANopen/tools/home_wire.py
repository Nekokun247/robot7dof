"""T20 terminal pages. Read only after the PDO probe has terminated."""
import struct

HEADER = struct.Struct("<6B6HI")
ROW = struct.Struct("<2B8I")
FIELDS = ("abi", "page", "queued", "confirmed", "replies", "state", "epoch",
          "index", "max_tx_us", "max_rx_us", "max_roundtrip_us", "max_drift", "abort_code")
OBJECTS = ("6040", "6060", "6061", "6098", "6081", "6083", "6084", "603F")


def read_wire(rpc, log, final):
    raw = rpc(0x39, b"\0")
    h = log["home_wire"] = dict(zip(FIELDS, HEADER.unpack(raw)))
    rows = log["wire_values_raw"] = []
    for node in range(1, 7):
        abi, page, *values = ROW.unpack(rpc(0x39, bytes([node])))
        if abi != 1 or page != node:
            raise ValueError("T20 invalid page")
        rows.append({key: value if 6*i+node <= h["replies"] else None
                     for i, (key, value) in enumerate(zip(OBJECTS, values))})
    if raw != rpc(0x39, b"\0") or h["abi"] != 1 or h["page"] or h["state"] != 6:
        raise ValueError(f"T20 failed or unstable report {h}")
    if (not h["queued"] == h["confirmed"] == h["replies"] == 48
            or h["epoch"] != 941 or h["index"] != 0x603f or h["abort_code"]
            or h["max_drift"] > 4 or not 0 < h["max_tx_us"] < 6000
            or not h["max_tx_us"] < h["max_rx_us"] < 7800
            or not 0 < h["max_roundtrip_us"] < h["max_rx_us"]):
        raise ValueError("Incomplete or late T20 transaction")
    for j, row in enumerate(rows, 1):
        if (row["6040"] or row["603F"] or row["6060"] != 8 or row["6061"] != 8
                or row["6098"] != 252 or not all(row[k] for k in ("6081","6083","6084"))):
            raise ValueError(f"T20 invalid driver state J{j}")
    if final["tx_idle"] != 1 or any(final[k] for k in
            ("permit", "configured_node", "motion_enabled", "stage", "error")):
        raise ValueError("T20 terminal interlock failed")


def read_fault(rpc, log):
    data = rpc(0x39, b"\x07")
    abi, page, valid, flags, epoch, stamp, cob, dlc, sw_ok, sw, target, raw = struct.unpack(
        "<4B3H2BHi8s", data)
    probe = log["probe"]
    if (abi != 1 or page != 7 or valid > 1 or sw_ok > 1 or flags > 3 or dlc > 8
            or (valid and (not probe["error"] or cob != probe["fault_id"]))
            or (not valid and any(data[2:]))):
        raise ValueError("T20 inconsistent fault frame")
    log["first_rx_fault"] = None
    if valid:
        f = log["first_rx_fault"] = dict(epoch=epoch, stamp_ticks=stamp, cob_id=cob,
            dlc=dlc, data_hex=raw[:dlc].hex(), statusword=sw if sw_ok else None,
            target_raw=target if 1 <= (cob & 127) <= 6 else None)
        if probe["error"] == 13:
            if not (0x281 <= cob <= 0x286 and dlc == 8 and epoch == probe["cycles"]):
                raise ValueError("T20 malformed FOLLOW frame")
            position, velocity = struct.unpack("<ii", raw)
            drift = abs(position-target)
            f.update(position_raw=position, velocity_raw=velocity, drift_counts=drift,
                     position_exceeded=drift > 4, velocity_nonzero=velocity != 0)
            if not flags or flags != ((drift > 4) | ((velocity != 0) << 1)):
                raise ValueError("T20 FOLLOW flags mismatch")
    if (flags != 0) != (probe["error"] == 13):
        raise ValueError("T20 missing or unexpected FOLLOW flags")


def read_runtime(rpc, log, terminal=False, require_fresh=True):
    data = rpc(0x41, b"\0")
    abi, page, state, fault, mask, capabilities, age = struct.unpack("<6BI", data[:10])
    rows = list(struct.iter_unpack("<iH", data[10:]))
    log["runtime_after" if terminal else "runtime"] = dict(state=state, fault=fault, observed=mask, capabilities=capabilities,
                          inventory_age_ms=age, t09_raw_status=rows)
    expected = (state == 4 and fault != 0) if terminal and log["probe"]["error"] else (state == 2 and fault == 0)
    if ((abi, page, mask, capabilities) != (1, 0, 63, 0) or not expected
            or len(rows) != 6 or (not terminal and require_fresh and age >= 500) or any(
                pair != (axis["position"], axis["statusword"])
                for pair, axis in zip(rows, log["report"]["axes"]))):
        raise ValueError("Locked runtime inventory mismatch")


def read_profiles(rpc, log):
    profiles = log["profiles"] = []
    keys = ("mechanics", "position_scale", "velocity_scale", "polarity", "method", "stop")
    labels = ("UNKNOWN", "CANDIDATE", "VERIFIED")
    for j in range(1, 7):
        abi, node, *fields = struct.unpack("<8BHiiiIHHB", rpc(0x41, bytes([j])))
        evidence = fields[:6]
        gear, lo, hi, offset, timeout, rpm, accel, dt = fields[6:]
        if (abi != 1 or node != j or any(x > 1 for x in evidence)
                or not gear or lo >= hi or not timeout or not rpm or not accel or dt != 10):
            raise ValueError(f"Invalid locked profile J{j}")
        profiles.append(dict(node=node, gear=gear, joint_limits_cd=[lo, hi],
            offset_motor_cd=offset, host_timeout_ms=timeout, legacy_rpm=rpm,
            legacy_acc_deg=accel, schedule_ms=dt,
            evidence=dict(zip(keys, (labels[x] for x in evidence)))))

FEEDBACK = struct.Struct("<2B6H5i2I")
FEEDBACK_FIELDS = ("samples","positive","negative","max_run","first_nonzero","last_nonzero",
                   "pos_min","pos_max","pos_last","vel_min","vel_max","max_step","max_drift")


def read_feedback(rpc, log, characterize):
    header = rpc(0x39, b"\x08")
    abi,page,mode,budget,magnitude,run_limit = struct.unpack("<6B",header)
    report = log["feedback_characterization"] = dict(mode=mode, budget=budget,
        raw_magnitude_limit=magnitude, consecutive_limit=run_limit, axes=[])
    expected=(1,8,2,0,1,0) if characterize==2 else (1,8,int(characterize),10,1,1)
    if (abi,page,mode,budget,magnitude,run_limit) != expected:
        raise ValueError("T20 feedback policy mismatch")
    probe=log["probe"]
    for j in range(6):
        abi,page,*vals=FEEDBACK.unpack(rpc(0x39,bytes([9+j])))
        row=dict(zip(FEEDBACK_FIELDS,vals))
        report["axes"].append(row)
        n,p,q,run,first,last=vals[:6]
        lo,hi,pos,vlo,vhi,step,drift=vals[6:]
        nonzero=p+q
        if (abi!=1 or page!=9+j or not probe["pairs"][j]<=n<=min(probe["cycles"],probe["pairs"][j]+1)
                or nonzero>n or run>nonzero
                or (not n and any(vals))
                or (n and (not lo<=pos<=hi or vlo>vhi or step>hi-lo
                    or drift!=max(abs(lo-log["runtime"]["t09_raw_status"][j][0]),
                                 abs(hi-log["runtime"]["t09_raw_status"][j][0]))
                    or bool(p)!=(vhi>0) or bool(q)!=(vlo<0)))
                or (nonzero and not (1<=first<=last<=probe["cycles"] and 1<=run<=nonzero))
                or (not nonzero and (first or last or run or vlo or vhi))):
            raise ValueError(f"T20 invalid feedback statistics J{j+1}")
        row["zero"]=n-nonzero
        if probe["state"]==6 and (n!=1000 or drift>4 or
                (nonzero and (not characterize or (mode==1 and (nonzero>budget or run>run_limit))
                              or vlo< -magnitude or vhi>magnitude))):
            raise ValueError(f"T20 feedback terminal criteria J{j+1}")
    # Cross-check the rejected TPDO2 against the same axis's frozen history.
    if probe["error"] == 13:
        f=log.get("first_rx_fault")
        if not f:
            raise ValueError("T20 feedback missing FOLLOW evidence")
        j=f["cob_id"]-0x281
        if not 0<=j<6:
            raise ValueError("T20 feedback fault axis mismatch")
        a=report["axes"][j]
        v=f["velocity_raw"]
        velocity_stop=bool(v) and (not characterize or abs(v)>magnitude
            or (mode==1 and (a["max_run"]>run_limit or a["positive"]+a["negative"]>budget)))
        if (a["samples"]!=probe["pairs"][j]+1 or a["pos_last"]!=f["position_raw"]
                or f["target_raw"]!=log["runtime"]["t09_raw_status"][j][0]
                or not a["vel_min"]<=v<=a["vel_max"]
                or (v and a["last_nonzero"]!=probe["cycles"])
                or not (f["position_exceeded"] or velocity_stop)):
            raise ValueError("T20 feedback inconsistent FOLLOW evidence")
    if header!=rpc(0x39,b"\x08"):
        raise ValueError("T20 unstable feedback header")
    report["all_velocity_samples_zero"] = not any(a["positive"] or a["negative"] for a in report["axes"])
    report["complete"] = probe["state"]==6 and all(a["samples"]==1000 for a in report["axes"])
