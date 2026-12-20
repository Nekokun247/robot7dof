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


def read_runtime(rpc, log):
    data = rpc(0x41, b"\0")
    abi, page, state, fault, mask, capabilities, age = struct.unpack("<6BI", data[:10])
    rows = list(struct.iter_unpack("<iH", data[10:]))
    log["runtime"] = dict(state=state, fault=fault, observed=mask, capabilities=capabilities,
                          inventory_age_ms=age, t09_raw_status=rows)
    if ((abi, page, state, fault, mask, capabilities) != (1, 0, 2, 0, 63, 0)
            or len(rows) != 6 or age >= 500 or any(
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
