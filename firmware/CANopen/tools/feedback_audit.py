"""T21: read-only PRE-OP acquisition, no evidence promotion or motion."""
import struct
import time

AXES = 6
ROUNDS = 48
FIELDS = ("status_before", "controlword", "error_code", "position_internal",
          "position", "velocity", "status_after")
SIGNED = frozenset(("position_internal", "position", "velocity"))
TOTAL = AXES * ROUNDS * len(FIELDS)
HEADER = struct.Struct("<8B2H2IHI")
KEYS = ("abi", "state", "reason", "axes", "rounds", "fields", "pending",
        "anchor_mask", "received", "requests", "started_ms", "elapsed_ms",
        "fault_id", "detail")
DEADLINE_MS = 60000
DRIFT_LIMIT = 4


def decode_header(raw):
    h = dict(zip(KEYS, HEADER.unpack(raw)))
    if ((h["abi"], h["axes"], h["rounds"], h["fields"]) != (1, AXES, ROUNDS, len(FIELDS))
            or h["state"] > 3 or h["reason"] > 6 or h["pending"] > 1
            or h["anchor_mask"] > 63 or not 0 <= h["received"] <= h["requests"] <= TOTAL
            or h["requests"]-h["received"] > 1
            or (h["state"] == 1 and h["requests"]-h["received"] != h["pending"])
            or (h["state"] != 1 and h["pending"])
            or (h["state"] == 3) != bool(h["reason"])
            or (h["state"] == 2 and (h["received"] != TOTAL or h["anchor_mask"] != 63
                                     or h["fault_id"] or h["detail"]
                                     or not (TOTAL-1)*20 <= h["elapsed_ms"] < DEADLINE_MS))
            or (h["state"] == 0 and any(h[k] for k in KEYS if k not in
                                         ("abi", "axes", "rounds", "fields")))):
        raise ValueError("T21 invalid report")
    return h


def _page(raw, index, n):
    abi, row, count = struct.unpack("<BHB", raw[:4])
    if (abi, row, count) != (1, index, n) or len(raw) != 4+8*n:
        raise ValueError("T21 invalid data page")
    values = {}
    for k, (stamp, raw_value) in enumerate(struct.iter_unpack("<II", raw[4:])):
        key = FIELDS[k]
        value = raw_value - (1 << 32) if key in SIGNED and raw_value >= (1 << 31) else raw_value
        values[key] = dict(elapsed_ms=stamp, raw=value)
    return dict(node=index%AXES+1, round=index//AXES+1, values=values)


def summarize(rows):
    result = []
    for j in range(1, AXES+1):
        axis = [row["values"] for row in rows if row["node"] == j]
        pos = [a["position"]["raw"] for a in axis if "position" in a]
        internal = [a["position_internal"]["raw"] for a in axis if "position_internal" in a]
        vel = [a["velocity"] for a in axis if "velocity" in a]
        v = [a["raw"] for a in vel]
        intervals = [b["elapsed_ms"]-a["elapsed_ms"] for a,b in zip(vel, vel[1:])]
        result.append(dict(node=j, complete_rows=sum(len(a)==len(FIELDS) for a in axis),
                           velocity_samples=len(v), velocity_nonzero=sum(x!=0 for x in v),
                           velocity_min=min(v,default=None), velocity_max=max(v,default=None),
                           position_min=min(pos,default=None), position_max=max(pos,default=None),
                           internal_min=min(internal,default=None), internal_max=max(internal,default=None),
                           velocity_interval_min_ms=min(intervals,default=None),
                           velocity_interval_max_ms=max(intervals,default=None)))
    return result


def run_feedback(rpc, log, decode_status):
    log.update(characterization_only=True, standstill_qualified=False,
               motion_authorized=False, homing_ready=False, acquisition_complete=False)
    if decode_header(rpc(0x3f, b"\0"))["state"] != 0:
        raise ValueError("T21 requires fresh dedicated build")
    rpc(0x3f, b"T21!")
    deadline = time.monotonic()+65
    previous = 0
    started = None
    last = -1
    while time.monotonic() < deadline:
        time.sleep(.15)
        raw = rpc(0x3f, b"\0")
        h = log["feedback_audit"] = decode_header(raw)
        if (h["state"] == 0 or h["received"] < previous or
                (started is not None and h["started_ms"] != started)):
            raise ValueError("T21 stale or regressing report")
        previous, started = h["received"], h["started_ms"]
        progress = h["received"]//(TOTAL//12)
        if progress != last:
            print(f"T21 state={h['state']} received={h['received']}/{TOTAL}")
            last = progress
        if h["state"] >= 2:
            break
    else:
        raise TimeoutError("T21 acquisition timeout")
    rows = log["feedback_rows"] = []
    for first in range(0, h["received"], len(FIELDS)):
        i = first//len(FIELDS)
        rows.append(_page(rpc(0x3f, b"\x01"+struct.pack("<H", i)),
                          i, min(len(FIELDS),h["received"]-first)))
    log["feedback_summary"] = summarize(rows)
    final = log["after_feedback"] = decode_status(rpc(8))
    stable = rpc(0x3f,b"\0") == raw
    if not stable:
        raise ValueError("T21 terminal report changed during readback")
    stamp = -1
    anchors = {}
    violations = []
    sample_index = 0
    for row in rows:
        for key, data in row["values"].items():
            t, value = data["elapsed_ms"], data["raw"]
            if not stamp <= t <= h["elapsed_ms"] or not sample_index*20 <= t < DEADLINE_MS:
                raise ValueError("T21 inconsistent timestamps")
            stamp = t
            sample_index += 1
            if key in ("status_before","status_after") and (value > 0xffff or value&0x6f != 0x40):
                violations.append((row["node"],key,value))
            if key in ("controlword","error_code") and value:
                violations.append((row["node"],key,value))
            if key == "position":
                anchor = anchors.setdefault(row["node"], value)
                if abs(value-anchor)>DRIFT_LIMIT:
                    violations.append((row["node"],key,value))
    log["feedback_guard_violations"] = violations
    if h["anchor_mask"] != sum(1<<(j-1) for j in anchors):
        raise ValueError("T21 inconsistent anchor mask")
    if h["state"] != 2:
        raise ValueError(f"T21 terminal acquisition failure: {h}")
    if (violations or final["preop"] != 63 or final["live"] != 63
            or final["tx_idle"] != 1 or any(final[k] for k in
            ("permit","configured_node","motion_enabled","stage","error","bus_fault","scan_state"))):
        raise ValueError("T21 terminal interlocks")
    log["feedback_data_complete"] = True
