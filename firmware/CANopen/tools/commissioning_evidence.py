"""Offline review of real T18/T19 and T22 captures. No serial or CAN access."""
import argparse
import hashlib
import json
from pathlib import Path

from feedback_window import replay, WINDOW, EPOCHS
from group_test import probe_passed, uart_integrity
from home_audit import completed, TIMEOUT_S
from home_preflight import TRANSPORT
from readiness import FIELDS, CANDIDATE


def require(ok, message):
    if not ok:
        raise ValueError(message)


def disabled(s):
    return s["live"] == s["preop"] == 63 and s["tx_idle"] == 1 and not any(
        s[k] for k in ("permit", "motion_enabled", "configured_node", "stage", "bus_fault", "error"))


def clean(log):
    return not uart_integrity(log["uart"]) and all(not v for k, v in log["mcu_uart_after"].items()
                                                   if k != "rx_frames_ok")


def review(inventory, feedback):
    require(inventory["test"] in ("T18", "T19") and inventory["result"] == "PASS"
            and inventory["acquisition_complete"] and clean(inventory), "Invalid historical inventory")
    head, rows = inventory["home_audit"], inventory["home_rows"]
    require(head["version"] == 4 and head == inventory["home_verified"] and completed(head, rows)
            and disabled(inventory["home_final"]), "Incomplete historical inventory")
    # Verify OD identity, width and signed values for the fields used below.
    for axis in rows:
        for i, (obj, sub, width) in enumerate(TRANSPORT):
            row = axis[i]
            require((row["slot"], int(row["index"], 16), row["sub"], row["size"]) == (i,obj,sub,width)
                    and 0 <= row["raw"] < (1 << (8*width)), "Invalid inventory object")
        for i in (9, 20, 30, 31):
            row = axis[i]
            require(row["value"] == int.from_bytes(row["raw"].to_bytes(row["size"], "little"),
                    "little", signed=i in (9, 31)), "Inventory signed value mismatch")

    require(feedback["test"] == "T22" and feedback["result"] == "PASS" and clean(feedback)
            and probe_passed(feedback["probe"]) and disabled(feedback["after_probe"]),
            "Incomplete historical T22 transport")
    wire = feedback["home_wire"]
    require(wire["queued"] == wire["confirmed"] == wire["replies"] == 48 and wire["state"] == 6
            and not wire["abort_code"], "Incomplete T22 uploads")
    require(len(feedback["wire_values_raw"]) == 6 and all(
            r["6040"] == r["603F"] == 0 and r["6060"] == r["6061"] == 8
            for r in feedback["wire_values_raw"]), "T22 invalid disabled mode")
    q = feedback["feedback_qualification"]
    anchors = [r[0] for r in feedback["runtime"]["t09_raw_status"]]
    actual = replay(q["trace"], anchors)
    require(actual["epochs"] == EPOCHS == q["complete_paired_epochs"] and q["window_samples"] == WINDOW
            and actual["axes"] == q["axes"] and actual["group_tail"] == q["group_tail"]
            and actual["group_max"] == q["group_max"], "T22 trace summary mismatch")
    summaries = feedback["feedback_characterization"]["axes"]
    require(len(summaries) == 6 and all(all(s[k] == v for k,v in a.items())
            for a,s in zip(actual["observations"], summaries)), "T22 raw observations mismatch")
    result = []
    for j, (axis, raw) in enumerate(zip(rows, actual["axes"])):
        timeout = axis[20]["value"]
        period, exponent = axis[30]["value"],axis[31]["value"]
        result.append(dict(node=j+1, evidence={k: "CANDIDATE" if CANDIDATE & (1<<i)
                else "UNKNOWN" for i,k in enumerate(FIELDS)},
            historical_drive_timeout_ms=timeout, legacy_host_timeout_ms=TIMEOUT_S[j]*1000,
            timeout_conflict=not 0 < timeout <= TIMEOUT_S[j]*1000,
            historical_interpolation=[period,exponent], schedule_match=(period,exponent)==(10,-3),
            historical_method=axis[9]["value"], historical_raw_window=raw,
            raw_quiet_candidate=raw["tail"]>=WINDOW, blockers=list(FIELDS)))
    return dict(observation_only=True, source_sessions_distinct=True,
        historical_group_tail=actual["group_tail"], historical_epochs=actual["epochs"],
        axes=result, standstill_qualified=False, homing_ready=False, motion_authorized=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("inventory", type=Path)
    p.add_argument("feedback", type=Path)
    a=p.parse_args()
    source=[x.read_bytes() for x in (a.inventory,a.feedback)]
    result=review(*(json.loads(x) for x in source))
    result["source_sha256"]=[hashlib.sha256(x).hexdigest() for x in source]
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
