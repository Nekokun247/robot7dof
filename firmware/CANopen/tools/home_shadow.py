"""T19 locked STM32 simulation. The lease only sustains the virtual drive bank."""
import struct
import time

REPORT = struct.Struct("<8B2I4H2I")
FIELDS = ("abi", "state", "error", "transport_error", "controller_error",
          "virtual_homed", "period_mask", "timeout_mask", "epochs", "peak_us",
          "mode_changes", "reads", "hm_edges", "pp_edges", "min_interval_us", "max_interval_us")


def verify_shadow(rpc, log, decode_status):
    log["synthetic_feedback"] = True
    if log["mode_mismatch_nodes"] or not log["acquisition_complete"]:
        raise ValueError("Invalid T19 inventory")
    if rpc(0x3f, b"T19!"):
        raise ValueError("Unexpected T19 start reply")
    deadline = time.monotonic() + 55
    previous = 0
    while time.monotonic() < deadline:
        time.sleep(.1)
        r = log["home_shadow"] = dict(zip(FIELDS, REPORT.unpack(rpc(0x3f, b"\x02"))))
        if (r["abi"] != 1 or r["state"] not in (1, 2, 3) or r["epochs"] < previous
                or r["peak_us"] >= 1000 or any(r[k] for k in FIELDS[2:5])):
            raise ValueError(f"T19 simulation fault {r}")
        previous = r["epochs"]
        if r["state"] == 3:
            break
    else:
        raise TimeoutError("T19 simulation timeout")
    for key, nodes in (("period_mask", "period_setup_nodes"), ("timeout_mask", "timeout_conflicts")):
        if r[key] != sum(1 << (n-1) for n in log[nodes]):
            raise ValueError(f"T19 inconsistent {key}")
    if (r["virtual_homed"] != 63 or r["epochs"] != 4157 or not r["peak_us"]
            or not 9900 <= r["min_interval_us"] <= r["max_interval_us"] <= 10100
            or [r[k] for k in FIELDS[10:14]] != [18, 90, 6, 6]):
        raise ValueError("T19 incomplete virtual sequence")
    final = log["shadow_final"] = decode_status(rpc(8))
    if (final["live"] != 63 or final["preop"] != 63 or final["tx_idle"] != 1
            or any(final[k] for k in ("permit", "motion_enabled", "configured_node",
                                      "stage", "scan_state", "bus_fault", "error"))
            or REPORT.unpack(rpc(0x3f, b"\x02")) != tuple(r.values())):
        raise ValueError("T19 terminal interlock changed")
