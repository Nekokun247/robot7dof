"""Read-only v0.4.6 commissioning evidence pages. Never grants admission."""
import struct

FIELDS = ("mechanics", "position_scale", "velocity_scale", "motor_polarity",
          "home_method", "stop_path", "limit_polarity", "search_corridor",
          "offset_corridor", "timeout", "interpolation", "profile_units",
          "settle_threshold")
REQUIRED = (1 << len(FIELDS)) - 1
CANDIDATE = (1 << 0) | (1 << 1) | (1 << 4)
HEADER = struct.Struct("<10B2H")
ROW = struct.Struct("<2B6H")


def read_readiness(rpc, log, *, history=None):
    """Capture pages after T09 or restored T22; eligibility may expire."""
    raw = rpc(0x41, b"\x07")
    abi, page, phase, fault, observed, eligible, blocked, quiet, ready, caps, epochs, tail = (
        HEADER.unpack(raw))
    if (abi, page, phase, fault, observed, blocked, ready, caps) != (1, 7, 2, 0, 63, 63, 0, 0):
        raise ValueError("T23 commissioning runtime is not locked UNHOMED")
    if eligible not in (0, 1):
        raise ValueError("T23 invalid inventory eligibility")
    if history is None:
        expected = [(0, 0, 0)] * 6
        header = (0, 0, 0)
    else:
        expected = [(a["tail"], a["changes"], a["nonzero"]) for a in history["axes"]]
        header = (1000, min(a[0] for a in expected),
                  sum((1 << j) for j, a in enumerate(expected) if a[0] >= 101))
        if len(expected) != 6 or not history["trace_complete"] or not history["replay_verified"] or eligible:
            raise ValueError("T22 history cannot be current inventory evidence")
    if (epochs, tail, quiet) != header:
        raise ValueError("Readiness history disagrees with independently replayed observation")
    axes = []
    for j in range(6):
        a, p, required, candidate, verified, streak, changes, nonzero = ROW.unpack(
            rpc(0x41, bytes([8+j])))
        if (a, p, required, candidate, verified) != (1, 8+j, REQUIRED, CANDIDATE, 0):
            raise ValueError(f"T23 unexpected calibration evidence J{j+1}")
        if (streak, changes, nonzero) != expected[j]:
            raise ValueError(f"T23 inconsistent historical feedback J{j+1}")
        axes.append(dict(node=j+1, evidence={k: "CANDIDATE" if candidate & (1<<i)
                         else "UNKNOWN" for i, k in enumerate(FIELDS)},
                         blockers=list(FIELDS), historical_raw_tail=streak,
                         historical_position_changes=changes, historical_nonzero_velocity=nonzero))
    last = HEADER.unpack(rpc(0x41, b"\x07"))
    if last[:5] != HEADER.unpack(raw)[:5] or last[6:] != HEADER.unpack(raw)[6:] or last[5] not in (0, 1) or last[5] > eligible:
        raise ValueError("T23 readiness changed while reading pages")
    log["commissioning_readiness"] = dict(phase=phase, fault=fault, observed=observed,
        diagnostic_inventory_eligible=bool(last[5]), config_blocked_mask=blocked,
        historical_raw_candidate_mask=quiet, historical_epochs=epochs,
        historical_group_tail=tail, axes=axes, standstill_qualified=False,
        homing_ready=False, motion_authorized=False)
