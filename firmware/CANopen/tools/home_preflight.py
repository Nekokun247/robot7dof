"""T16: one stationary PRE-OP inventory. No drive writes or motion authorization."""
import time
import home_audit as home

OBJECTS = home.OBJECTS.copy()
OBJECTS[3:7] = [(0x2003, 7, 1), (0x6063, 0, 4), (0x6067, 0, 4), (0x2002, 11, 2)]
ABI = 3

# Raw settings observed in T14 v0.3.5, 20261220_004722. Neither direction
# field proves the sign of a CANopen command relative to a URDF joint.
DIR = (1, 1, 1, 1, 1, 0)
ORIGIN_DIR = (0, 1, 1, 0, 1, 1)
HOME_RPM = (50, 50, 50, 30, 15, 15)
MAX_RPM = (333, 333, 417, 300, 225, 225)
JOINT_CD = ((-9000, 9000), (-2000, 11500), (-4000, 12000),
            (-12000, 6500), (-12000, 12000), (-18000, 6500))


def assess(axis, j):
    row = home.summary(axis, j + 1)
    del row["identity"]
    tdp, internal, window, tenths = (axis[i]["value"] for i in range(3, 7))
    rpm = HOME_RPM[j]
    expected = dict(direction_raw=DIR[j], origin_direction_raw=ORIGIN_DIR[j],
                    homing_method=-4, origin_mode_raw=3, auto_home_raw=0,
                    origin_speed_rpm=rpm, home_speed_x10rpm=[10*rpm]*2,
                    configured_speed_limit_raw=MAX_RPM[j], quick_stop_raw=0,
                    mode_display=8, modes_raw=0x3ed, origin_timeout_ms=50000,
                    interpolation_period_raw=60, interpolation_exponent=-3)
    changes = {k: v for k, v in expected.items() if row[k] != v}
    timeout = row["origin_timeout_ms"]
    ceiling = home.TIMEOUT_S[j]*1000
    # Comparison in integer units with one count rounding tolerance.
    consistent = None
    if window and tenths:
        consistent = abs(3600*window - 51200*tenths) <= 3600
    # Offline proposal only. No target may increase the installed timeout.
    row.update(timeout_candidate_ms=min(timeout, ceiling) if timeout >= 10 else None,
               period_requires_setup=(row["interpolation_period_raw"], row["interpolation_exponent"]) != (10,-3),
               s_postdp_raw=tdp, position_internal=internal,
               window_counts=window, window_tenth_degree=tenths,
               window_consistent_with_51200=consistent,
               t14_expected_for_changed_fields=changes,
               timeout_conflict=not 0 < timeout <= ceiling,
               legacy_joint_limits_cd=JOINT_CD[j], legacy_joint_sign=1,
               physical_scale_confirmed=False, motor_sign_confirmed=False)
    return row


def run_preflight(rpc, log, decode_status):
    log.update(motion_authorized=False, mapping_confirmed=False, homing_ready=False,
               legacy_home_order=home.ORDER, acquisition_complete=False)
    eds = home.load_eds()
    initial = log["home_initial"] = home.decode_report(rpc(0x3f, b"\0"))
    if initial["node"] != 1 or any(initial[k] for k in (
            "state", "reason", "object", "pending", "replies", "aborts", "started", "completed")):
        raise ValueError("T16 requires fresh HOME_AUDIT boot")
    if rpc(0x3f, b"T16!"):
        raise ValueError("Unexpected T16 start response")
    deadline = time.monotonic() + 18
    while time.monotonic() < deadline:
        time.sleep(.08)
        report = log["home_audit"] = home.decode_report(rpc(0x3f, b"\0"), OBJECTS, ABI)
        if report["state"] in (2, 3):
            break
        if report["state"] != 1:
            raise ValueError("Lost T16 session")
    else:
        raise TimeoutError("T16 inventory timeout")

    rows = log["home_rows"] = []
    for node in range(1, 7):
        axis = []
        rows.append(axis)
        for page in range((len(OBJECTS)+7)//8):
            data = rpc(0x3f, bytes([1, node, page]))
            axis.extend(home.decode_page(data, node, page, eds, OBJECTS, ABI))
    status = log["home_final"] = decode_status(rpc(8))
    last = log["home_verified"] = home.decode_report(rpc(0x3f, b"\0"), OBJECTS, ABI)
    elapsed = (report["completed"] - report["started"]) & 0xffffffff
    if (last != report or report["object"] != len(OBJECTS) or report["node"] != 1
            or not (6*len(OBJECTS)-1)*20 <= elapsed < 15000
            or not home.completed(report, rows)
            or status["live"] != 63 or status["preop"] != 63 or status["tx_idle"] != 1
            or any(status[k] for k in ("permit", "motion_enabled", "configured_node",
                                       "stage", "scan_state", "bus_fault", "error"))):
        raise ValueError("T16 incomplete or interlock changed; inspect reports and raw rows")
    log["acquisition_complete"] = True
    summary = log["home_summary"] = [assess(axis, j) for j, axis in enumerate(rows)]
    log["timeout_conflicts"] = [r["node"] for r in summary if r["timeout_conflict"]]
    log["period_setup_nodes"] = [r["node"] for r in summary if r["period_requires_setup"]]
    log["t14_changed_nodes"] = [r["node"] for r in summary if r["t14_expected_for_changed_fields"]]
    log["unverified"] = ["CANopen scale/sign", "method -4 semantics", "limit polarity",
                         "search and offset bounds", "stop path"]
    print("T16 acquisition only. HOMING LOCKED. Timeout conflicts:", log["timeout_conflicts"],
          "T14 changes:", log["t14_changed_nodes"], "S_PosTDP:", [r["s_postdp_raw"] for r in summary])
