"""T04b HOLD / T05 fixed CSP excursion on ONE unloaded mechanically isolated motor."""
import argparse
import csv
import json
import struct
import time
from pathlib import Path
from monitor import packet, frames, decode, sequence_gap, BASE_FIELDS, EXTRA_FIELDS, HOST_FIELDS

STATUS = struct.Struct("<4BiII4B2BI6B6H6I2BH10BI")
STATUS_FIELDS = ("configured_node stage error node reference hold_cycles cycles emergency_attempted "
                 "emergency_queued nmt seen guard_mask guard_fault_node guard_reads").split()
STATUS_FIELDS += [f"nmt{i}" for i in range(1,7)]
STATUS_FIELDS += [f"guard_sw{i}" for i in range(1,7)]
STATUS_FIELDS += [f"guard_age_ms{i}" for i in range(1,7)]
STATUS_FIELDS += "scan_state scan_pending scan_ok_count admission last_start_reason last_start_status permit live preop tx_idle bus_fault motion_enabled direction_raw peak_tracking".split()
ALL_NODES = 0x3f
SCAN_NAMES = ("IDLE", "RUNNING", "DONE", "ABORTED")
ADMISSION_NAMES = ("READY", "LOCKED build", "Previous HOLD attempt; reboot required",
                   "Commissioning running / pending", "Commissioning aborted; inspect then reboot",
                   "Commissioning completed with SDO errors; inspect then reboot",
                   "Waiting for commissioning quiet interval", "CAN TX busy",
                   "CAN bus fault", "Missing CAN heartbeat", "Expected all nodes PRE-OP",
                   "START not active (PB12 LOW for >=1 s)", "Unknown scan state",
                   "Master not idle / healthy")
def admission_name(code):
    return ADMISSION_NAMES[code] if 0<=code<len(ADMISSION_NAMES) else f"unknown({code})"

class CommandRejected(ValueError):
    def __init__(self, cmd, status, raw):
        self.cmd, self.status = cmd, status
        super().__init__(f"Rejected cmd 0x{cmd:02X}: {error_name(status)} (0x{status:02X}, reply={raw.hex()})")

def output_paths(path, motion=False):
    """Choose fresh filenames; caller still opens both files exclusively."""
    if path is None:
        path = Path(time.strftime(("capture_motion_v014_" if motion else "capture_hold_v014_")+"%Y%m%d_%H%M%S.csv"))
    path = Path(path)
    if path.suffix.lower() != ".csv":
        raise ValueError("Use .csv output")
    candidate = path
    suffix = ".motion.json" if motion else ".hold.json"
    for n in range(2,10000):
        if not candidate.exists() and not candidate.with_suffix(suffix).exists():
            return candidate,candidate.with_suffix(suffix)
        candidate = path.with_name(f"{path.stem}_r{n:02d}{path.suffix}")
    raise FileExistsError("No unused output filename")

ERROR_NAMES = ("OK INVALID LOCKED BUSY LIMIT SEQUENCE SDO_ABORT TIMEOUT DRIVE BUS "
               "FEEDBACK INTERLOCK LATE FOLLOW MODE_ERROR").split()
def error_name(code):
    return ERROR_NAMES[code] if 0<=code<len(ERROR_NAMES) else str(code)

def decode_status(payload):
    return dict(zip(STATUS_FIELDS, STATUS.unpack(payload)))
def wait_reason(latest, status):
    if not latest:
        return "No telemetry"
    if latest["flags"] & 0x80 == 0:
        return "LOCKED build"
    missing = [i for i in range(1,7) if not latest["flags"] & (1<<(i-1))]
    if missing:
        return f"Missing CAN heartbeat: nodes {missing}"
    if latest["phase"] != 0 or latest["error"] or latest["bus_error"]:
        return f"MCU not idle/healthy: phase={latest['phase']} error={latest['error']} bus={latest['bus_error']}"
    bad = [i for i in range(1,7) if status[f"nmt{i}"] != 127]
    if bad:
        return f"Expected NMT Pre-operational (127): nodes {bad}"
    if status["admission"] != 0:
        return admission_name(status["admission"])
    if not latest["permit"]:
        return "START not active (PB12 LOW for >=1 s)"
    return "Waiting for stable heartbeat / NMT"

COUNTERS = ("telemetry_skipped", "missed_ticks", "can_rx_lost", "can_tx_errors", "bus_error",
            "sync_excluded", "sync_event_lost", "control_deadline_misses", "tx_queue_drop",
            "dma_tx_timeouts", "dma_tx_start_errors", "uart_hal_errors", "tx_failed_frames")

MOTION_COUNTS = 256
MOTION_CYCLES = 812

def run(args, link, log):
    buf = bytearray()
    stats = {"crc_errors": 0, "discarded_bytes": 0}
    seq = 0
    previous = latest = baseline = None
    received_at = 0
    gaps = resets = 0
    start_state = "not_sent"
    final = None
    initial = None
    peak_drift = 0
    peak_velocity = 0
    extrema = []
    direction = getattr(args, "direction", 0)
    motion = direction != 0
    label = "MOVE" if motion else "HOLD"
    def read():
        nonlocal previous, latest, received_at, gaps, resets, peak_drift, peak_velocity
        buf.extend(link.read(1 + link.in_waiting))
        replies = []
        for msg in frames(buf, stats):
            if msg[0] != 0xc0:
                replies.append(msg)
                continue
            row = decode(msg[2:])
            if len(row) != len(BASE_FIELDS) + len(EXTRA_FIELDS):
                raise ValueError("CO01 telemetry V2 required")
            extra = row[len(BASE_FIELDS):]
            gap, reset = sequence_gap(previous, extra)
            previous = extra
            gaps += gap
            resets += reset
            latest = dict(zip(BASE_FIELDS + EXTRA_FIELDS, row))
            received_at = time.monotonic()
            log.writerow((time.monotonic_ns(), *row, stats["crc_errors"],
                          stats["discarded_bytes"], gap, reset))
            if 15 <= latest["step"] <= 21:
                extrema.append(latest[f"pos{args.node}"])
                peak_velocity = max(peak_velocity, abs(latest[f"vel{args.node}"]))
        return replies

    def rpc(cmd, payload=b""):
        nonlocal seq
        seq = (seq+1)&255
        wire = packet(cmd, seq, payload)
        if link.write(wire) != len(wire):
            raise IOError("Short write")
        deadline = time.monotonic()+0.25
        while time.monotonic() < deadline:
            for msg in read():
                if tuple(msg[:2]) != (cmd|0x80, seq):
                    continue
                if len(msg) < 3:
                    raise ValueError(f"Malformed ACK for cmd 0x{cmd:02X}: {msg.hex()}")
                if msg[2]:
                    raise CommandRejected(cmd,msg[2],msg)
                return msg[3:]
        raise TimeoutError(f"UART response timeout: {cmd:02x}")

    try:
        if rpc(4) != b"0.1.4":
            raise ValueError("Requires v0.1.4")
        initial = decode_status(rpc(8))
        if initial["configured_node"] != args.node or initial["stage"] != 0:
            raise ValueError("Wrong build/node or previous run: reboot required")
        if motion and initial["motion_enabled"] != 1:
            raise ValueError("Motion requires CO_MOTION_TEST=1")
        print("Keep all six CAN nodes connected and PRE-OP. Verify isolated unloaded motor and independent cutoff. Hold physical START (PB12 LOW) continuously now.")
        deadline = time.monotonic()+30
        # Stable six-node heartbeat, all PRE-OP, plus physical permit; status polled before START only.
        stable = None
        next_status = 0.0
        while time.monotonic() < deadline:
            read()
            now = time.monotonic()
            if now >= next_status:
                initial = decode_status(rpc(8))
                next_status = now + 0.5
                print(f"WAIT: START={latest['permit'] if latest else '?'} "
                      f"live=0x{(latest['flags'] & ALL_NODES) if latest else 0:02X} "
                      f"NMT={[initial[f'nmt{i}'] for i in range(1,7)]} "
                      f"SCAN={SCAN_NAMES[initial['scan_state']] if initial['scan_state']<len(SCAN_NAMES) else '?'} "
                      f"SDO_OK={initial['scan_ok_count']}/216 | "
                      f"{wait_reason(latest, initial)}")
                if initial["admission"] in (1,2,4,5,8,12,13):
                    raise ValueError(admission_name(initial["admission"]))
            healthy = (latest and now-received_at < 0.25 and latest["flags"] == 0xbf
                       and latest["phase"] == 0 and not latest["error"] and not latest["bus_error"]
                       and initial["admission"] in (0,11)
                       and all(initial[f"nmt{i}"]==127 for i in range(1,7)))
            if healthy:
                stable = stable if stable is not None else now
                if now-stable >= 3 and latest["permit"] and initial["admission"]==0:
                    break
            else:
                stable = None
        else:
            raise TimeoutError(wait_reason(latest, initial))
        baseline = latest.copy()
        before = (stats["crc_errors"], stats["discarded_bytes"], gaps, resets)
        # Never auto-retry a rejected or ambiguous motion request.
        start_state = "uncertain"
        try:
            rpc(0x50, b"MOVE"+bytes([args.node,direction&255]) if motion else b"HOLD"+bytes([args.node]))
        except CommandRejected:
            start_state = "rejected"
            raise
        start_state = "accepted"
        print(f"{label} requested; maintain START until DONE. Independent cutoff on unsafe behavior.")
        deadline = time.monotonic()+(25 if motion else 115)
        next_keep = time.monotonic()
        next_print = next_keep
        while time.monotonic() < deadline:
            read()
            now = time.monotonic()
            if latest and latest["step"] in (24,25):
                # Give latched fault path time for its one best-effort disable.
                if latest["step"] == 25:
                    until = now+0.15
                    while time.monotonic()<until: read()
                final = decode_status(rpc(8))
                break
            if latest and now >= next_print:
                print(f"RUN: stage={latest['step']} cycle={latest['cycle']} START={latest['permit']} "
                      f"live=0x{latest['flags'] & ALL_NODES:02X} error={error_name(latest['error'])}")
                next_print = now+1
            if now-received_at>0.25:
                raise TimeoutError("Telemetry stopped")
            if now>=next_keep:
                try:
                    rpc(0x57)
                except CommandRejected:
                    # KEEP may race automatic termination; accept only a terminal report.
                    final = decode_status(rpc(8))
                    if final["stage"] not in (24,25):
                        final = None
                        raise
                    read()
                    break
                next_keep = now+0.10
        else:
            raise TimeoutError(f"{label} did not reach terminal state")
        peak_drift = max((abs(p-final["reference"]) for p in extrema), default=0)
        peak_tracking = final["peak_tracking"]
        excursion = max((direction*(p-final["reference"]) for p in extrema), default=0)
        endpoint_error = abs(latest[f"pos{args.node}"]-final["reference"])
        profile_ok = (final["direction_raw"] == (direction&255) and
                      (not motion or final["motion_enabled"]==1) and
                      final["hold_cycles"] == (MOTION_CYCLES if motion else 10000) and
                      (not motion or (MOTION_COUNTS-16 <= excursion <= MOTION_COUNTS+64 and
                       peak_drift <= MOTION_COUNTS+64 and peak_tracking <= 64 and endpoint_error <= 64)))
        changed = [k for k in COUNTERS if latest[k]!=baseline[k]]
        passed = (final["stage"] == 24 and not final["error"] and final["nmt"] == 127
                  and profile_ok and latest["step"] == 24
                  and latest[f"sw{args.node}"] & 0x6f == 0x40
                  and final["cycles"] == latest["sync_events"]
                  and final["guard_mask"] == (ALL_NODES & ~(1<<(args.node-1)))
                  and final["guard_reads"] >= 5 and not final["guard_fault_node"]
                  and all(final[f"nmt{i}"] == 127 for i in range(1,7))
                  and all((final[f"guard_sw{i}"] & 0x4f) == 0x40
                          and final[f"guard_age_ms{i}"] < 250
                          for i in range(1,7) if i != args.node)
                  and latest["sync_periods"] == latest["sync_events"]-1
                  and 9900 <= latest["sync_min_us"] <= latest["sync_max_us"] <= 10100
                  and not changed and (motion or peak_drift <= 64) and peak_velocity <= 2
                  and before == (stats["crc_errors"], stats["discarded_bytes"], gaps, resets))
        reason = None if passed else (
            f"MCU {error_name(final['error'])}, guard_fault_node={final['guard_fault_node']}"
            if final["error"] else "Terminal status or measured acceptance criterion failed")
        if reason:
            print(f"FAIL: {reason}")
            if final["stage"]!=24:
                print("Use independent cutoff; disabling is NOT confirmed.")
        return dict(result="PASS" if passed else "FAIL", reason=reason, start_state=start_state, status=final,
                    changed_counters=changed, direction=direction, peak_sampled_drift=peak_drift,
                    peak_firmware_tracking_error=peak_tracking, sampled_excursion=excursion,
                    endpoint_error=endpoint_error,
                    peak_sampled_velocity=peak_velocity, last_telemetry=latest,
                    host_stats=stats, gaps=gaps, resets=resets)
    except (Exception, KeyboardInterrupt) as exc:
        if start_state in ("accepted","uncertain") and final is None:
            # Best-effort STOP; loss of KEEP also intentionally expires permit.
            try: rpc(0x55)
            except (Exception, KeyboardInterrupt): pass
        if initial is not None and final is None:
            try: final = decode_status(rpc(8))
            except (Exception, KeyboardInterrupt): pass
        reason=str(exc) or "interrupted"
        if start_state=="rejected" and final is not None:
            # Firmware latches the admission reason at the actual START request.
            reason += f"; MCU admission={admission_name(final['last_start_reason'])}"
        print(f"FAIL: {reason}")
        if start_state in ("accepted","uncertain"):
            print("ABORT: use independent power cutoff; do NOT assume drive disabled.")
        elif start_state=="rejected":
            print(f"{label} explicitly rejected; no accepted {label} in this script. Check hardware state before retry.")
        else:
            print(f"Preflight refused; no {label} request sent by this script.")
        return dict(result="FAIL", reason=reason, start_state=start_state, status=final,
                    last_telemetry=latest, host_stats=stats, gaps=gaps, resets=resets)

def main(motion=False):
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--node", required=True, type=int, choices=range(1,7))
    parser.add_argument("--csv", type=Path, help="optional output path; existing files get an unused suffix")
    parser.add_argument("--confirm-isolated-bench", action="store_true", required=True)
    if motion:
        parser.add_argument("--direction", required=True, type=int, choices=(-1,1), help="raw motor encoder direction")
    args = parser.parse_args()
    try:
        args.csv,status_path=output_paths(args.csv, motion)
    except (ValueError,FileExistsError) as exc:
        parser.error(str(exc))
    print(f"Capture: {args.csv} | Report: {status_path}")
    with args.csv.open("x", newline="", encoding="utf-8", buffering=1) as f:
        log = csv.writer(f)
        log.writerow(["host_ns"]+BASE_FIELDS+EXTRA_FIELDS+HOST_FIELDS)
        with serial.Serial(args.port, 460800, timeout=0.01, write_timeout=0.15) as link:
            result = run(args, link, log)
    with status_path.open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(result["result"], status_path)
    raise SystemExit(0 if result["result"]=="PASS" else 1)

if __name__ == "__main__":
    main()
