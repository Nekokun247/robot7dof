"""T04: fixed-position HOLD on ONE isolated, unloaded bench motor; never a joint trajectory."""
import argparse
import csv
import json
import struct
import time
from pathlib import Path
from monitor import packet, frames, decode, sequence_gap, BASE_FIELDS, EXTRA_FIELDS, HOST_FIELDS

STATUS = struct.Struct("<4BiII4B")
STATUS_FIELDS = "configured_node stage error node reference hold_cycles cycles emergency_attempted emergency_queued nmt seen".split()
COUNTERS = ("telemetry_skipped", "missed_ticks", "can_rx_lost", "can_tx_errors", "bus_error",
            "sync_excluded", "sync_event_lost", "control_deadline_misses", "tx_queue_drop",
            "dma_tx_timeouts", "dma_tx_start_errors", "uart_hal_errors", "tx_failed_frames")

def run(args, link, log):
    buf = bytearray()
    stats = {"crc_errors": 0, "discarded_bytes": 0}
    seq = 0
    previous = latest = baseline = None
    received_at = 0
    gaps = resets = 0
    started = False
    final = None
    peak_drift = 0
    peak_velocity = 0
    extrema = []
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
                if len(msg) < 3 or msg[2]:
                    raise ValueError(f"Rejected cmd {cmd:02x}: {msg.hex()}")
                return msg[3:]
        raise TimeoutError(f"UART response timeout: {cmd:02x}")

    try:
        if rpc(4) != b"0.1.3":
            raise ValueError("Requires v0.1.3")
        initial = dict(zip(STATUS_FIELDS, STATUS.unpack(rpc(8))))
        if initial["configured_node"] != args.node or initial["stage"] != 0:
            raise ValueError("Wrong build/node or previous run: reboot required")
        print("Verify bench isolation and independent cutoff. Hold physical START continuously now.")
        deadline = time.monotonic()+30
        # Observe stable single-node heartbeat for at least 3 s before allowing start.
        stable = None
        while time.monotonic() < deadline:
            read()
            if latest and latest["flags"] == (0x80 | 1<<(args.node-1)) and latest["phase"] == 0 and not latest["error"]:
                stable = stable if stable is not None else time.monotonic()
                if time.monotonic()-stable >= 3 and latest["permit"]:
                    break
            else:
                stable = None
        else:
            raise TimeoutError("No stable isolated node and physical permit")
        baseline = latest.copy()
        before = (stats["crc_errors"], stats["discarded_bytes"], gaps, resets)
        started = True  # ambiguous START ACK is treated as potentially active
        rpc(0x50, b"HOLD"+bytes([args.node]))
        print("HOLD requested; maintain START until DONE. Independent cutoff on unsafe behavior.")
        deadline = time.monotonic()+115
        next_keep = time.monotonic()
        while time.monotonic() < deadline:
            read()
            now = time.monotonic()
            if latest and latest["step"] in (24,25):
                # Give latched fault path time for its one best-effort disable.
                if latest["step"] == 25:
                    until = now+0.15
                    while time.monotonic()<until: read()
                final = dict(zip(STATUS_FIELDS, STATUS.unpack(rpc(8))))
                break
            if now-received_at>0.25:
                raise TimeoutError("Telemetry stopped")
            if now>=next_keep:
                try:
                    rpc(0x57)
                except ValueError:
                    # KEEP may race automatic termination; accept only a terminal report.
                    final = dict(zip(STATUS_FIELDS, STATUS.unpack(rpc(8))))
                    if final["stage"] not in (24,25):
                        final = None
                        raise
                    read()
                    break
                next_keep = now+0.10
        else:
            raise TimeoutError("HOLD did not reach terminal state")
        peak_drift = max((abs(p-final["reference"]) for p in extrema), default=0)
        changed = [k for k in COUNTERS if latest[k]!=baseline[k]]
        passed = (final["stage"] == 24 and not final["error"] and final["nmt"] == 127
                  and final["hold_cycles"] == 10000 and latest["step"] == 24
                  and latest[f"sw{args.node}"] & 0x6f == 0x40
                  and final["cycles"] == latest["sync_events"]
                  and latest["sync_periods"] == latest["sync_events"]-1
                  and 9900 <= latest["sync_min_us"] <= latest["sync_max_us"] <= 10100
                  and not changed and peak_drift <= 64 and peak_velocity <= 2
                  and before == (stats["crc_errors"], stats["discarded_bytes"], gaps, resets))
        return dict(result="PASS" if passed else "FAIL", status=final,
                    changed_counters=changed, peak_sampled_drift=peak_drift,
                    peak_sampled_velocity=peak_velocity, last_telemetry=latest,
                    host_stats=stats, gaps=gaps, resets=resets)
    except (Exception, KeyboardInterrupt) as exc:
        if started and final is None:
            # Best-effort STOP; loss of KEEP also intentionally expires permit.
            try: rpc(0x55)
            except (Exception, KeyboardInterrupt): pass
        print("ABORT: use independent power cutoff; do NOT assume drive disabled.")
        return dict(result="FAIL", reason=str(exc) or "interrupted", status=final,
                    last_telemetry=latest, host_stats=stats, gaps=gaps, resets=resets)

def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--node", required=True, type=int, choices=range(1,7))
    parser.add_argument("--csv", required=True, type=Path)
    parser.add_argument("--confirm-isolated-bench", action="store_true", required=True)
    args = parser.parse_args()
    if args.csv.suffix.lower() != ".csv":
        parser.error("Use .csv output")
    status_path = args.csv.with_suffix(".hold.json")
    if args.csv.exists() or status_path.exists():
        parser.error("Output already exists")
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
