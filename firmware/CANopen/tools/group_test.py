"""T09 read-only scan, optionally followed by T10 disabled-drive PDO/SYNC."""
import argparse
import json
import struct
import time
from pathlib import Path
from hold_test import decode_status
from monitor import packet, frames, decode, BASE_FIELDS, EXTRA_FIELDS, sequence_gap

HEADER = struct.Struct("<4B4H")
AXIS = struct.Struct("<HHiI")


def unpack(data):
    if len(data) != HEADER.size + 6 * AXIS.size + 4:
        raise ValueError("Invalid group report size")
    result = dict(zip("state error node sub index cycles replies max_ms".split(), HEADER.unpack_from(data)))
    result["detail"] = int.from_bytes(data[-4:], "little")
    result["axes"] = [dict(zip(("statusword", "samples", "position", "peak_drift"),
                               AXIS.unpack_from(data, HEADER.size + i * AXIS.size))) for i in range(6)]
    return result


def passed(r):
    return (r["state"] == 3 and not r["error"] and r["cycles"] == r["replies"] == 1200
            and r["max_ms"] < 10 and len(r["axes"]) == 6
            and all(a["samples"] == 100 and a["statusword"] & 0x4f == 0x40 for a in r["axes"]))


PROBE = struct.Struct("<8B12I12H")


def decode_probe(payload):
    fields = ("state error failed_state phase restored rx1 rx2 heartbeat cycles paired rpdo "
              "events periods min_us max_us min_gap_us max_span_us max_feedback_us "
              "max_late_us fault_id").split()
    values = PROBE.unpack(payload)
    result = dict(zip(fields, values))
    result["pairs"] = list(values[20::2])
    result["statuswords"] = list(values[21::2])
    return result


def probe_passed(r):
    return (r["state"] == 6 and not r["error"] and r["restored"] == 1
            and r["rx1"] == r["rx2"] == r["heartbeat"] == 63
            and r["cycles"] == r["paired"] == r["events"] == 1000
            and r["rpdo"] == 6000 and r["periods"] == 999
            and 9900 <= r["min_us"] <= r["max_us"] <= 10100
            and 500 <= r["min_gap_us"] < r["max_span_us"] <= 2300
            and 0 < r["max_feedback_us"] < 7800 and r["max_late_us"] <= 50
            and r["pairs"] == [1000]*6 and all(sw & 0x4f == 0x40 for sw in r["statuswords"]))


def live_probe(rpc, log):
    rpc(0x38, b"T10")
    end = time.monotonic() + 23
    last = None
    while time.monotonic() < end:
        time.sleep(.05)
        r = log["probe"] = decode_probe(rpc(0x39))
        progress = (r["state"], r["cycles"]//100)
        if progress != last:
            print(f"T10 state={r['state']} paired={r['paired']} error={r['error']}")
            last = progress
        if r["state"] in (6, 7):
            final = log["after_probe"] = decode_status(rpc(8))
            if (not probe_passed(r) or final["preop"] != 63 or final["bus_fault"]
                    or any(log["uart"][key] for key in ("gaps", "resets", "crc_errors"))
                    or log["uart"]["samples"] - log["t09_uart_samples"] < 1000
                    or log["last_telemetry"]["sync_events"] != 1000):
                raise ValueError(f"T10 failed, PRE-OP confirmed mask={final['preop']:#04x}")
            return
    raise TimeoutError("T10 timeout, PRE-OP unconfirmed")


def run(link, log, probe=False):
    buf = bytearray()
    stats = log["uart"] = dict(crc_errors=0, discarded_bytes=0, gaps=0, resets=0, samples=0)
    probing = False
    seq = 0
    previous = None

    def rpc(cmd, data=b""):
        nonlocal seq, previous
        seq = (seq + 1) & 255
        wire = packet(cmd, seq, data)
        if link.write(wire) != len(wire):
            raise IOError("Short UART write")
        end = time.monotonic() + 1
        while time.monotonic() < end:
            buf.extend(link.read(512))
            response = None
            for msg in frames(buf, stats):
                if msg[0] == 0xc0:
                    t = dict(zip(BASE_FIELDS + EXTRA_FIELDS, decode(msg[2:])))
                    current = (t["telemetry_seq"], t["mcu_tick_ms"])
                    gaps, resets = sequence_gap(previous, current)
                    previous = current
                    stats["samples"] += 1
                    stats["gaps"] += gaps
                    stats["resets"] += resets
                    log["last_telemetry"] = t
                    if (not probing and t["sync_events"]) or any(t[k] for k in ("error", "phase", "can_rx_lost", "bus_error", "can_tx_errors",
                                          "missed_ticks", "sync_event_lost", "control_deadline_misses", "telemetry_skipped",
                                          "tx_queue_drop", "dma_tx_timeouts", "dma_tx_start_errors",
                                          "uart_hal_errors", "tx_failed_frames")):
                        raise ValueError("MCU counters or state failed")
                elif msg[:2] == bytes([cmd | 128, seq]):
                    if len(msg) < 3 or msg[2]:
                        raise ValueError(f"Rejected command {cmd}: {msg.hex()}")
                    response = msg[3:]
            if response is not None:
                return response
        raise TimeoutError(f"UART timeout on {cmd}")

    version = rpc(4)
    log["version"] = version.decode("ascii")
    if version not in (b"0.3.0", b"0.3.1") or (probe and version != b"0.3.1"):
        raise ValueError("Incompatible firmware version")
    deadline = time.monotonic() + 6
    while True:
        status = log["initial"] = decode_status(rpc(8))
        if any(status[k] for k in ("configured_node", "motion_enabled", "stage", "scan_state", "bus_fault")):
            raise ValueError("Requires fresh LOCKED boot, no previous scan")
        if status["live"] == status["preop"] == 63:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("Expected PRE-OP heartbeat from nodes 1..6")
        time.sleep(.15)
    rpc(13, b"T09")
    deadline = time.monotonic() + 25
    last = None
    while time.monotonic() < deadline:
        time.sleep(.05)
        r = log["report"] = unpack(rpc(14))
        progress = (r["state"], r["cycles"] // 100)
        if last != progress:
            print(f"state={r['state']} cycles={r['cycles']} replies={r['replies']}")
            last = progress
        if r["state"] in (1, 2):
            continue
        if not passed(r):
            raise ValueError(f"MCU error={r['error']} node={r['node']} OD=0x{r['index']:04X}:{r['sub']}")
        final = log["final"] = decode_status(rpc(8))
        if (final["scan_state"] != 2 or final["scan_ok_count"] != 216 or final["preop"] != 63
                or final["bus_fault"] or final["configured_node"] or final["stage"]
                or stats["samples"] < 1200 or stats["crc_errors"] or stats["gaps"] or stats["resets"]):
            raise ValueError("Final scan, heartbeat or telemetry failed")
        if probe:
            log["t09_uart_samples"] = stats["samples"]
            probing = True
            live_probe(rpc, log)
        return
    raise TimeoutError("Group test timeout")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--t10-disabled", action="store_true",
                        help="After T09, start targeted NMT and PDO/SYNC with disabled drives")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    prefix = "capture_pdo" if args.t10_disabled else "capture_group"
    if not args.output:
        args.output = Path(time.strftime(prefix+"_v031_%Y%m%d_%H%M%S.json"))
    log = {"result": "FAIL", "test": "T10" if args.t10_disabled else "T09"}
    with args.output.open("x", encoding="utf-8") as fp:
        try:
            import serial
            with serial.Serial(args.port, 460800, timeout=.02, write_timeout=.15) as link:
                run(link, log, args.t10_disabled)
            log["result"] = "PASS"
        except (Exception, KeyboardInterrupt) as exc:
            log["reason"] = str(exc) or type(exc).__name__
            print(log["reason"])
        finally:
            json.dump(log, fp, indent=2)
    print(log["result"], args.output)
    return int(log["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
