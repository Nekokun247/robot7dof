"""T09. Locked STM32 only. No NMT, writes or motion commands."""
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


def run(link, log):
    buf = bytearray()
    stats = log["uart"] = dict(crc_errors=0, discarded_bytes=0, gaps=0, resets=0, samples=0)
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
                    if any(t[k] for k in ("error", "phase", "can_rx_lost", "bus_error", "can_tx_errors",
                                          "missed_ticks", "sync_events", "telemetry_skipped",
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

    if rpc(4) != b"0.3.0":
        raise ValueError("Requires firmware 0.3.0")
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
        return
    raise TimeoutError("Group test timeout")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--output", type=Path, default=Path(time.strftime("capture_group_v030_%Y%m%d_%H%M%S.json")))
    args = parser.parse_args()
    log = {"result": "FAIL"}
    with args.output.open("x", encoding="utf-8") as fp:
        try:
            import serial
            with serial.Serial(args.port, 460800, timeout=.02, write_timeout=.15) as link:
                run(link, log)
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
