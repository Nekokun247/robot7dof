"""Read-only CANopen telemetry (v0.1.0–v0.1.5; optional read-only SDO commissioning)."""
import argparse
import binascii
import csv
import struct
import time
from pathlib import Path
from contextlib import ExitStack

BASE = struct.Struct("<8BII" + "iiHH" * 6 + "H5B")
EXTRA = struct.Struct("<24I")
MOTION = struct.Struct("<iIIBBBB")
MOTION_FIELDS = "sample_target sample_cycle sample_delta sample_stage sample_supervision recovery recovery_sw_valid".split()
BASE_FIELDS = (
    "phase error mode mask node step expired permit cycle abort".split()
    + [f"{key}{axis}" for axis in range(1, 7) for key in ("pos", "vel", "sw", "emcy")]
    + "index sub seq seen1 seen2 flags".split()
)
EXTRA_FIELDS = (
    "telemetry_seq mcu_tick_ms mcu_us telemetry_skipped missed_ticks "
    "telemetry_late_max_us can_rx_lost can_tx_errors bus_error "
    "sync_events sync_periods sync_min_us sync_avg_us sync_max_us "
    "sync_excluded sync_event_lost control_deadline_misses reset_cause heap_min_free tx_queue_drop dma_tx_timeouts "
    "dma_tx_start_errors uart_hal_errors tx_failed_frames"
).split()
HOST_FIELDS = ["host_crc_errors", "host_discarded_bytes", "host_seq_gap", "host_seq_reset"]
MAX_PAYLOAD = 208


def packet(cmd, seq, payload=b""):
    body = bytes([len(payload), cmd, seq]) + payload
    return b"\xaa\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xffff))


def frames(buf, stats=None):
    while len(buf) >= 7:
        if buf[:2] != b"\xaa\x55" or buf[2] > MAX_PAYLOAD:
            del buf[0]
            if stats is not None:
                stats["discarded_bytes"] += 1
            continue
        end = buf[2] + 7
        if len(buf) < end:
            break
        if binascii.crc_hqx(buf[2:end-2], 0xffff) != int.from_bytes(buf[end-2:end], "little"):
            if stats is not None:
                stats["crc_errors"] += 1
                stats["discarded_bytes"] += 1
            del buf[0]
            continue
        yield bytes(buf[3:end-2])
        del buf[:end]


def decode(payload):
    if len(payload) == BASE.size:
        return BASE.unpack(payload)
    if len(payload) == BASE.size + EXTRA.size:
        return BASE.unpack_from(payload) + EXTRA.unpack_from(payload, BASE.size)
    if len(payload) == BASE.size + EXTRA.size + MOTION.size:
        return BASE.unpack_from(payload) + EXTRA.unpack_from(payload, BASE.size) + MOTION.unpack_from(payload, BASE.size+EXTRA.size)
    raise ValueError(f"Unsupported telemetry length {len(payload)}")


def following_error(base,motion):
    # target minus actual from the SAME TPDO2. No sample -> no error.
    if not motion or not motion[1] or not 1<=base[4]<=6:
        return ""
    return motion[0]-base[10+4*(base[4]-1)]


def sequence_gap(previous, current):
    """Return (missing slots, discontinuity). Supports uint32 rollover."""
    if previous is None:
        return 0, 0
    seq_delta = (current[0] - previous[0]) & 0xffffffff
    tick_delta = (current[1] - previous[1]) & 0xffffffff
    # A reset/backward jump or duplicate must not become billions of losses.
    if not 0 < seq_delta < 0x80000000 or tick_delta >= 0x80000000:
        return 0, 1
    return seq_delta - 1, 0


def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--csv")
    parser.add_argument("--quiet", action="store_true", help="disable live terminal output")
    parser.add_argument("--duration", type=float, help="capture duration in seconds")
    parser.add_argument("--commission", metavar="SDO_CSV", help="start one read-only SDO scan; reboot to repeat")
    args = parser.parse_args()
    commission = None
    if args.commission:
        from commission import Commission
        if Path(args.commission).suffix.lower() != ".csv":
            parser.error("--commission requires a .csv output filename")
        if args.csv and Path(args.csv).resolve() in (Path(args.commission).resolve(), Path(args.commission).with_suffix(".uart.json").resolve()):
            parser.error("capture and commissioning outputs must differ")
        commission = Commission(args.commission, packet)
    if args.duration is not None and args.duration <= 0:
        parser.error("--duration must be positive")
    with ExitStack() as stack:
        log = None
        output = None
        if args.csv:
            output = stack.enter_context(open(args.csv, "x", newline="", encoding="utf-8"))
            log = csv.writer(output)
            log.writerow(["host_ns"] + BASE_FIELDS + EXTRA_FIELDS + MOTION_FIELDS + ["following_error_counts"] + HOST_FIELDS)
        link = stack.enter_context(serial.Serial(args.port, 460800, timeout=0.02, write_timeout=0.2))
        buf = bytearray()
        stats = {"crc_errors": 0, "discarded_bytes": 0}
        last_print = last_flush = start = time.monotonic()
        previous = None
        received = gaps = resets = 0
        try:
            while args.duration is None or time.monotonic() - start < args.duration:
                if commission:
                    commission.tick(link, time.monotonic())
                buf.extend(link.read(1 + link.in_waiting))
                for msg in frames(buf, stats):
                    if commission:
                        commission.receive(msg, time.monotonic())
                    if msg[0] != 0xc0 or len(msg) not in (BASE.size + 2, BASE.size + EXTRA.size + 2, BASE.size + EXTRA.size + MOTION.size + 2):
                        continue
                    host_ns = time.monotonic_ns()
                    row = decode(msg[2:])
                    base, extra = row[:len(BASE_FIELDS)], row[len(BASE_FIELDS):len(BASE_FIELDS)+len(EXTRA_FIELDS)]
                    motion = row[len(BASE_FIELDS)+len(EXTRA_FIELDS):]
                    following = following_error(base,motion)
                    gap = reset = 0
                    if extra:
                        gap, reset = sequence_gap(previous, extra)
                        previous = extra
                        gaps += gap
                        resets += reset
                    received += 1
                    if log:
                        log.writerow((host_ns, *base, *(extra or ("",) * len(EXTRA_FIELDS)),
                                      *(motion or ("",)*len(MOTION_FIELDS)), following,
                                      stats["crc_errors"], stats["discarded_bytes"],
                                      gap if extra else "", reset if extra else ""))
                    now = time.monotonic()
                    if not args.quiet and now - last_print >= 1.0:
                        diag = dict(zip(EXTRA_FIELDS, extra))
                        print(f"phase={base[0]} error={base[1]} mode={base[2]} cycle={base[8]} "
                              f"arm_build={base[-1] >> 7} heartbeat=0x{base[-1] & 63:02x} "
                              f"rx={received} gaps={gaps} mcu_skip={diag.get('telemetry_skipped', '-')} "
                              f"queue_drop={diag.get('tx_queue_drop', '-')} "
                              f"crc={stats['crc_errors']}")
                        last_print = now
                if output and time.monotonic() - last_flush >= 1.0:
                    output.flush()
                    last_flush = time.monotonic()
        except KeyboardInterrupt:
            pass
        print(f"received={received} sequence_gaps={gaps} discontinuities={resets} "
              f"crc_errors={stats['crc_errors']} discarded_bytes={stats['discarded_bytes']}")
        if commission and (not commission.finished or commission.error):
            raise SystemExit(1)


if __name__ == "__main__":
    main()
