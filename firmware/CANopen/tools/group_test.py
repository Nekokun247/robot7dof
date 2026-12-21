"""T09 read-only scan, optional T10 disabled or T11 isolated six-drive bench."""
import argparse
import json
import struct
import time
import shadow_test
from pathlib import Path
from hold_test import decode_status, TRACE_RECORD, TRACE_FIELDS, TRACE_KINDS
from commission import DIAG, DIAG_FIELDS
from monitor import packet, frames, decode, BASE_FIELDS, EXTRA_FIELDS, sequence_gap

HEADER = struct.Struct("<4B4H")
AXIS = struct.Struct("<HHiI")
class RpcRejected(ValueError):
    """CRC-valid matched response with nonzero MCU result."""


HOST_VERSION = "0.5.0"
STARTUP_FRAMES = 100       # 1 s of consecutive 100 Hz telemetry
STARTUP_TIMEOUT_S = 5
UART_ERRORS = ("crc_errors", "discarded_bytes", "gaps", "resets")
MCU_ERRORS = ("error", "phase", "can_rx_lost", "bus_error", "can_tx_errors",
              "missed_ticks", "sync_event_lost", "control_deadline_misses",
              "telemetry_skipped", "tx_queue_drop", "dma_tx_timeouts",
              "dma_tx_start_errors", "uart_hal_errors", "tx_failed_frames")


def uart_stats():
    return dict(crc_errors=0, discarded_bytes=0, gaps=0, resets=0, samples=0)


def telemetry(msg, probing=False, observe_local=False):
    if observe_local and len(msg)==86:
        return dict(telemetry_seq=msg[1], mcu_tick_ms=struct.unpack_from("<I",msg,2)[0],
                    robotlink=True)
    t = dict(zip(BASE_FIELDS + EXTRA_FIELDS, decode(msg[2:])))
    if "telemetry_seq" not in t or msg[1] != (t["telemetry_seq"] & 255):
        raise ValueError("Invalid extended telemetry sequence")
    if not observe_local and ((not probing and t["sync_events"]) or any(t[k] for k in MCU_ERRORS)):
        raise ValueError("MCU counters or state failed")
    return t


def sample(t, previous, stats):
    current = (t["telemetry_seq"], t["mcu_tick_ms"])
    if t.get("robotlink") and previous is not None:
        delta=(current[0]-previous[0]) & 255
        current=(previous[0]+delta,current[1])
    gaps, resets = sequence_gap(previous, current)
    # A duplicate MCU tick is not a fresh sample even if the sequence advances.
    if previous is not None and current[1] == previous[1]:
        resets += 1
    stats["gaps"] += gaps
    stats["resets"] += resets
    stats["samples"] += 1
    return current


def synchronize(link, buf, log, observe_local=False):
    """Acquire framing passively; qualify the same stream before sending any RPC.

    Only bytes before the first valid telemetry frame are treated as unaligned.
    Errors after that boundary fail immediately, including errors in the same read.
    No buffer flush, retry or reset of the telemetry sequence at the handoff.
    """
    startup = log["uart_startup"] = dict(uart_stats(), qualified=False,
                                        required_frames=STARTUP_FRAMES, ignored_frames=0)
    previous = None
    baseline = None
    deadline = time.monotonic() + STARTUP_TIMEOUT_S

    def check_framing():
        if baseline is not None and (startup["crc_errors"], startup["discarded_bytes"]) != baseline:
            raise ValueError("UART framing failed after initial alignment")

    while time.monotonic() < deadline:
        buf.extend(link.read(512))
        for msg in frames(buf, startup):
            check_framing()
            if msg[0] != 0xc0:
                if previous is not None:
                    raise ValueError("Unexpected UART response during passive qualification")
                startup["ignored_frames"] += 1
                continue
            t = telemetry(msg, observe_local=observe_local)
            log["last_telemetry"] = t
            if previous is None:
                baseline = (startup["crc_errors"], startup["discarded_bytes"])
                startup["first_seq"] = t["telemetry_seq"]
                startup["first_tick_ms"] = t["mcu_tick_ms"]
                startup["alignment_crc_errors"], startup["alignment_discarded_bytes"] = baseline
            previous = sample(t, previous, startup)
            startup["last_seq"], startup["last_tick_ms"] = previous
            if startup["gaps"] or startup["resets"]:
                raise ValueError("UART sequence failed during qualification")
        # frames() may discard trailing corrupt bytes without yielding a frame.
        check_framing()
        if startup["samples"] >= STARTUP_FRAMES:
            startup["qualified"] = True
            print(f"UART ready: {startup['samples']} consecutive frames, "
                  f"initial CRC={startup['crc_errors']} discarded={startup['discarded_bytes']}", flush=True)
            return previous
    raise TimeoutError("UART qualification timed out before 100 consecutive frames")


def uart_integrity(stats):
    return any(stats[k] for k in UART_ERRORS)


def mcu_uart(rpc, log, key):
    d = log[key] = dict(zip(DIAG_FIELDS, DIAG.unpack(rpc(7))))
    if any(d[k] for k in DIAG_FIELDS[:-1]):
        raise ValueError("MCU UART diagnostic errors")
    return d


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


def probe_passed(r, cycles=1000):
    return (r["state"] == 6 and not r["error"] and r["restored"] == 1
            and r["rx1"] == r["rx2"] == r["heartbeat"] == 63
            and r["cycles"] == r["paired"] == r["events"] == cycles
            and r["rpdo"] == 6*cycles and r["periods"] == cycles-1
            and 9900 <= r["min_us"] <= r["max_us"] <= 10100
            and 500 <= r["min_gap_us"] < r["max_span_us"] <= 2300
            and 0 < r["max_feedback_us"] < 7800 and r["max_late_us"] <= 50
            and r["pairs"] == [min(cycles,65535)]*6 and all(sw & 0x4f == 0x40 for sw in r["statuswords"]))


DRIVE = struct.Struct("<8B2H18I2B")


def decode_drive(payload):
    if len(payload)==35:
        build,stage,mask,homed,phase,node,disabled,finished,held,*rest=struct.unpack("<8BH6iB",payload)
        if (build!=3 or mask>63 or homed & ~mask or phase>12 or not 1<=node<=6
                or disabled>63 or finished>1 or rest[6]>1):
            raise ValueError("Invalid HOME status")
        return dict(build=build,stage=stage,mask=mask,homed=homed,phase=phase,node=node,
                    disabled=disabled,finished=finished,held=held,zero_raw=rest[:6],valid=rest[6])
    v = DRIVE.unpack(payload)
    d = dict(zip("build stage node step disabled ack finished fault_stage held moved".split(), v))
    d["axes"] = [dict(zip(("tracking", "hold", "drift"), v[i:i+3])) for i in range(10, 28, 3)]
    d["stop"], d["control"] = v[-2:]
    return d


def drive_passed(d, bench, stop_test, cycles, persistent_home=False):
    if bench==3:
        return (d["build"]==3 and d["valid"]==1 and d["mask"]==d["homed"]!=0
                and d["phase"]==9 and d["finished"]==1 and d["disabled"]==63
                and (d["held"]>0 if persistent_home else d["held"]==300 and cycles>1000)
                and d["stage"]==25)
    if (d["stage"] != 25 or d["build"] != bench or d["disabled"] != 63 or d["finished"] != 1
            or d["fault_stage"] or d["control"] or d["stop"] != int(stop_test)
            or any(a["tracking"] > 64 or a["hold"] > 16 or a["drift"] > 16 for a in d["axes"])):
        return False
    if stop_test:
        if bench != 2 or d["held"] != 300 or not 300 <= d["moved"] < 612:
            return False
    elif (d["held"], d["moved"]) != ((300, 0) if bench == 1 else (500, 1324)):
        return False
    # 10 disabled + six transitions of 1..10 ticks + 50 post-release.
    overhead = cycles - d["held"] - d["moved"] - (121 if stop_test else 0)
    return 66 <= overhead <= 120


def read_probe_trace(rpc):
    """Read frozen T13 trace only after terminal; never renew the lease."""
    records = []
    total = None
    for page in range(12):
        data = rpc(0x3e, bytes([page]))
        if len(data) < 4:
            raise ValueError("Short T13 trace header")
        version, count, index, n = data[:4]
        if (version != 1 or not 1 <= count <= 48 or index != page
                or (total is not None and total != count)
                or n != min(4, count-4*page) or not 1 <= n <= 4
                or len(data) != 4 + n*TRACE_RECORD.size):
            raise ValueError("Invalid T13 trace page")
        total = count
        for offset in range(4, len(data), TRACE_RECORD.size):
            rec = dict(zip(TRACE_FIELDS, TRACE_RECORD.unpack_from(data, offset)))
            if not 1 <= rec["kind"] <= 6:
                raise ValueError("Invalid T13 trace event")
            rec["event"] = TRACE_KINDS[rec["kind"]]
            records.append(rec)
        if len(records) == total:
            break
    if len(records) != total or records[-1]["event"] != "TERMINAL":
        raise ValueError("Incomplete T13 trace")
    fault = next((r for r in records if r["event"] == "FAULT"), None)
    if fault:
        fault["failed_state"] = fault["aux"] >> 8
        fault["failed_phase"] = fault["aux"] & 255
    # Compare timer-domain request spacing separately from CAN SOF spacing.
    # can_now at REQUEST precedes HAL queueing; not a hardware TX-request stamp.
    requests = {r["cycle"]: r for r in records if r["event"] == "REQUEST" and r["can_id"] == 0x80}
    arms = {r["cycle"]: r for r in records if r["event"] == "ARM" and r["can_id"] == 0x80}
    syncs = []
    prev = None
    for r in records:
        if r["event"] != "TX_EVENT" or r["can_id"] != 0x80:
            continue
        q = requests.get(r["cycle"])
        arm = arms.get(r["cycle"])
        info = {"cycle": r["cycle"], "sof_stamp": r["stamp"]}
        if q and ((r["tim2_us"]-q["tim2_us"]) & 0xffffffff) < 120000:
            info["request_to_sof_us"] = ((r["stamp"]-q["can_now"]) & 0xffff)*2
            info["request_to_event_us"] = (r["tim2_us"]-q["tim2_us"]) & 0xffffffff
            if arm:
                info["request_late_us"] = (q["tim2_us"]-arm["aux"]) & 0xffffffff
        if prev and r["cycle"] == prev["cycle"]+1:
            info["sof_period_us"] = ((r["stamp"]-prev["stamp"]) & 0xffff)*2
            pq = requests.get(prev["cycle"])
            if q and pq:
                info["request_period_us"] = (q["tim2_us"]-pq["tim2_us"]) & 0xffffffff
        syncs.append(info)
        prev = r
    return {"records": records, "fault": fault, "fault_period_us": records[-1]["aux"],
            "syncs": syncs}


def live_probe(rpc, log, bench=0, stop_test=False, shadow=False, model=False, wire=False,
               characterize=False, home_stop=None):
    persistent_home = bench == 3 and log.get("version") in ("0.4.8", "0.4.9", "0.4.10", "0.4.11", "0.4.12", "0.4.13", "0.4.14", "0.5.0")
    closing_home = False
    home_reached = False
    name = "T22" if characterize==2 else "T20C" if characterize else "T20" if wire else "T13" if model else "T12" if shadow else ("T10", "T11A", "T11B", "HOME")[bench]
    if bench==3 and home_stop is not None and home_stop():
        raise KeyboardInterrupt
    rpc(0x38, name.encode("ascii") + (bytes([log["initial_drive"]["mask"]]) if bench==3 else b""))
    end = time.monotonic() + (510 if bench==3 else 40 if bench else 23)
    last = None
    warned = sent = ended = False
    shadow_failure = None
    while (persistent_home and home_reached and not closing_home and not warned) or time.monotonic() < end:
        time.sleep(.02 if shadow else .05)
        r = log["probe"] = decode_probe(rpc(0x39))
        if bench and r["error"] and not warned:
            print("FAULT: use independent cutoff immediately. Reading diagnostics only.", flush=True)
            warned = True
            if persistent_home:
                end = time.monotonic()+8
        if shadow and r["state"] not in (6, 7) and shadow_failure is None:
            try:
                ended = shadow_test.service(rpc, log, r, ended)
            except (shadow_test.ShadowFault, RpcRejected) as exc:
                shadow_failure = str(exc)
                log["first_shadow_failure"] = {"reason": shadow_failure, "probe": r,
                                               "shadow": log.get("shadow")}
                print(f"{name} fault; no further points. Awaiting PRE-OP diagnostics.", flush=True)
                # If only the host detects invalid semantic data, actively abort.
                # For an already-aborted shadow/transport, let firmware restore.
                if not r["error"] and log.get("shadow", {}).get("state") != 5:
                    try:
                        rpc(0x12)
                    except RpcRejected as stop_exc:
                        # A rejected STOP can mean restoration already began.
                        # Do not renew any potentially live lease for >500 ms.
                        log["abort_error"] = str(stop_exc)
                        expires = time.monotonic() + .55
                        while time.monotonic() < expires:
                            # Drain telemetry with read-only shadow RPC; 0x3c
                            # does not renew the 500 ms transport lease.
                            time.sleep(.05)
                            log["shadow"] = shadow_test.decode(rpc(0x3c))
                    except (ValueError, TimeoutError, OSError) as stop_exc:
                        log["abort_error"] = str(stop_exc)
                        # No more polls that might extend the lease on unknown state.
                        raise

        stage = 0
        if bench:
            d = log["drive"] = decode_drive(rpc(0x3b))
            if bench==3:
                if d["build"]!=3 or d["mask"]!=log["initial_drive"]["mask"] or not d["valid"]:
                    raise ValueError("HOME profile changed")
                stage=(d["stage"],d["node"],d["phase"])
                if not persistent_home and home_stop is not None and home_stop():
                    rpc(0x12)
                    raise KeyboardInterrupt
                if persistent_home and r["state"]==3 and not r["error"]:
                    if d["phase"]==9 and d["homed"]==d["mask"] and not home_reached:
                        home_reached = True
                        print("HOME COMPLETE. Holding zero. Ctrl+C requests motor disable.", flush=True)
                    if not closing_home and home_stop is not None and home_stop():
                        closing_home = True
                        end = time.monotonic()+8
                        log["stop_reply"] = decode_drive(rpc(0x12))
            else:
                stage = d["stage"]
            if stop_test and not sent and not warned and r["state"] == 3 and d["moved"] >= 300:
                sent = True
                log["stop_reply"] = decode_drive(rpc(0x12))
                if not log["stop_reply"]["stop"]:
                    raise ValueError("STOP not acknowledged")
        progress = (r["state"], stage, r["cycles"]//(1000 if home_reached else 100))
        if progress != last:
            print(f"{name} state={r['state']} stage={stage} paired={r['paired']} error={r['error']}")
            last = progress
        if r["state"] in (6, 7):
            status_error = None
            try:
                final = log["after_probe"] = decode_status(rpc(8))
            except (ValueError, TimeoutError, OSError, struct.error) as exc:
                if not (shadow or wire):
                    raise
                status_error = str(exc)
                final = {}
            if wire:
                if characterize==2:
                    log["failure_domain"] = ("raw_observation_envelope" if r["error"]==13 else
                        "transport_or_interlock" if r["error"] else None)
                from home_wire import read_fault, read_wire
                errors = [f"after_probe: {status_error}"] if status_error else []
                if log["version"] in ("0.4.2", "0.4.3", "0.4.4", "0.4.5", "0.4.6", "0.4.7", "0.4.8"):
                    try:
                        read_fault(rpc, log)
                    except (ValueError, OSError, struct.error) as exc:
                        errors.append(f"fault page: {exc}")
                if log["version"] in ("0.4.3", "0.4.4", "0.4.5", "0.4.6", "0.4.7", "0.4.8"):
                    from home_wire import read_feedback, read_runtime
                    for label, reader in (("feedback", lambda: read_feedback(rpc,log,characterize)),
                                          ("runtime_after", lambda: read_runtime(rpc,log,terminal=True))):
                        try:
                            reader()
                        except (ValueError, OSError, struct.error, KeyError) as exc:
                            errors.append(f"{label}: {exc}")
                if characterize==2:
                    from feedback_window import read_window
                    try:
                        read_window(rpc,log)
                    except (ValueError, OSError, struct.error, KeyError) as exc:
                        errors.append(f"window: {exc}")
                try:
                    read_wire(rpc, log, final)
                except (ValueError, OSError, struct.error, KeyError) as exc:
                    errors.append(str(exc))
                if errors:
                    log["terminal_errors"] = errors
                    raise ValueError(name + ": " + "; ".join(errors))
            cycles = r["cycles"] if bench else 1000
            if shadow:
                errors = [f"after_probe: {status_error}"] if status_error else []
                # All reads attempted after terminal, even when a prior criterion failed.
                for key, cmd, decoder in (
                        ("shadow", 0x3c, shadow_test.decode),
                        *((("model", 0x3d, shadow_test.model_decode),) if model else ())):
                    try:
                        log[key] = decoder(rpc(cmd))
                    except (ValueError, TimeoutError, OSError, struct.error) as exc:
                        errors.append(f"{key}: {exc}")
                if model and log.get("version") in ("0.3.4a", "0.3.5", "0.3.6", "0.3.6a", "0.3.7", "0.3.8", "0.3.9", "0.4.0", "0.4.1", "0.4.2", "0.4.3", "0.4.4", "0.4.5", "0.4.6", "0.4.7", "0.4.8"):
                    try:
                        log["probe_trace"] = read_probe_trace(rpc)
                        fault = log["probe_trace"]["fault"]
                        if (fault and (fault["detail"] != r["error"] or fault["can_id"] != r["fault_id"]
                                       or fault["failed_state"] != r["failed_state"])):
                            errors.append("T13 frozen trace disagrees with first probe fault")
                        if r["state"] == 6 and log["probe_trace"]["records"][-1]["detail"]:
                            errors.append("T13 success report disagrees with frozen trace")
                    except (ValueError, TimeoutError, OSError, struct.error) as exc:
                        errors.append(f"probe_trace: {exc}")
                if shadow_failure:
                    errors.append(shadow_failure)
                if not ended or "shadow" not in log or not shadow_test.passed(log["shadow"]):
                    errors.append(f"{name} shadow terminal criteria failed")
                if model and ("model" not in log or not shadow_test.model_passed(log["model"])):
                    errors.append("T13 reference model criteria failed")
                if errors or not probe_passed(r, cycles):
                    # Preserve final status and raw diagnostics despite failed gates.
                    try:
                        mcu_uart(rpc, log, "mcu_uart_after")
                    except (ValueError, TimeoutError, OSError, struct.error) as exc:
                        errors.append(f"mcu_uart_after: {exc}")
                    log["terminal_errors"] = errors
                    raise ValueError(f"{name} FAIL: probe_error={r['error']} fault_id=0x{r['fault_id']:03x}; "
                                     + "; ".join(errors))
            if (not probe_passed(r, cycles) or final["preop"] != 63 or final["bus_fault"]
                    or final["live"] != 63
                    or (bench and (not final["permit"] or sent != stop_test
                                   or not drive_passed(d, bench, stop_test, cycles, persistent_home)))
                    or (persistent_home and not closing_home)
                    or uart_integrity(log["uart"])
                    or log["uart"]["samples"] - log["t09_uart_samples"] < cycles
                    or log["last_telemetry"]["sync_events"] != cycles):
                raise ValueError(f"{name} failed, PRE-OP confirmed mask={final['preop']:#04x}")
            return
    raise TimeoutError(f"{name} timeout, PRE-OP unconfirmed")


def run(link, log, probe=False, bench=0, stop_test=False, shadow=False, model=False, audit=False, coordinate=False, direction=False, joints=None, preflight=False, transport=False, home_shadow=False, wire=False, characterize=False, feedback=False, readiness=False, home_mask=None, home_stop=None, local_status=False):
    if readiness:
        if any((probe, bench, stop_test, shadow, model, audit, coordinate, direction, preflight, transport, home_shadow, wire, characterize, feedback)):
            raise ValueError("T23 requires exclusive locked inventory")
        log.update(motion_authorized=False, homing_ready=False, standstill_qualified=False)
    if feedback:
        if any((probe, bench, stop_test, shadow, model, audit, coordinate, direction, preflight, transport, home_shadow, wire, characterize)):
            raise ValueError("T21 requires exclusive feedback build")
        log.update(characterization_only=True, standstill_qualified=False, motion_authorized=False, homing_ready=False, acquisition_complete=False)
    if characterize not in (0,1,2):
        raise ValueError("Unknown feedback mode")
    if characterize and not wire:
        raise ValueError("T20C requires disabled wire probe")
    if wire:
        if not probe or bench or shadow or audit or model or transport or stop_test:
            raise ValueError("T20 requires exclusive disabled probe")
        log.update(motion_authorized=False, homing_ready=False)
        if characterize:
            log.update(characterization_only=True, standstill_qualified=False,
                       transport_completed=False)
    if home_shadow and not transport:
        raise ValueError("T19 requires transport inventory")
    if transport and (preflight or not audit or direction or coordinate):
        raise ValueError("T18 requires exclusive audit mode")
    if preflight and (not audit or direction or coordinate):
        raise ValueError("T16 requires exclusive audit mode")
    if (direction and coordinate) or ((coordinate or direction) and not audit):
        raise ValueError("T15 requires home audit mode")
    if (audit and (probe or bench or stop_test or shadow or model)) or bench not in (0, 1, 2, 3) or (probe and bench) or (stop_test and bench != 2) or (shadow and not probe) or (model and not shadow):
        raise ValueError("Incompatible test options")
    buf = bytearray()
    log["host_version"] = HOST_VERSION
    stats = log["uart"] = uart_stats()
    probing = False
    seq = 0
    previous = synchronize(link, buf, log, observe_local=local_status)
    rpc_count = tx_bytes = 0

    def rpc(cmd, data=b""):
        nonlocal seq, previous, rpc_count, tx_bytes
        seq = (seq + 1) & 255
        wire = packet(cmd, seq, data)
        if link.write(wire) != len(wire):
            raise IOError("Short UART write")
        rpc_count += 1
        tx_bytes += len(wire)
        log["last_rpc"] = dict(command=cmd, seq=seq, count=rpc_count, tx_bytes=tx_bytes)
        end = time.monotonic() + 1

        def check_integrity():
            if stats["crc_errors"]:
                log.setdefault("first_crc", dict(command=cmd, samples=stats["samples"],
                                                 phase="probe" if probing else "preflight"))
            if uart_integrity(stats):
                raise ValueError("UART integrity failed after qualification")

        while time.monotonic() < end:
            buf.extend(link.read(512))
            response = None
            for msg in frames(buf, stats):
                check_integrity()
                if msg[0] == 0xc0:
                    t = telemetry(msg, probing, observe_local=local_status)
                    previous = sample(t, previous, stats)
                    log["last_telemetry"] = t
                    check_integrity()
                elif msg[:2] == bytes([cmd | 128, seq]):
                    if response is not None:
                        log["unexpected_response"] = dict(expected_cmd=cmd | 128, expected_seq=seq,
                                                          received_hex=msg.hex())
                        raise ValueError("Duplicate UART response")
                    if len(msg) < 3:
                        raise ValueError(f"Short response for command {cmd}")
                    if msg[2]:
                        raise RpcRejected(f"Rejected command {cmd}: {msg.hex()}")
                    response = msg[3:]
                else:
                    log["unexpected_response"] = dict(expected_cmd=cmd | 128, expected_seq=seq,
                                                      received_hex=msg.hex())
                    raise ValueError("Unexpected UART response")
            check_integrity()
            if response is not None:
                return response
        raise TimeoutError(f"UART timeout on {cmd}")

    version = rpc(4)
    log["version"] = version.decode("ascii")
    if local_status:
        if version not in (b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
            raise ValueError("Local status requires firmware 0.4.9–0.5.0")
        data=rpc(0x3b)
        expected_size=75 if version in (b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0") else 41
        if len(data)!=expected_size or data[0]!=4:
            raise ValueError("Requires CO_LOCAL_HOME build")
        _,stage,mask,homed,phase,node,disabled,finished,held,*rest=struct.unpack("<8BH6i7B",data[:41])
        enabled,flags,servo,group_state,group_error,park_error=rest[-6:]
        report=decode_probe(rpc(0x39))
        group=unpack(rpc(14))
        log["local"] = dict(stage=stage, phase=phase, node=node, enabled=enabled,
                            zero_raw=rest[:6],
                            homed=homed, start=bool(flags&1), parking=bool(flags&2),
                            parked=bool(flags&4), servo_lock_ack=servo,
                            group_state=group_state, group_error=group_error, park_error=park_error,
                            error=report["error"], can_id=report["fault_id"],
                            statuswords=report["statuswords"],
                            group=group, probe_state=report["state"],
                            probe_failed_state=report["failed_state"])
        if expected_size==75:
            fields=("home_config_mask config_node config_index config_sub config_value "
                    "home_error home_fault_axis home_fault_phase home_fault_sw home_fault_age "
                    "home_fault_actual home_fault_target home_fault_previous "
                    "servo_online j7_pwm gripper_pwm servo_lock_sent").split()
            log["local"].update(zip(fields,struct.unpack("<BBHBIBBBHHiiiBHHB",data[41:])))
        print(json.dumps(log["local"], indent=2))
        return
    if bench==3 and (version not in (b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0") or type(home_mask)!=int or not 1<=home_mask<=63):
        raise ValueError("HOME requires firmware 0.4.7 or 0.4.8 and the configured axis mask")
    if readiness and version not in (b"0.4.6",b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T23 requires firmware 0.4.6 or 0.4.7")
    if feedback and version not in (b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T21 requires firmware 0.4.4 or 0.4.5 or 0.4.6 or 0.4.7")
    if characterize==2 and version not in (b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T22 requires firmware 0.4.5 or 0.4.6 or 0.4.7")
    if characterize and version not in (b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T20C requires firmware 0.4.3 or 0.4.4 or 0.4.5 or 0.4.6 or 0.4.7")
    if wire and version not in (b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T20 requires firmware 0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if home_shadow and version not in (b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T19 requires firmware 0.4.0 or 0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if transport and version not in (b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T18 requires firmware 0.3.9 or 0.4.0 or 0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if preflight and version not in (b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T16 requires firmware 0.3.7/0.3.8/0.3.9/0.4.0/0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if direction and version not in (b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T15A requires firmware 0.3.6a or 0.3.7/0.3.8/0.3.9/0.4.0/0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if coordinate and version not in (b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T15 requires firmware 0.3.6 or 0.3.6a/0.3.7/0.3.8/0.3.9/0.4.0/0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if audit and version not in (b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T14 requires firmware 0.3.5 or 0.3.6/0.3.6a/0.3.7/0.3.8/0.3.9/0.4.0/0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
    if model and version not in (b"0.3.4", b"0.3.4a", b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T13 requires firmware 0.3.4 or newer compatible build")
    if shadow and version not in (b"0.3.3", b"0.3.4", b"0.3.4a", b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
        raise ValueError("T12 requires firmware 0.3.3")
    if (version not in (b"0.3.0", b"0.3.1", b"0.3.2", b"0.3.2b", b"0.3.3", b"0.3.4", b"0.3.4a", b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0") or (probe and version == b"0.3.0")
            or (bench and version not in (b"0.3.2", b"0.3.2b", b"0.3.3", b"0.3.4", b"0.3.4a", b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"))):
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
    if readiness and status["permit"]:
        raise ValueError("Release START for T23")
    if bench:
        build = log["initial_drive"] = decode_drive(rpc(0x3b))
        if build["build"] != bench or build["stage"] or status["permit"]:
            raise ValueError("Check T11 build and release START before launching")
        if bench==3 and (not build["valid"] or build["mask"]!=home_mask or build["homed"]):
            raise ValueError("HOME locked or axis mask mismatch")
    mcu_uart(rpc, log, "mcu_uart_before")
    if readiness or (wire and version in (b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0")):
        from home_wire import read_profiles
        read_profiles(rpc, log)
    if feedback:
        if status["permit"]:
            raise ValueError("Release START for T21")
        from feedback_audit import run_feedback
        try:
            run_feedback(rpc,log,decode_status)
        except (ValueError, TimeoutError, OSError, struct.error):
            if log.get("feedback_audit",{}).get("state") in (2,3):
                try:
                    mcu_uart(rpc,log,"mcu_uart_after")
                except (ValueError, TimeoutError, OSError, struct.error) as exc:
                    log["feedback_uart_diag_error"]=str(exc)
            raise
        mcu_uart(rpc,log,"mcu_uart_after")
        log["acquisition_complete"]=True
        return
    if audit:
        if status["permit"]:
            raise ValueError("Release START for read-only audit")
        from home_audit import run_inventory
        try:
            if preflight or transport:
                from home_preflight import run_preflight
                run_preflight(rpc, log, decode_status, transport=transport)
                if home_shadow:
                    from home_shadow import verify_shadow
                    verify_shadow(rpc, log, decode_status)
            elif direction:
                from direction_audit import run_direction
                run_direction(rpc,log,decode_status,joints if joints is not None else list(range(1,7)))
            elif coordinate:
                from coordinate_audit import run_coordinate
                run_coordinate(rpc,log,decode_status)
            else:
                run_inventory(rpc,log,decode_status)
        except (ValueError, TimeoutError, OSError, struct.error) as exc:
            log["home_failure"] = str(exc)
            # If the terminal report is available, read diagnostics without
            # starting/retrying inventory. Preserve original failure.
            if log.get("home_audit",{}).get("state") in (2,3):
                try:
                    mcu_uart(rpc,log,"mcu_uart_after")
                except (ValueError, TimeoutError, OSError, struct.error) as diag_exc:
                    log["home_uart_diag_error"] = str(diag_exc)
            raise
        mcu_uart(rpc,log,"mcu_uart_after")
        return
    if shadow:
        if status["permit"]:
            raise ValueError("Release START for T12")
        if model:
            initial_model = log["model_initial"] = shadow_test.model_decode(rpc(0x3d))
            if initial_model["synthetic"] != 1 or initial_model["state"] or initial_model["ticks"]:
                raise ValueError("Requires fresh T13 model build")
        shadow_test.prepare(rpc, log)
    rpc(13, b"T09")
    if bench==3:
        if version in (b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
            print("HOME: keep START engaged. Selected axes home, offset and hold zero.", flush=True)
        else:
            print("HOME: hold START through DONE. Selected axes will enable, home, offset, hold and disable.", flush=True)
    elif bench:
        print("Hold START now through DONE. All six drives will enable after T09.", flush=True)
    deadline = time.monotonic() + 25
    last = None
    while time.monotonic() < deadline:
        if bench==3 and home_stop is not None and home_stop():
            raise KeyboardInterrupt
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
                or stats["samples"] < 1200 or uart_integrity(stats)):
            raise ValueError("Final scan, heartbeat or telemetry failed")
        if (bench or wire) and any(a["peak_drift"] > 4 for a in r["axes"]):
            raise ValueError("Preflight position drift exceeded 4 counts")
        if bench and not final["permit"]:
            raise ValueError("START not held during preflight")
        if version in (b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0") and wire:
            from home_wire import read_runtime
            read_runtime(rpc, log)
        if readiness:
            if final["permit"] or final["motion_enabled"] or final["live"]!=63 or not final["tx_idle"] or final["error"]:
                raise ValueError("T23 terminal interlock failed")
            from home_wire import read_runtime
            from readiness import read_readiness
            read_runtime(rpc, log, require_fresh=False)
            read_readiness(rpc, log)
        if probe or bench:
            log["t09_uart_samples"] = stats["samples"]
            probing = True
            try:
                live_probe(rpc, log, bench, stop_test, shadow, model, wire, characterize, home_stop)
            except (ValueError, OSError, struct.error):
                if wire and log.get("probe", {}).get("state") in (6, 7):
                    try:
                        mcu_uart(rpc, log, "mcu_uart_after")
                    except (ValueError, OSError, struct.error) as exc:
                        log.setdefault("terminal_errors", []).append(f"mcu_uart_after: {exc}")
                raise
        if characterize==2 and version in (b"0.4.6",b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
            from readiness import read_readiness
            read_readiness(rpc, log, history=log["feedback_qualification"])
        mcu_uart(rpc, log, "mcu_uart_after")
        if characterize:
            log["transport_completed"]=True
            if characterize==2:
                q=log["feedback_qualification"]
                q["raw_quiet_candidate"]=q["trace_complete"] and q["window_met_at_last_epoch"]
        return
    raise TimeoutError("Group test timeout")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--local-status", action="store_true", help="Read-only snapshot of local HOME firmware")
    mode.add_argument("--home-mask", type=lambda v:int(v,0), help="Commissioned HOME build only, J1 bit 0 to J6 bit 5")
    mode.add_argument("--t11-hold", action="store_true", help="Enable all six unloaded drives and hold")
    mode.add_argument("--t11-move", action="store_true", help="Move all six unloaded drives -256 counts and return")
    parser.add_argument("--confirm-isolated-bench", action="store_true")
    parser.add_argument("--stop-test", action="store_true", help="Interrupt T11B outbound ramp")
    mode.add_argument("--t23-readiness", action="store_true", help="Locked T09 + read-only commissioning evidence; no homing")
    mode.add_argument("--t22-qualify", action="store_true", help="Disabled PDO raw feedback window; never qualifies motion")
    mode.add_argument("--t21-feedback", action="store_true", help="Exclusive PRE-OP read-only raw feedback acquisition")
    mode.add_argument("--t20-characterize", action="store_true", help="Disabled T20C raw feedback observation, no motion qualification")
    mode.add_argument("--t20-home-wire", action="store_true", help="Disabled NMT/PDO/SYNC with timestamped SDO uploads")
    mode.add_argument("--t10-disabled", action="store_true",
                        help="After T09, start targeted NMT and PDO/SYNC with disabled drives")
    mode.add_argument("--t12-shadow", action="store_true", help="T12 disabled PDO + shadow trajectory (no actuation)")
    mode.add_argument("--t19-home-shadow", action="store_true", help="Locked MCU simulation using live read-only inventory")
    mode.add_argument("--t18-transport", action="store_true", help="Read-only controlword and PP profile inventory")
    mode.add_argument("--t16-preflight", action="store_true", help="Read-only installed homing and coordinate checks")
    mode.add_argument("--t15a-direction", action="store_true", help="Guided stationary direction verification; no angle measurement")
    parser.add_argument("--joints", nargs="+", type=int, choices=range(1,7), help="T15A only: test selected joints (default all six)")
    mode.add_argument("--t15-coordinate", action="store_true", help="Two read-only stationary coordinate snapshots without reboot")
    mode.add_argument("--t14-home-audit", action="store_true", help="T14 read-only homing and coordinate inventory")
    mode.add_argument("--t13-model", action="store_true", help="T13 disabled PDO + synthetic CSP reference (no actuation)")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.joints is not None and (not args.t15a_direction or len(set(args.joints))!=len(args.joints)):
        parser.error("--joints requires T15A and unique joint numbers")
    bench = int(args.t11_hold) + 2*int(args.t11_move)
    if args.home_mask is not None:
        if not 1<=args.home_mask<=63:
            parser.error("Invalid HOME mask")
        bench=3
    if bench and not args.confirm_isolated_bench:
        parser.error("Requires --confirm-isolated-bench: isolated test setup and independent cutoff")
    if args.stop_test and bench != 2:
        parser.error("--stop-test requires --t11-move")
    if args.local_status:
        import serial
        with serial.Serial(args.port,460800,timeout=.02,write_timeout=.15) as link:
            run(link, {}, local_status=True)
        return 0
    test = "T23" if args.t23_readiness else "T22" if args.t22_qualify else "T21" if args.t21_feedback else "T20C" if args.t20_characterize else "T20" if args.t20_home_wire else "T19" if args.t19_home_shadow else "T18" if args.t18_transport else "T16" if args.t16_preflight else "T15A" if args.t15a_direction else "T15" if args.t15_coordinate else "T14" if args.t14_home_audit else "T13" if args.t13_model else "T12" if args.t12_shadow else ("T10" if args.t10_disabled else "T09", "T11A", "T11B", "HOME")[bench]
    prefix = {"HOME":"capture_home","T09": "capture_group", "T10": "capture_pdo",
              "T11A": "capture_t11a", "T11B": "capture_t11b", "T12": "capture_t12", "T13": "capture_t13", "T14": "capture_t14", "T15": "capture_t15", "T15A": "capture_t15a", "T16": "capture_t16", "T18": "capture_t18", "T19": "capture_t19", "T20": "capture_t20", "T20C": "capture_t20c", "T21": "capture_t21", "T22": "capture_t22", "T23": "capture_t23"}[test]
    if not args.output:
        args.output = Path(time.strftime(prefix+"_v0411_%Y%m%d_%H%M%S.json"))
    log = {"result": "FAIL", "stop_test": args.stop_test, "test": test}
    with args.output.open("x", encoding="utf-8") as fp:
        stop_requested = False
        old_sigint = None

        def request_home_stop(_signum, _frame):
            nonlocal stop_requested
            stop_requested = True

        try:
            if bench==3:
                import signal
                old_sigint = signal.signal(signal.SIGINT, request_home_stop)
            import serial
            with serial.Serial(args.port, 460800, timeout=.02, write_timeout=.15) as link:
                run(link, log, wire=args.t22_qualify or args.t20_home_wire or args.t20_characterize, characterize=2 if args.t22_qualify else args.t20_characterize, probe=args.t22_qualify or args.t20_characterize or args.t20_home_wire or args.t10_disabled or args.t12_shadow or args.t13_model,
                    bench=bench, stop_test=args.stop_test, shadow=args.t12_shadow or args.t13_model,
                    model=args.t13_model, audit=test in ("T14", "T15", "T15A", "T16", "T18", "T19"),
                    coordinate=args.t15_coordinate, direction=args.t15a_direction, joints=args.joints,
                    preflight=args.t16_preflight, transport=args.t18_transport or args.t19_home_shadow,
                    home_shadow=args.t19_home_shadow, feedback=args.t21_feedback, readiness=args.t23_readiness, home_mask=args.home_mask,
                    home_stop=lambda: stop_requested)
            log["result"] = "PASS"
        except (Exception, KeyboardInterrupt) as exc:
            if bench:
                print("Use independent cutoff. Do not assume torque is off.", flush=True)
            log["reason"] = str(exc) or type(exc).__name__
            print(log["reason"])
        finally:
            if old_sigint is not None:
                signal.signal(signal.SIGINT, old_sigint)
            json.dump(log, fp, indent=2)
    if args.t20_characterize or args.t21_feedback or args.t22_qualify:
        print(f"{test} diagnostic only; standstill and motion NOT qualified.")
    print(log["result"], args.output)
    return int(log["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
