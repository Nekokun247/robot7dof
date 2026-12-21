"""T04b HOLD / T05 fixed CSP excursion on ONE unloaded mechanically isolated motor."""
import argparse
import csv
import json
import math
import struct
import time
from pathlib import Path
from monitor import packet, frames, decode, sequence_gap, BASE_FIELDS, EXTRA_FIELDS, MOTION_FIELDS, following_error, HOST_FIELDS

STATUS = struct.Struct("<4BiII4B2BI6B6H6I2BH10BIBBHIB")
STATUS_FIELDS = ("configured_node stage error node reference hold_cycles cycles emergency_attempted "
                 "emergency_queued nmt seen guard_mask guard_fault_node guard_reads").split()
STATUS_FIELDS += [f"nmt{i}" for i in range(1,7)]
STATUS_FIELDS += [f"guard_sw{i}" for i in range(1,7)]
STATUS_FIELDS += [f"guard_age_ms{i}" for i in range(1,7)]
STATUS_FIELDS += "scan_state scan_pending scan_ok_count admission last_start_reason last_start_status permit live preop tx_idle bus_fault motion_enabled direction_raw peak_tracking recovery recovery_sw_valid recovery_sw peak_delta profile".split()
POST_STATUS = struct.Struct("<5B2i4I")
POST_FIELDS = "profile_complete disabled_observed release_warning post_samples post_stable pre_disable_q released_q post_peak_drift post_peak_step post_travel post_peak_velocity".split()
SESSION_STATUS = struct.Struct("<5BH9I")
SESSION_FIELDS = ("session session_completed session_holds session_stopped session_off "
                  "session_hold_cycles session_total_hold session_peak_hold_error "
                  "active_sync_min active_sync_max active_sync_periods transition_sync_us "
                  "passive_sync_min passive_sync_max passive_sync_periods").split()
def decode_session(payload):
    return dict(zip(SESSION_FIELDS, SESSION_STATUS.unpack(payload)))
PHASE_STATUS = struct.Struct("<B10I")
PHASE_FIELDS = ("phase_error phase_us slot_count slot_misses slot_late_max_us "
                "rpdo_count rpdo_gap_count rpdo_gap_min_us rpdo_gap_max_us last_paired_rpdo_stamp last_paired_sync_stamp").split()
def decode_phase(payload):
    return dict(zip(PHASE_FIELDS, PHASE_STATUS.unpack(payload)))
TRACE_RECORD = struct.Struct("<IIIHHHBB")
TRACE_FIELDS = "tim2_us cycle aux can_id stamp can_now kind detail".split()
TRACE_KINDS = ("INVALID","ARM","REQUEST","TX_EVENT","RX","FAULT","TERMINAL","PEAK")
TRACE_ORIGINS = ("NONE","ARM","COMPARE_ARM","PERMIT","COMPARE","EVENT_LOST","EVENT_READ",
                 "EVENT_TYPE","RPDO","SYNC","PERIOD","PERIOD_INVALID","UNEXPECTED_TX","FOREIGN","DRIVE")
def read_can_trace(rpc,peak=False):
    records=[]
    total=None
    for page in range(12):
        payload=rpc(12,bytes([page | (128 if peak else 0)]))
        if len(payload)<4: raise ValueError("Short trace header")
        version,count,index,n=payload[:4]
        if (version!=1 or not 1<=count<=48 or index!=page or
            (total is not None and count!=total) or n!=min(4,count-4*page)
            or not 1<=n<=4 or len(payload)!=4+n*TRACE_RECORD.size):
            raise ValueError("Invalid trace page")
        total=count
        for offset in range(4,len(payload),TRACE_RECORD.size):
            r=dict(zip(TRACE_FIELDS,TRACE_RECORD.unpack_from(payload,offset)))
            if not 1<=r["kind"]<=7: raise ValueError("Invalid trace event")
            r["event"]=TRACE_KINDS[r["kind"]]
            if r["event"]=="FAULT":
                r["origin"]=TRACE_ORIGINS[r["aux"]] if r["aux"]<len(TRACE_ORIGINS) else "UNKNOWN"
            records.append(r)
        if len(records)==total: break
    if len(records)!=total or records[-1]["event"]!=("PEAK" if peak else "TERMINAL"):
        raise ValueError("Incomplete terminal trace")
    # Match by full cycle, not wrapping 8-bit marker. Hardware CAN timestamp
    # wraps at 131.072 ms. Bound on software elapsed excludes ambiguous wraps.
    requests={}
    intervals=[]
    prev=None
    for r in records:
        if r["can_id"]!=0x80: continue
        if r["event"]=="REQUEST":
            requests[r["cycle"]]=r
        elif r["event"]=="TX_EVENT":
            q=requests.pop(r["cycle"],None)
            row={"cycle":r["cycle"],"sof_stamp":r["stamp"]}
            if q and ((r["tim2_us"]-q["tim2_us"])&0xffffffff)<120000:
                row["request_to_sof_us"]=2*((r["stamp"]-q["can_now"])&0xffff)
                row["request_to_event_us"]=(r["tim2_us"]-q["tim2_us"])&0xffffffff
            if prev and r["cycle"]==prev["cycle"]+1 and ((r["tim2_us"]-prev["tim2_us"])&0xffffffff)<120000:
                row["period_us"]=2*((r["stamp"]-prev["stamp"])&0xffff)
            intervals.append(row)
            prev=r
    if peak:
        marker=records[-1]
        if not any(row["cycle"]==marker["cycle"] and row.get("period_us")==marker["aux"]
                   for row in intervals):
            raise ValueError("Peak missing matching SYNC pair")
    return {"records":records,"sync_events":intervals,
            "fault":next((r for r in records if r["event"]=="FAULT"),None)}
POST_CYCLES = 50
def decode_post(payload):
    return dict(zip(POST_FIELDS, POST_STATUS.unpack(payload)))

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
        path = Path(time.strftime(("capture_motion_v033_" if motion else "capture_hold_v033_")+"%Y%m%d_%H%M%S.csv"))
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
               "FEEDBACK INTERLOCK LATE FOLLOW MODE_ERROR VELOCITY_LIMIT SETTLING_ERROR POSITION_RATE SUSTAINED_RATE NO_PROGRESS POST_RELEASE POST_UNSTABLE").split()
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
QUINTIC_CYCLES = 1324
MOTION_VELOCITY_RAW = 8
MOTION_MAX_STEP_COUNTS = 8
MOTION_WINDOW_COUNTS = 30
MOTION_WINDOW_SAMPLES = 10
RECOVERY_NAMES = ("NONE","WAIT_TX","WAIT_ACK","WAIT_READ","WAIT_STATUS",
                  "DISABLED_STATUS_OBSERVED","UNCONFIRMED","NO_SELECTED_WRITE")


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
    post = None
    session_status = None
    phase_status = None
    trace_data = None
    trace_error = None
    peak_data = peak_error = None
    active_link_ok=False
    next_sent = 0
    stop_sent = off_sent = False
    hold_groups = []
    profile_groups = []
    peak_drift = 0
    peak_velocity = 0
    extrema = []
    sample_cycles = set()
    settle_errors = []
    peak_step = 0
    response_samples = []
    direction = getattr(args, "direction", 0)
    motion = direction != 0
    session = getattr(args,"session",False)
    brake_test = getattr(args,"stop_test",False)
    continuous=getattr(args,"continuous",False)
    if continuous and (not session or brake_test):
        raise ValueError("--continuous requires --session without --stop-test")
    profiles=3 if continuous else 2
    hold_samples=600 if continuous else 110
    if brake_test and not session:
        raise ValueError("Controlled stop test requires --session")
    profile = getattr(args,"profile","linear")
    if profile not in ("linear","quintic"): raise ValueError("Invalid motion profile")
    profile_id = int(motion and profile=="quintic")
    expected_cycles = QUINTIC_CYCLES if profile_id else MOTION_CYCLES
    if session and not (motion and profile_id):
        raise ValueError("Session requires fixed quintic motion")
    label = "CONT" if continuous else "SESS" if session else ("QUIN" if profile_id else "MOVE") if motion else "HOLD"
    def read():
        nonlocal previous, latest, received_at, gaps, resets, peak_drift, peak_velocity, peak_step
        buf.extend(link.read(1 + link.in_waiting))
        replies = []
        for msg in frames(buf, stats):
            if msg[0] != 0xc0:
                replies.append(msg)
                continue
            row = decode(msg[2:])
            if len(row) != len(BASE_FIELDS) + len(EXTRA_FIELDS) + len(MOTION_FIELDS):
                raise ValueError("CO01 telemetry V3 required")
            extra = row[len(BASE_FIELDS):len(BASE_FIELDS)+len(EXTRA_FIELDS)]
            motion_row = row[len(BASE_FIELDS)+len(EXTRA_FIELDS):]
            error = following_error(row[:len(BASE_FIELDS)], motion_row)
            gap, reset = sequence_gap(previous, extra)
            previous = extra
            gaps += gap
            resets += reset
            latest = dict(zip(BASE_FIELDS + EXTRA_FIELDS + MOTION_FIELDS, row))
            latest["following_error_counts"]=error
            received_at = time.monotonic()
            log.writerow((time.monotonic_ns(), *row, error, stats["crc_errors"],
                          stats["discarded_bytes"], gap, reset))
            if latest["sample_cycle"] and latest["sample_cycle"] not in sample_cycles:
                sample_cycles.add(latest["sample_cycle"])
                # Passive samples have independent release/drift criteria.
                if latest["sample_supervision"]==4:
                    continue
                peak_step=max(peak_step,latest["sample_delta"])
                response_samples.append((latest["sample_cycle"], latest["sample_target"], latest[f"pos{args.node}"],
                                         latest["sample_supervision"],latest[f"vel{args.node}"],latest["sample_stage"]))
                if session and latest["sample_stage"] in (18,27):
                    groups=profile_groups if latest["sample_stage"]==18 else hold_groups
                    cycle=latest["sample_cycle"]
                    if not groups or groups[-1][-1][0]+1!=cycle:
                        groups.append([])
                    groups[-1].append(response_samples[-1])
                if latest["sample_stage"]==18 and latest["sample_supervision"]==1:
                    settle_errors.append(abs(error))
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

    def terminal_status():
        status=decode_status(rpc(8))
        if status["stage"]==25:
            print("FAULT: use independent cutoff immediately; reading diagnostic status only.")
            deadline=time.monotonic()+0.45
            while status["recovery"] in (1,2,3,4) and time.monotonic()<deadline:
                read()
                status=decode_status(rpc(8))
        # ACK may precede the terminal C0. Wait briefly without KEEP/motion.
        until=time.monotonic()+0.15
        while latest and latest["step"]!=status["stage"] and time.monotonic()<until:
            read()
        return status

    try:
        if rpc(4) not in (b"0.3.2", b"0.3.2b", b"0.3.3", b"0.3.4", b"0.3.4a", b"0.3.5", b"0.3.6", b"0.3.6a", b"0.3.7", b"0.3.8", b"0.3.9", b"0.4.0", b"0.4.1", b"0.4.2", b"0.4.3", b"0.4.4", b"0.4.5", b"0.4.6", b"0.4.7", b"0.4.8", b"0.4.9", b"0.4.10", b"0.4.11", b"0.4.12", b"0.4.13", b"0.4.14", b"0.5.0"):
            raise ValueError("Requires v0.3.2, v0.3.2b, v0.3.3, v0.3.4 v0.3.4a or v0.3.5/v0.3.6/v0.3.6a/v0.3.7/0.3.8/0.3.9/0.4.0/0.4.1/0.4.2/0.4.3/0.4.4/0.4.5/0.4.6/0.4.7")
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
            rpc(0x50, label.encode()+bytes([args.node,direction&255]) if motion else b"HOLD"+bytes([args.node]))
        except CommandRejected:
            start_state = "rejected"
            raise
        start_state = "accepted"
        print(f"{label} requested; maintain START until DONE. Independent cutoff on unsafe behavior.")
        deadline = time.monotonic()+(73 if continuous else 48 if session else 35 if motion else 115)
        next_keep = time.monotonic()
        next_print = next_keep
        while time.monotonic() < deadline:
            read()
            now = time.monotonic()
            if latest and latest["step"] in (24,25):
                final = terminal_status()
                break
            if latest and now >= next_print:
                print(f"RUN: stage={latest['step']} cycle={latest['cycle']} START={latest['permit']} "
                      f"live=0x{latest['flags'] & ALL_NODES:02X} error={error_name(latest['error'])}")
                next_print = now+1
            if now-received_at>0.25:
                raise TimeoutError("Telemetry stopped")
            # T07 interrupts the second outbound ramp once. No retry.
            if (brake_test and not stop_sent and len(profile_groups)==2
                    and len(profile_groups[1])>=350 and latest["step"]==18):
                if len(profile_groups[1])>375 or latest["sample_supervision"]!=2:
                    raise RuntimeError("Missed controlled STOP window")
                stop_sent=True
                rpc(0x50,b"BRAK"+bytes([args.node]))
                print("T07: controlled STOP accepted; maintain START through HOLD and OFF.")
                next_keep=time.monotonic()+0.10
            # Stationary commands only from HOLD, never retry
            # an ambiguous request. 110 visible samples leave a margin above
            # the firmware's 100 completed-sample minimum.
            if session and latest and latest["step"]==27 and hold_groups:
                n=len(hold_groups[-1])
                if len(hold_groups)==next_sent+1 and next_sent<profiles-1 and n>=hold_samples:
                    if continuous and (before!=(stats["crc_errors"],stats["discarded_bytes"],gaps,resets)
                            or any(latest[k]!=baseline[k] for k in COUNTERS)
                            or len(profile_groups)!=len(hold_groups)
                            or len(profile_groups[-1])!=expected_cycles
                            or latest["sample_stage"]!=27 or latest["sample_supervision"]!=1
                            or not latest["permit"] or latest["error"]):
                        raise RuntimeError("Incomplete feedback before NEXT")
                    next_sent+=1
                    rpc(0x50,b"NEXT"+bytes([args.node]))
                    print("SESSION: NEXT requested; torque remains enabled.")
                    next_keep=time.monotonic()+0.10
                elif len(hold_groups)==profiles and n>=hold_samples and not stop_sent and not brake_test:
                    stop_sent=True
                    rpc(0x55)
                    print("SESSION: STOP latched in HOLD; no further trajectories.")
                    next_keep=time.monotonic()+0.10
                elif len(hold_groups)==profiles and n>=(300 if brake_test else hold_samples+10) and stop_sent and not off_sent:
                    active_link_ok=(before==(stats["crc_errors"],stats["discarded_bytes"],gaps,resets)
                                    and all(latest[k]==baseline[k] for k in COUNTERS))
                    off_sent=True
                    rpc(0x56)
                    print("SESSION: OFF requested; maintain START through shutdown.")
                    next_keep=time.monotonic()+0.10
            if now>=next_keep:
                try:
                    rpc(0x57)
                except CommandRejected:
                    # KEEP may race automatic termination; accept only a terminal report.
                    final = terminal_status()
                    if final["stage"] not in (24,25):
                        final = None
                        raise
                    read()
                    break
                next_keep = now+0.10
        else:
            raise TimeoutError(f"{label} did not reach terminal state")
        post = decode_post(rpc(9)) if motion else None
        session_status=decode_session(rpc(10)) if session else None
        phase_status=decode_phase(rpc(11)) if session else None
        if session:
            try:
                trace_data=read_can_trace(rpc)
                terminal=trace_data["records"][-1]
                if (terminal["cycle"],terminal["detail"],terminal["aux"])!=(final["cycles"],final["error"],final["stage"]):
                    raise ValueError("Trace terminal does not match status")
            except Exception as exc:
                trace_data=None
                trace_error=str(exc)
                print("CAN trace unavailable:",trace_error)
            if latest["sync_periods"]:
                try:
                    peak_data=read_can_trace(rpc,peak=True)
                    marker=peak_data["records"][-1]
                    worst=max(abs(latest[k]-10000) for k in ("sync_min_us","sync_max_us"))
                    if abs(marker["aux"]-10000)!=worst or not 2<=marker["cycle"]<=final["cycles"]:
                        raise ValueError("Peak differs from SYNC counters")
                    print(f"PEAK: cycle={marker['cycle']} period={marker['aux']} us")
                except Exception as exc:
                    peak_error=str(exc)
                    print("Peak trace unavailable:",peak_error)

        peak_drift = max((abs(p-final["reference"]) for p in extrema), default=0)
        peak_tracking = final["peak_tracking"]
        excursion = max((direction*(p-final["reference"]) for p in extrema), default=0)
        anchor = hold_groups[-1][0][1] if brake_test and len(hold_groups)==2 else final["reference"]
        endpoint_error = abs(latest[f"pos{args.node}"]-anchor)
        active_endpoint_error = abs(response_samples[-1][2]-anchor) if response_samples else None
        sampled_target_excursion=max((direction*(t-final["reference"]) for _,t,_,_,_,_ in response_samples),default=0)
        # Recompute absolute travel for every fully observed 10-interval
        # window. MCU independently supervises all samples, including any
        # samples not visible at the host. Never infer across a gap.
        windows=[]
        rate_errors=[]
        for i in range(MOTION_WINDOW_SAMPLES,len(response_samples)):
            w=response_samples[i-MOTION_WINDOW_SAMPLES:i+1]
            if w[-1][0]-w[0][0]!=MOTION_WINDOW_SAMPLES or any(b[0]!=a[0]+1 for a,b in zip(w,w[1:])):
                continue
            travel=sum(abs(b[2]-a[2]) for a,b in zip(w,w[1:]))
            windows.append(travel)
            if all(x[3]==2 for x in w):
                rate_errors.append(((w[-1][2]-w[0][2])-(w[-1][1]-w[0][1]))*10)
        peak_window=max(windows,default=None)
        profile_ok = (final["profile"]==profile_id and final["direction_raw"] == (direction&255) and
                      (not motion or final["motion_enabled"]==1) and
                      (349<=final["hold_cycles"]<=400 if brake_test else final["hold_cycles"] == (expected_cycles if motion else 10000)) and
                      (not motion or (sampled_target_excursion == MOTION_COUNTS and MOTION_COUNTS-16 <= excursion <= MOTION_COUNTS+64 and
                       peak_drift <= MOTION_COUNTS+64 and peak_tracking <= 64 and active_endpoint_error is not None and active_endpoint_error <= 16 and
                       final["peak_delta"] <= MOTION_MAX_STEP_COUNTS and peak_step <= MOTION_MAX_STEP_COUNTS and peak_window is not None and peak_window<=MOTION_WINDOW_COUNTS)))
        if session:
            # Each trajectory independently observed, with immutable seed
            # and fixed direction, no gaps within the 1324-sample group.
            profile_ok = bool(profile_ok and session_status["session"]==1
                and session_status["session_completed"]==(1 if brake_test else profiles) and len(profile_groups)==profiles
                and all(len(g)==expected_cycles
                        and max(direction*(x[1]-final["reference"]) for x in g)==MOTION_COUNTS
                        and MOTION_COUNTS-16<=max(direction*(x[2]-final["reference"]) for x in g)<=MOTION_COUNTS+64
                        and abs(g[-1][2]-final["reference"])<=16 for g in (profile_groups[:1] if brake_test else profile_groups)))
            if brake_test and profile_ok:
                k=final["hold_cycles"]
                g=profile_groups[1]
                # Independently reconstruct all quantized targets through STOP.
                def expected_target(i):
                    t=min(20,max(0,i-k))
                    u=max(0,min(i,k)+(40*t-t*t+20)//40+1-100)/512
                    return final["reference"]+direction*int(256*u**3*(10-15*u+6*u*u)+0.5)
                profile_ok = bool(stop_sent and len(g)==k+121 and not post["profile_complete"]
                    and anchor==expected_target(k+20)
                    and all(x[1]==expected_target(i) for i,x in enumerate(g))
                    and all(x[3]==1 and abs(x[2]-anchor)<=16 for x in g[-50:]))
        motion_ok = bool(motion and profile_ok and (brake_test or post["profile_complete"]))
        hold_ok = bool(session and session_status["session_holds"]==profiles
            and session_status["session_total_hold"]>=profiles*(600 if continuous else 100) and session_status["session_peak_hold_error"]<=16
            and len(hold_groups)==profiles and all(len(g)>=(600 if continuous else 300 if brake_test and i else 100) and all(
                x[1]==(anchor if i else final["reference"]) and abs(x[2]-x[1])<=16
                and abs(x[4])<=2 and x[3]==1 for x in g)
                for i,g in enumerate(hold_groups)))
        active_timing_ok = bool(session and session_status["active_sync_periods"]>0
            and 9900<=session_status["active_sync_min"]<=session_status["active_sync_max"]<=10100)
        timing_ok = 9900<=latest["sync_min_us"]<=latest["sync_max_us"]<=10100
        partial=False
        if session:
            passive=post["post_samples"]
            partial=0<passive<POST_CYCLES and final["error"] in (20,21)
            timing_ok = bool(timing_ok and active_timing_ok and (partial or passive==POST_CYCLES)
                and phase_status["phase_error"]==0 and phase_status["phase_us"]==700
                and phase_status["slot_misses"]==0 and phase_status["slot_late_max_us"]<=50
                and phase_status["slot_count"]==latest["sync_events"]
                and phase_status["rpdo_count"]==phase_status["rpdo_gap_count"]==latest["sync_events"]-passive
                and 0<phase_status["rpdo_gap_min_us"]<=phase_status["rpdo_gap_max_us"]<=1000
                and phase_status["rpdo_gap_min_us"]<=2*((phase_status["last_paired_sync_stamp"]-
                    phase_status["last_paired_rpdo_stamp"])&0xffff)<=phase_status["rpdo_gap_max_us"]
                and 9900<=session_status["transition_sync_us"]<=10100
                and session_status["passive_sync_periods"]==passive-1
                and (passive==1 or 9900<=session_status["passive_sync_min"]<=session_status["passive_sync_max"]<=10100)
                and session_status["active_sync_periods"]+1+session_status["passive_sync_periods"]==latest["sync_periods"])
        timing_result=("INCOMPLETE" if partial else "PASS") if timing_ok else "FAIL"
        timing_ok=timing_result=="PASS"
        shutdown_ok = bool(final["stage"]==24 and final["nmt"]==127 and
                           latest[f"sw{args.node}"] & 0x6f == 0x40 and
                           (not motion or post["disabled_observed"]))
        post_ok = bool(motion and post["disabled_observed"] and post["post_samples"]==POST_CYCLES
                       and post["post_stable"]>=10 and final["cycles"]>=expected_cycles+6+POST_CYCLES
                       and post["post_peak_drift"]<=16
                       and post["post_peak_step"]<=16 and post["post_travel"]<=30
                       and post["post_peak_velocity"]<=8 and endpoint_error<=16
                       and final["error"] not in (20,21))
        # Driver-reported evidence is independent of completion of the
        # orderly NMT shutdown and the passive-motion acceptance. No
        # historical PDO alone confirms present electrical/physical safety.
        recovery_disabled=bool(final["recovery"]==5 and final["recovery_sw_valid"]
                               and final["recovery_sw"]&0x4f==0x40)
        terminal_disabled=bool(final["stage"]==24 and latest[f"sw{args.node}"]&0x6f==0x40)
        disable_evidence=("RECOVERY_SDO_6041" if recovery_disabled else
                          "TERMINAL_PAIRED_TPDO" if terminal_disabled else
                          "HISTORICAL_PAIRED_TPDO" if post and post["disabled_observed"] else "NONE")
        driver_status_result=("DISABLED_STATUS_OBSERVED" if recovery_disabled or terminal_disabled
                              else "NOT_CONFIRMED")
        print(f"DRIVER_STATUS={driver_status_result} ({disable_evidence}); not a physical safety guarantee.")
        hold_result=("PASS" if hold_ok else "NOT_RUN" if not hold_groups else "FAIL") if session else None
        post_result=("PASS" if post_ok else "NOT_RUN" if session and not post["disabled_observed"] and not off_sent else "FAIL") if motion else None
        brake_result=("PASS" if motion_ok and hold_ok else "NOT_RUN" if not stop_sent else "FAIL") if brake_test else None
        if session:
            print(f"SESSION_HOLD={hold_result} | ACTIVE_TIMING={'PASS' if active_timing_ok else 'FAIL'} | ALL_SYNC_TIMING={timing_result}")
        if motion:
            print(f"MOTION={'PASS' if motion_ok else 'FAIL'} | SHUTDOWN={'PASS' if shutdown_ok else 'NOT_CONFIRMED'} | POST_DISABLE={post_result}")
            if post["release_warning"]:
                print("WARNING: release excursion observed after disabled Statusword; bench characterization only.")
        if brake_test: print(f"CONTROLLED_STOP={brake_result}")
        changed = [k for k in COUNTERS if latest[k]!=baseline[k]]
        active_ok = bool(session and motion_ok and hold_ok and active_timing_ok
            and next_sent==profiles-1 and stop_sent and off_sent and session_status["session_off"]
            and session_status["session_stopped"] and active_link_ok
            and session_status["session_total_hold"]==sum(map(len,hold_groups))
            and session_status["active_sync_periods"]==len(response_samples)
            and all(x[0]==i+1 for i,x in enumerate(response_samples))
            and all(g[-1][0]+1==h[0][0] for g,h in zip(profile_groups,hold_groups))
            and all(h[-1][0]+1==g[0][0] for h,g in zip(hold_groups,profile_groups[1:])))
        if session:
            print("ACTIVE_CSP=" + ("PASS" if active_ok else "FAIL"))
        passed = (final["stage"] == 24 and not final["error"] and final["nmt"] == 127
                  and (not session or (hold_ok and active_timing_ok and session_status["session_stopped"]
                      and session_status["session_off"] and next_sent==profiles-1 and stop_sent and off_sent))
                  and profile_ok and shutdown_ok and (not motion or (motion_ok and post_ok)) and latest["step"] == 24
                  and latest[f"sw{args.node}"] & 0x6f == 0x40
                  and final["cycles"] == latest["sync_events"]
                  and final["guard_mask"] == (ALL_NODES & ~(1<<(args.node-1)))
                  and final["guard_reads"] >= 5 and not final["guard_fault_node"]
                  and all(final[f"nmt{i}"] == 127 for i in range(1,7))
                  and all((final[f"guard_sw{i}"] & 0x4f) == 0x40
                          and final[f"guard_age_ms{i}"] < 250
                          for i in range(1,7) if i != args.node)
                  and latest["sync_periods"] == latest["sync_events"]-1
                  and timing_ok and (not session or (active_ok and trace_data is not None and peak_data is not None and not peak_error))
                  and not changed and (motion or peak_drift <= 64) and peak_velocity <= (MOTION_VELOCITY_RAW if motion else 2)
                  and before == (stats["crc_errors"], stats["discarded_bytes"], gaps, resets))
        reason = None if passed else (
            f"MCU {error_name(final['error'])}, guard_fault_node={final['guard_fault_node']}"
            if final["error"] else "CAN trace unavailable" if session and (trace_data is None or peak_error) else "Terminal status or measured acceptance criterion failed")
        if reason:
            print(f"FAIL: {reason}")
            if final["stage"]!=24:
                if final["recovery"]==5 and final["recovery_sw_valid"] and (final["recovery_sw"]&0x4f)==0x40:
                    print(f"Selected drive reported disabled Statusword=0x{final['recovery_sw']:04x}; not a physical safety guarantee.")
                else:
                    print("Use independent cutoff; disabling is NOT confirmed.")
        # Arrival-independent count-domain response estimate. Not actuator
        # delay calibration: includes quantization, friction, filtering.
        lag_ms=None
        moving=[abs(t-p) for _,t,p,s,_,_ in response_samples if s==2]
        if motion and not profile_id and moving: lag_ms=max(moving)*10
        rms=math.sqrt(sum(x*x for x in moving)/len(moving)) if moving else None
        rate_rms=math.sqrt(sum(x*x for x in rate_errors)/len(rate_errors)) if rate_errors else None
        # Onset: first commanded nonzero offset to first observed >=2 counts
        # in the requested direction, requiring contiguous samples in between.
        onset_ms=None
        if motion:
            seed=final["reference"]
            first=next((i for i,x in enumerate(response_samples) if x[3]==2 and x[1]!=seed),None)
            if first is not None:
                for i in range(first,len(response_samples)):
                    x=response_samples[i]
                    if x[3]!=2 or x[0]!=response_samples[first][0]+i-first: break
                    if direction*(x[2]-seed)>=2:
                        onset_ms=(x[0]-response_samples[first][0])*10
                        break
        # Sampled settling time after target first reaches endpoint, requiring
        # a contiguous observable suffix within the endpoint/standstill band.
        # No result if the requested endpoint was not reached or coverage is
        # insufficient. Firmware independently checks every correlated PDO.
        def settling_ms(group):
            if len(group)<50 or any(b[0]!=a[0]+1 for a,b in zip(group,group[1:])):
                return None
            if any(abs(t-p)>16 or abs(v)>2 for _,t,p,_,v,_ in group[-50:]):
                return None
            idx=len(group)-1
            while idx>0 and abs(group[idx-1][1]-group[idx-1][2])<=16 and abs(group[idx-1][4])<=2:
                idx-=1
            return (group[idx][0]-group[0][0])*10
        seed=final["reference"]
        outer=[x for x in response_samples if x[1]==seed+direction*MOTION_COUNTS and x[5]==18]
        after_outer=[x for x in response_samples if outer and x[0]>outer[-1][0] and x[1]==seed and x[5]==18]
        recovery_name=RECOVERY_NAMES[final["recovery"]] if final["recovery"]<len(RECOVERY_NAMES) else "UNKNOWN"
        return dict(result="PASS" if passed else "FAIL", reason=reason, start_state=start_state, status=final,
                    session=session_status, phase=phase_status, can_trace=trace_data, can_trace_error=trace_error,
                    peak_trace=peak_data, peak_trace_error=peak_error, continuous_test=continuous,
                    peak_cycle=peak_data["records"][-1]["cycle"] if peak_data and not peak_error else None,
                    peak_period_us=peak_data["records"][-1]["aux"] if peak_data and not peak_error else None,
                    driver_status_result=driver_status_result, driver_status_evidence=disable_evidence,
                    disable_transition_observed=bool(post and post["disabled_observed"]),
                    shutdown_sequence_result="PASS" if shutdown_ok else "INCOMPLETE",
                    active_csp_result=("PASS" if active_ok else "FAIL") if session else None,
                    session_hold_result=hold_result,
                    active_timing_result=("PASS" if active_timing_ok else "FAIL") if session else None,
                    all_sync_timing_result=timing_result, controlled_stop_test=brake_test, hold_target_counts=anchor,
                    session_profile_sample_counts=[len(g) for g in profile_groups] if session else None,
                    session_hold_sample_counts=[len(g) for g in hold_groups] if session else None,
                    motion_result=("PASS" if motion_ok else "FAIL") if motion else None,
                    shutdown_result="PASS" if shutdown_ok else "NOT_CONFIRMED",
                    post_disable_result=post_result,
                    controlled_stop_result=brake_result,
                    post_disable=post, release_warning=bool(post and post["release_warning"]),
                    active_endpoint_error=active_endpoint_error,
                    changed_counters=changed, direction=direction, peak_sampled_drift=peak_drift,
                    peak_firmware_tracking_error=peak_tracking, sampled_excursion=excursion,
                    endpoint_error=endpoint_error, peak_sampled_step_counts=peak_step,
                    peak_sampled_standstill_error=max(settle_errors,default=None),
                    equivalent_peak_lag_ms=lag_ms, recovery_status=recovery_name,
                    profile=profile if motion else "hold", expected_profile_cycles=expected_cycles if motion else 10000,
                    sampled_motion_onset_ms=onset_ms, sampled_moving_tracking_rms_counts=rms,
                    sampled_window_rate_error_rms_counts_per_s=rate_rms,
                    peak_sampled_window_travel_counts=peak_window, sampled_rate_windows=len(windows),
                    sampled_target_excursion=sampled_target_excursion,
                    sampled_outer_settling_ms=settling_ms(outer) if motion else None,
                    sampled_return_settling_ms=settling_ms(after_outer) if motion else None,
                    peak_sampled_velocity=peak_velocity, last_telemetry=latest,
                    host_stats=stats, gaps=gaps, resets=resets)
    except (Exception, KeyboardInterrupt) as exc:
        if start_state in ("accepted","uncertain") and final is None:
            # Best-effort STOP; loss of KEEP also intentionally expires permit.
            try: rpc(0x55)
            except (Exception, KeyboardInterrupt): pass
        if initial is not None and final is None:
            try: final = terminal_status()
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
                    session=session_status, phase=phase_status, can_trace=trace_data, can_trace_error=trace_error,
                    peak_trace=peak_data, peak_trace_error=peak_error, continuous_test=continuous, post_disable=post, last_telemetry=latest, host_stats=stats, gaps=gaps, resets=resets)

def main(motion=False):
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--node", required=True, type=int, choices=range(1,7))
    parser.add_argument("--csv", type=Path, help="optional output path; existing files get an unused suffix")
    parser.add_argument("--confirm-isolated-bench", action="store_true", required=True)
    if motion:
        parser.add_argument("--direction", required=True, type=int, choices=(-1,1), help="raw motor encoder direction")
        parser.add_argument("--profile", choices=("quintic","linear"), default="quintic", help="fixed profile, no arbitrary setpoints")
        parser.add_argument("--continuous",action="store_true",help="T08: three fixed round trips with 6 s HOLD each")
        parser.add_argument("--stop-test", action="store_true", help="T07: brake on second ramp, HOLD for 3 s, then explicit OFF")
        parser.add_argument("--session", action="store_true", help="T06b: two fixed quintic profiles with verified HOLD between")
    args = parser.parse_args()
    if getattr(args,"continuous",False) and (not args.session or args.stop_test):
        parser.error("--continuous requires --session without --stop-test")
    if getattr(args,"stop_test",False) and not args.session:
        parser.error("--stop-test requires --session")
    if getattr(args,"session",False) and args.profile!="quintic":
        parser.error("--session requires --profile quintic")
    try:
        args.csv,status_path=output_paths(args.csv, motion)
    except (ValueError,FileExistsError) as exc:
        parser.error(str(exc))
    print(f"Capture: {args.csv} | Report: {status_path}")
    with args.csv.open("x", newline="", encoding="utf-8", buffering=1) as f:
        log = csv.writer(f)
        log.writerow(["host_ns"]+BASE_FIELDS+EXTRA_FIELDS+MOTION_FIELDS+["following_error_counts"]+HOST_FIELDS)
        with serial.Serial(args.port, 460800, timeout=0.01, write_timeout=0.15) as link:
            result = run(args, link, log)
    with status_path.open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(result["result"], status_path)
    raise SystemExit(0 if result["result"]=="PASS" else 1)

if __name__ == "__main__":
    main()
