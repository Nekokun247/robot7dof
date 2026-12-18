"""Offline LOCKED capture check (CSV schema v0.1.1/v0.1.2)."""
import argparse
import csv
import statistics

ZERO = ("telemetry_skipped missed_ticks can_rx_lost can_tx_errors bus_error sync_events "
        "sync_periods sync_event_lost sync_excluded control_deadline_misses tx_queue_drop "
        "dma_tx_timeouts dma_tx_start_errors tx_failed_frames host_crc_errors").split()
COUNTERS = ZERO + ["uart_hal_errors","host_discarded_bytes"]

def analyze(path, min_samples=60000):
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows=[{k:int(v) if v!="" else None for k,v in r.items()} for r in csv.DictReader(f)]
    if len(rows)<2:
        raise ValueError("Need at least two complete telemetry rows")
    first,last=rows[0],rows[-1]
    gaps=resets=0
    periods=[]
    failures=[]
    for a,b in zip(rows,rows[1:]):
        seq=(b["telemetry_seq"]-a["telemetry_seq"])&0xffffffff
        tick=(b["mcu_tick_ms"]-a["mcu_tick_ms"])&0xffffffff
        us=(b["mcu_us"]-a["mcu_us"])&0xffffffff
        if not 0<seq<0x80000000 or tick!=seq*10 or us>=0x80000000:
            resets+=1
        else:
            gaps+=seq-1
            periods.append(us/seq)
    if len(rows)<min_samples:
        failures.append("sample count")
    if gaps or resets or any(r["host_seq_gap"] or r["host_seq_reset"] for r in rows):
        failures.append("sequence")
    if any(r["phase"] or r["error"] or r["cycle"] or r["mask"] or r["permit"] or r["flags"]!=63 or
           any(r[f"emcy{i}"] for i in range(1,7)) for r in rows):
        failures.append("LOCKED state / heartbeat / EMCY")
    for k in COUNTERS:
        if any(r[k]!=first[k] for r in rows) or (k in ZERO and first[k]!=0):
            failures.append(k)
    if any(not 9950<=p<=10050 for p in periods):
        failures.append("MCU period outside proposed ±50 us")
    print(f"Samples={len(rows)} duration={(last['host_ns']-first['host_ns'])/1e9:.3f}s gaps={gaps} resets={resets}")
    if periods:
        print(f"MCU period us: min={min(periods):.3f} mean={statistics.mean(periods):.3f} max={max(periods):.3f}")
    print("FAIL: "+", ".join(failures) if failures else "PASS (LOCKED telemetry only)")
    return not failures

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv")
    p.add_argument("--min-samples",type=int,default=60000)
    a=p.parse_args()
    raise SystemExit(0 if analyze(a.csv,a.min_samples) else 1)
