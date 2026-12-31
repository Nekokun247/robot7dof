"""Analyze the pinned Orbbec driver's frame timestamp CSV after stopping camera.

No ROS, CUDA or image input required. Includes all rows, including warmup;
does not treat missing SDK metadata as zero or infer capture-time correction.
"""
import argparse
import csv
import json
import math
from pathlib import Path

from .vision_benchmark import percentiles


FIELDS = ("system_ts_delta_us", "device_ts_delta_us", "sensor_ts_delta_us",
          "global_ts_delta_us", "arrival_steady_delta_us", "publish_steady_delta_us",
          "arrival_to_publish_steady_us", "sdk_delay_from_global_us", "sdk_delay_from_system_us")


def summarize(path):
    results = {name: {"rows_with_frame": 0, "metrics": {}, "counts": {},
                      "missing_fields": {}} for name in ("color", "depth")}
    samples = {name: {f: [] for f in FIELDS} for name in results}
    last_idx = {name: None for name in results}
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        required = {prefix+"_sdk_frame_index" for prefix in results}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError("not a pinned Orbbec frame timestamp CSV")
        for row in reader:
            for name,r in results.items():
                try:
                    idx = int(row[name+"_sdk_frame_index"])
                except (ValueError, TypeError, KeyError):
                    continue
                r["rows_with_frame"] += 1
                prev = last_idx[name]
                if prev is not None:
                    key = "index_gap" if idx>prev+1 else "index_not_advancing" if idx<=prev else None
                    if key:
                        r["counts"][key]=r["counts"].get(key,0)+1
                last_idx[name]=idx
                for field,values in samples[name].items():
                    try:
                        v=float(row[name+"_"+field])/1000
                        if not math.isfinite(v):
                            raise ValueError
                    except (ValueError, TypeError, KeyError):
                        r["missing_fields"][field]=r["missing_fields"].get(field,0)+1
                        continue
                    if len(values)<200000:
                        values.append(v)
                    else:
                        r["counts"]["sample_limit:"+field]=r["counts"].get("sample_limit:"+field,0)+1
                    if field.endswith("delta_us"):
                        for t in (250,500,1000):
                            if v>t:
                                key=f"{field}_gap_over_{t}ms"
                                r["counts"][key]=r["counts"].get(key,0)+1
        for name,r in results.items():
            r["metrics"]={field.removesuffix("_us")+"_ms":percentiles(values)
                          for field,values in samples[name].items() if values}
    return {"schema":1,"scope":"all_csv_rows_including_warmup","streams":results}


def compare_depth(path, events):
    """Compare rates over the same ROS wall-clock span, excluding warmup.

    SDK publish timing is a proxy, not proof of DDS delivery. No subscriber.
    """
    first = last = None
    with open(events, encoding="utf-8") as log:
        for line in log:
            event = json.loads(line)
            if event["source"] != "/depth_pipeline":
                continue
            data = event["data"]
            if "ingress" not in data:
                continue
            h = data["ingress"]
            t = h["ros_now_ns"]/1e9
            sample = (t, data["counts"]["input"], data["session"], h["monotonic_s"])
            if h["use_sim_time"] or not math.isfinite(t) or (last and (
                    t <= last[0] or sample[1] < last[1] or sample[2] != last[2])):
                raise ValueError("need uninterrupted live depth session")
            first = first or sample
            last = sample
    if not last or last[0] <= first[0]:
        raise ValueError("need two or more depth_pipeline heartbeats")
    duration = last[0]-first[0]
    if abs(duration-(last[3]-first[3])) > .1:
        raise ValueError("ROS and monotonic clock spans disagree")
    n = timed = gaps = 0
    previous = lo = hi = None
    with open(path, newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if not row.get("depth_sdk_frame_index"):
                continue
            ts = float(row["depth_system_ts_sec"])
            if not math.isfinite(ts):
                raise ValueError("invalid driver time")
            lo = ts if lo is None else min(lo, ts)
            hi = ts if hi is None else max(hi, ts)
            if first[0] < ts <= last[0]:
                idx = int(row["depth_sdk_frame_index"])
                if previous is not None:
                    if idx <= previous:
                        raise ValueError("non-advancing SDK frame index")
                    gaps += idx - previous - 1
                previous = idx
                n += 1
                delay = row.get("depth_arrival_to_publish_steady_us")
                if delay and math.isfinite(float(delay)) and float(delay) >= 0:
                    timed += 1
    if not n or lo > first[0] or hi < last[0]:
        raise ValueError("driver CSV must span the full benchmark heartbeat window")
    return dict(duration_s=duration, sdk_rows_hz=n/duration, sdk_missing_indices=gaps,
                rows_with_publish_timing_hz=timed/duration,
                raw_callback_hz=(last[1]-first[1])/duration)


def main(args=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv",type=Path)
    p.add_argument("--out",type=Path)
    p.add_argument("--events", type=Path, help="Matching live benchmark events.jsonl")
    a=p.parse_args(args)
    result=summarize(a.csv)
    if a.events:
        result["matched_depth_window"] = compare_depth(a.csv, a.events)
    data=json.dumps(result,indent=2,allow_nan=False)+"\n"
    if a.out:
        with a.out.open("x",encoding="utf-8") as f:
            f.write(data)
    print(data,end="")
