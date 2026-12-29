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


def main(args=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv",type=Path)
    p.add_argument("--out",type=Path)
    a=p.parse_args(args)
    result=summarize(a.csv)
    data=json.dumps(result,indent=2,allow_nan=False)+"\n"
    if a.out:
        with a.out.open("x",encoding="utf-8") as f:
            f.write(data)
    print(data,end="")
