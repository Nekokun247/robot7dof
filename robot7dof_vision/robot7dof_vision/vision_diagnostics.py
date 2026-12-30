"""Read-only tracking evidence and rates. Never infer identity from adjacent IDs."""
from collections import Counter
import math


class Tracks:
    def __init__(self):
        self.visible = Counter()
        self.static_frames = Counter()
        self.nonstatic = set()
        self.static_overflow = 0
        self.first_static = {}
        self.last_static = {}
        self.frames = 0
        self.previous = {}
        self.pairs = self.gaps = self.duplicates = self.overflow = 0
        self.max_speed_step = 0.

    def observe(self, items, stamp):
        current = {}
        self.frames += 1
        counted = set()
        for obj in items:
            key = obj.get("id")
            if type(key) is int and key not in counted:
                counted.add(key)
                if key not in self.static_frames and len(self.static_frames) >= 10000:
                    self.static_overflow += 1
                else:
                    if key not in self.static_frames:
                        self.first_static[key] = self.frames
                    self.last_static[key] = self.frames
                    self.static_frames[key] += 1
                    if obj.get("occluded") or obj.get("is_moving"):
                        self.nonstatic.add(key)
            if obj.get("occluded") or not obj.get("is_moving"):
                continue
            key, v = obj.get("id"), obj.get("vel_world_mps")
            if type(key) is not int or not isinstance(v, list) or len(v) != 3 or not all(
                    type(c) in (float, int) and math.isfinite(c) for c in v):
                continue
            if key in current:
                self.duplicates += 1
                continue
            if key not in self.visible and len(self.visible) >= 10000:
                self.overflow += 1
                continue
            self.visible[key] += 1
            if key in self.previous:
                prev, velocity = self.previous[key]
                if 0 < stamp - prev <= .2:
                    self.pairs += 1
                    step = math.dist(v, velocity)
                    if math.isfinite(step):
                        self.max_speed_step = max(self.max_speed_step, step)
                else:
                    self.gaps += 1
            current[key] = stamp, v
        self.previous = current

    def summary(self):
        # Exclude tracks truncated by either benchmark boundary. These are
        # published samples, including tracker hold, not independent detections.
        short = {k: n for k, n in self.static_frames.items() if k not in self.nonstatic
                 and self.first_static[k] > 1 and self.last_static[k] < self.frames and n <= 15}
        return dict(short_static_ids=len(short), short_static_samples=sum(short.values()),
                    short_static_examples=list(short)[:32], static_overflow=self.static_overflow,
                    visible_moving_ids=len(self.visible),
                    single_frame_ids=sum(n == 1 for n in self.visible.values()),
                    duplicate_ids=self.duplicates, adjacent_pairs=self.pairs,
                    rejected_intervals=self.gaps, overflow=self.overflow,
                    max_velocity_step_mps=self.max_speed_step if self.pairs else None)


def depth_rates(health, streams):
    # Mean inter-callback interval excludes initial silence. Result streams
    # use the benchmark window. Do not interpret their difference as packet loss.
    raw = health.get("/depth_pipeline")
    dt = raw.samples.get("callback_interval_ms", []) if raw else []
    rates = {"raw_active_hz": 1000*len(dt)/sum(dt) if dt and sum(dt)>0 else None}
    for node in ("/depth_filter_fast", "/depth_filter", "/obstacles/json", "/targets/json"):
        rates[node] = streams.get(node, {}).get("window_hz")
    return rates
