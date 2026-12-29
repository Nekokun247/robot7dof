"""Read-only tracking evidence and rates. Never infer identity from adjacent IDs."""
from collections import Counter
import math


class Tracks:
    def __init__(self):
        self.visible = Counter()
        self.previous = {}
        self.pairs = self.gaps = self.duplicates = self.overflow = 0
        self.max_speed_step = 0.

    def observe(self, items, stamp):
        current = {}
        for obj in items:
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
        return dict(visible_moving_ids=len(self.visible),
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
