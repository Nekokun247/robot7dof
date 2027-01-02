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
        self.previous_states = {}
        self.transition_pairs = self.state_pairs = 0
        self.max_transition_step = 0.
        self.max_all_state_step = 0.

    def observe(self, items, stamp):
        current = {}
        self.frames += 1
        counted = set()
        states = {}
        ambiguous_states = set()
        for obj in items:
            key = obj.get("id")
            if type(key) is int and key in counted:
                ambiguous_states.add(key)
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
            # Separate state transitions from moving-to-moving continuity.
            # Ignore ambiguous duplicate IDs and occlusion, not the static zero velocity.
            v = obj.get("vel_world_mps")
            if (type(key) is int and not obj.get("occluded")
                    and isinstance(v, list) and len(v) == 3
                    and all(type(c) in (float, int) and math.isfinite(c) for c in v)):
                if key in states:
                    states[key] = None
                else:
                    states[key] = (stamp, bool(obj.get("is_moving")), v)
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
        states = {k: v for k, v in states.items() if v is not None and k not in ambiguous_states}
        for key, (ts, moving, velocity) in states.items():
            if key not in self.previous_states:
                continue
            prev, was_moving, old_v = self.previous_states[key]
            if 0 < ts - prev <= .2:
                step = math.dist(velocity, old_v)
                if math.isfinite(step):
                    self.state_pairs += 1
                    self.max_all_state_step = max(self.max_all_state_step, step)
                    if moving != was_moving:
                        self.transition_pairs += 1
                        self.max_transition_step = max(self.max_transition_step, step)
        self.previous_states = states

    def summary(self):
        # Exclude tracks truncated by either benchmark boundary. These are
        # published samples, including tracker hold, not independent detections.
        short = {k: n for k, n in self.static_frames.items() if k not in self.nonstatic
                 and self.first_static[k] > 1 and self.last_static[k] < self.frames and n <= 15}
        return dict(published_unique_ids=len(self.static_frames),
                    all_state_pairs=self.state_pairs,
                    max_all_state_step_mps=self.max_all_state_step if self.state_pairs else None,
                    state_transition_pairs=self.transition_pairs,
                    max_transition_step_mps=self.max_transition_step if self.transition_pairs else None,
                    short_static_ids=len(short), short_static_samples=sum(short.values()),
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


def _pixel_box(obj):
    points = obj.get("poly_px")
    if not isinstance(points, list) or len(points) < 3 or not all(
            isinstance(p, list) and len(p) == 2 and all(
                type(x) in (float, int) and math.isfinite(x) for x in p) for p in points):
        return None
    x, y = zip(*points)
    return min(x), min(y), max(x), max(y)


class SceneEvidence:
    """Bounded examples only. Image overlap is a clue, not a 3D identity test."""
    def __init__(self):
        self.previous = {}
        self.last = None
        self.splits = self.multiple = self.ambiguous = 0
        self.examples = []
        self.targets = []
        self.histogram = Counter()

    def obstacles(self, items, stamp, elapsed):
        boxes = {o["id"]: _pixel_box(o) for o in items if type(o.get("id")) is int}
        if self.last is not None and 0 < stamp - self.last <= .2:
            for key, box in boxes.items():
                if not box or key in self.previous:
                    continue
                x = (box[0] + box[2]) / 2
                y = (box[1] + box[3]) / 2
                for old, prior in self.previous.items():
                    if (prior and old in boxes and prior[0] <= x <= prior[2]
                            and prior[1] <= y <= prior[3]):
                        self.splits += 1
                        if len(self.examples) < 32:
                            self.examples.append(dict(elapsed_s=elapsed, new_id=key, prior_id=old))
                        break
        self.last, self.previous = stamp, boxes

    def target_frame(self, items, elapsed):
        observed = [o for o in items if o.get("observed", True)]
        ready = [o for o in observed if o.get("ok") and o.get("stable") and o.get("graspable")]
        self.histogram[len(items)] += 1
        self.multiple += len(items) > 1
        self.ambiguous += len(ready) > 1
        # Preserve first examples of both multiple detections and multiple
        # pick candidates. IDs are indices in this message only.
        if len(items) > 1 and len(self.targets) < 32 and (
                len(self.targets) < 16 or len(ready) > 1):
            self.targets.append(dict(elapsed_s=elapsed, observed=len(observed), ready=len(ready),
                                     candidates=[{k: o.get(k) for k in (
                                         "id", "conf", "observed", "stable", "graspable",
                                         "center_world_mm", "size_mm")} for o in items[:8]]))
        return dict(observed_targets=len(observed), ready_targets=len(ready))

    def summary(self):
        return dict(target_count_histogram=dict(self.histogram), multiple_frames=self.multiple,
                    multiple_ready_frames=self.ambiguous, target_examples=self.targets,
                    possible_split_count=self.splits, possible_split_examples=self.examples)


class PeakTrace:
    """Last 500 ms of callback evidence before an obstacle update or deadline."""
    def __init__(self):
        from collections import deque
        self.recent = deque(maxlen=256)
        self.last_stage = {}
        self.prev = None
        self.worst = None
        self.exceeded = 0
        self.violations = []
        self.previous_capture = None

    def stage(self, elapsed, name, metrics):
        if name in ("/depth_filter_fast", "/depth_filter", "/obstacle_detector",
                    "/color_enhance", "/yolo_detector"):
            values = {k: v for k, v in metrics.items()
                if (k.startswith("band") or k == "admission_pressure" or k.endswith(("_runqueue_ms", "_offcpu_ms", "_cpu_ms")) or k in ("preprocess_ms", "queue_ms", "filter_ms", "detect_ms", "track_ms",
                         "total_ms", "publish_age_ms", "pair_wait_ms", "infer_ms", "pressure_level",
                         "mask_ms", "background_ms", "publish_ms", "raw_obstacles", "tracked",
                         "edge_shape_updates", "association_repairs"))
                and type(v) in (int, float) and math.isfinite(v)}
            if name in self.last_stage:
                values["callback_gap_ms"] = (elapsed - self.last_stage[name]) * 1000
            self.last_stage[name] = elapsed
            self.recent.append((elapsed, name, values))

    def update(self, elapsed, age_ms=None, capture_ns=None):
        previous, age = self.prev if self.prev is not None else (0., 0.)
        gap = max(0., elapsed - previous) * 1000
        peak = age + gap
        self.exceeded += peak > 200.
        if peak > 200.:
            self.violations.append(dict(start_s=previous, end_s=elapsed, peak_ms=peak,
                                        previous_age_ms=age, gap_ms=gap,
                                        previous_capture_ns=self.previous_capture,
                                        next_capture_ns=capture_ns))
        self.previous_capture = capture_ns
        if self.worst is None or peak > self.worst["peak_ms"]:
            maxima = {}
            for t, name, metrics in self.recent:
                if elapsed - .5 <= t <= elapsed:
                    values = maxima.setdefault(name, {})
                    for key, value in metrics.items():
                        values[key] = max(values.get(key, value), value)
            self.at_peak = self.last_stage.copy()
            self.worst = dict(peak_ms=peak, previous_age_ms=age, gap_ms=gap,
                              start_s=previous, end_s=elapsed, preceding_500ms_max=maxima)
        self.prev = (elapsed, age_ms)

    def finish(self, duration):
        if self.prev is None:
            return None
        if self.prev[1] is not None:
            self.update(duration)
        return dict(worst=self.worst, intervals_over_200ms=self.exceeded,
                    last_stage_silence_ms={name: (self.worst["end_s"] - t)*1000
                                           for name, t in self.at_peak.items()})

def write_peak_episodes(events_path, output_path, violations):
    """Read completed JSONL once, after measurement. Join capture-specific stages
    even when telemetry arrives after the result. A lack of evidence is explicit;
    callback ordering is not proof of execution ordering.
    """
    import json
    from collections import deque

    names = {"/depth_pipeline", "/depth_filter", "/depth_filter_fast",
             "/obstacle_detector", "/color_enhance", "/yolo_detector"}

    def entries(log):
        for line in log:
            row = json.loads(line)
            if row["source"] in names and row["data"].get("kind") in ("frame", "decision", "heartbeat"):
                yield row

    written = 0
    with open(events_path, encoding="utf-8") as log, open(output_path, "w", encoding="utf-8") as out:
        source = iter(entries(log))
        next_row = next(source, None)
        recent = deque(maxlen=512)
        truncated_until = -1.
        for episode in violations:
            start, end = episode["start_s"]-.5, episode["end_s"]+.5
            while recent and recent[0]["elapsed_s"] < start:
                recent.popleft()
            # Keep both boundaries even if a long outage contains many color/HD
            # events. Middle context can be truncated, but not silently.
            early = deque((row for row in recent if row["elapsed_s"] <= start+1.),
                          maxlen=256)
            early_truncated = False
            while next_row is not None and next_row["elapsed_s"] <= end:
                if next_row["elapsed_s"] >= start:
                    if next_row["elapsed_s"] <= start+1.:
                        early_truncated |= len(early) == early.maxlen
                        early.append(next_row)
                    if len(recent) == recent.maxlen:
                        truncated_until = recent[0]["elapsed_s"]
                    recent.append(next_row)
                next_row = next(source, None)
            chains = {}
            context = []
            # The two deques may share objects. Preserve original callback order.
            combined = {id(row): row for row in (*early, *recent)}
            for row in sorted(combined.values(), key=lambda r: r["elapsed_s"]):
                t, name, data = row["elapsed_s"], row["source"], row["data"]
                if not start <= t <= end:
                    continue
                evidence = dict(elapsed_s=t, node=name, kind=data["kind"],
                                capture_ns=data.get("capture_ns"), publish_ns=data.get("publish_ns"),
                                metrics=data.get("metrics", {}), counts=data.get("counts", {}),
                                session=data.get("session"), seq=data.get("seq"))
                if data["kind"] == "decision":
                    evidence["reason"] = data.get("reason")
                if data["kind"] == "heartbeat":
                    evidence["metadata"] = data.get("metadata", {})
                    if "ingress" in data:
                        evidence["ingress"] = {k:v for k,v in data["ingress"].items() if k!="samples"}
                # Obstacle JSON has floating-point seconds; allow <=1us rounding,
                # NOT nearest-frame matching to an unrelated capture.
                for side in ("previous", "next"):
                    stamp = episode[side+"_capture_ns"]
                    c = evidence["capture_ns"]
                    if stamp is not None and c is not None and abs(stamp-c) <= 1000:
                        chains.setdefault(side, []).append(evidence)
                context.append(evidence)
            result = dict(episode, capture_chains=chains, context=context,
                          context_truncated=early_truncated or truncated_until >= start,
                          missing_capture_stages={
                              side: sorted({"/depth_filter_fast", "/obstacle_detector"} -
                                           {e["node"] for e in chains.get(side, []) if e["kind"]=="frame"})
                              for side in ("previous", "next") if episode[side+"_capture_ns"] is not None})
            out.write(json.dumps(result, separators=(",", ":"), allow_nan=False)+"\n")
            written += 1
    return written
