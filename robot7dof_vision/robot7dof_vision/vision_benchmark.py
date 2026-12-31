"""Read-only benchmark: JSONL trace and summary JSON, using stdlib + ROS 2."""
import argparse
from array import array
from itertools import chain
from collections import Counter, defaultdict
from datetime import datetime
from importlib.metadata import PackageNotFoundError, version
import json
import math
import os
from pathlib import Path
import subprocess
import statistics
import threading
import time


def capture_duration(begin, end, seconds):
    # Use the requested interval only when the monotonic deadline was reached.
    return seconds if end >= begin + seconds else max(0., end - begin)


def percentiles(values):
    if not values:
        return None
    a = sorted(values)
    def q(p):
        x = (len(a)-1)*p
        i = int(x)
        return a[i]+(a[min(i+1, len(a)-1)]-a[i])*(x-i)
    return {"n": len(a), "mean": sum(a)/len(a), "std": statistics.pstdev(a), "p50": q(.5),
            "p95": q(.95), "p99": q(.99), "max": a[-1]}


class MinuteWindows:
    """One summary per minute. Attribute a gap to its end, including final silence."""
    RESOURCE_KEYS = ("cpu_pct", "memory_used_mib", "gpu0_memory_mib", "benchmark_rss_mib")

    def __init__(self, expected, span=60):
        self.expected = expected
        self.span = span
        self.rows = defaultdict(Counter)
        self.previous = (0., 0.)

    def target(self, elapsed, count):
        row = self.rows[int(elapsed // self.span)]
        row["targets"] += 1
        row["count_errors"] += int(self.expected is not None and count != self.expected)

    def _gap(self, row, elapsed):
        t, age = self.previous
        peak = age + max(0., elapsed - t) * 1000
        row["peak_ms"] = max(row["peak_ms"], peak)
        row["over_200ms"] += int(peak > 200.)

    def obstacle(self, elapsed, age):
        row = self.rows[int(elapsed // self.span)]
        self._gap(row, elapsed)
        row["obstacles"] += 1
        self.previous = elapsed, age

    def system(self, elapsed, metrics):
        row = self.rows[int(elapsed // self.span)]
        for key in self.RESOURCE_KEYS:
            value = metrics.get(key)
            if isinstance(value, (int, float)) and math.isfinite(value):
                row[key] += value
                row[key + "_n"] += 1

    def finish(self, duration):
        out = []
        for i in range(math.ceil(duration / self.span)):
            row = self.rows[i].copy()
            end = min(duration, (i+1)*self.span)
            if end == duration:
                self._gap(row, end)
            span = end - i*self.span
            data = dict(start_s=i*self.span, duration_s=span, target_hz=row["targets"]/span,
                        obstacle_hz=row["obstacles"]/span, target_count_errors=row["count_errors"],
                        obstacle_peak_ms=row["peak_ms"], intervals_over_200ms=row["over_200ms"])
            for key in self.RESOURCE_KEYS:
                n = row[key + "_n"]
                data[key] = row[key]/n if n else None
            out.append(data)
        return out


class Stream:
    """Metrics are bounded; every event is also retained in the JSONL trace."""
    def __init__(self, limit=200000):
        self.limit = limit
        self.samples = defaultdict(lambda: array("d"))
        self.counts = Counter()
        self.states = Counter()
        self.last_recv = self.last_stamp = self.first_recv = None
        self.n = 0

    def sample(self, name, value):
        if isinstance(value, bool):
            self.states[name + "=" + str(value)] += 1
        elif isinstance(value, (float, int)) and math.isfinite(value):
            arr = self.samples[name]
            if len(arr) < self.limit:
                arr.append(value)
            else:
                self.counts["sample_limit:" + name] += 1

    def event(self, recv, metrics):
        """Count a received event even when it has no acquisition timestamp."""
        self.n += 1
        if self.first_recv is None:
            self.first_recv = recv
        if self.last_recv is not None:
            self.sample("interval_ms", (recv-self.last_recv)*1000)
        self.last_recv = recv
        for name, val in metrics.items():
            self.sample(name, val)

    def frame(self, recv, stamp, now_ns, metrics):
        prev_recv = self.last_recv
        self.event(recv, metrics)
        if prev_recv is not None:
            gap = recv - prev_recv
            for threshold in (0.25, 0.5, 1.0):
                if gap > threshold:
                    self.counts[f"gap_over_{int(threshold * 1000)}ms"] += 1
        if isinstance(stamp, int) and stamp > 0:
            if self.last_stamp is not None:
                if stamp == self.last_stamp:
                    self.counts["duplicate_stamp"] += 1
                elif stamp < self.last_stamp:
                    self.counts["backward_stamp"] += 1
                else:
                    self.sample("capture_interval_ms", (stamp-self.last_stamp)/1e6)
            self.last_stamp = stamp
            age = (now_ns-stamp)/1e6
            if 0 <= age <= 60000:
                self.sample("receive_age_ms", age)
                if age > 500:
                    self.counts["age_over_500ms"] += 1
            else:
                self.counts["invalid_clock_age"] += 1
        else:
            self.counts["missing_stamp"] += 1

    def summary(self, duration, end_recv=None, nominal_hz=None):
        intervals = self.samples.get("interval_ms", [])
        rate = self.n/duration if duration > 0 else None
        observed = ((self.n-1)/(self.last_recv-self.first_recv) if self.n > 1 and self.first_recv is not None and self.last_recv is not None
                    and self.last_recv > self.first_recv else None)
        jitter = None
        if intervals and nominal_hz:
            jitter = percentiles([abs(v-1000/nominal_hz) for v in intervals])
        return {"frames": self.n, "window_hz": rate, "active_hz": observed,
                "last_output_age_s": None if self.last_recv is None or end_recv is None else max(0, end_recv-self.last_recv),
                "nominal_hz": nominal_hz, "jitter_from_nominal_ms": jitter,
                "metrics": {k: percentiles(v) for k,v in self.samples.items()},
                "counts": dict(self.counts), "states": dict(self.states)}


def finalize_obstacle_trace(trace, stream, duration, out):
    """Keep diagnostic evidence even for total silence or invalid capture clocks.
    The integration gate remains unchanged; incomplete evidence cannot PASS.
    """
    from .vision_diagnostics import write_peak_episodes
    count = stream.n if stream is not None else 0
    valid = len(stream.samples.get("receive_age_ms", [])) if stream is not None else 0
    stamp_errors = sum(stream.counts[k] for k in (
        "missing_stamp", "duplicate_stamp", "backward_stamp", "invalid_clock_age"
    )) if stream is not None else 0
    coverage = trace.prev is not None and count > 0 and valid == count and stamp_errors == 0
    if trace.prev is None:
        # No valid observation at all. The interval is an observed silence,
        # not the measured capture age of any actual obstacle message.
        trace.update(duration)
    observed_trace = trace.finish(duration)
    details = dict(file="obstacle_peak_episodes.jsonl", count=0, complete=False,
                   valid_capture_coverage=coverage, received_results=count,
                   valid_age_samples=valid, stamp_errors=stamp_errors)
    try:
        n = write_peak_episodes(out/"events.jsonl", out/details["file"], trace.violations)
        details.update(count=n, complete=coverage and n == trace.exceeded)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        details["error"] = str(exc)
    return observed_trace if coverage else None, details


def motion_metrics(items):
    speeds = []
    invalid = False
    for item in items:
        if not item.get("is_moving") or item.get("occluded"):
            continue
        v = item.get("vel_world_mps")
        if (not isinstance(v, list) or len(v) != 3 or
                not all(type(c) in (float, int) and math.isfinite(c) for c in v) or
                not 0 < math.hypot(*v) < math.inf):
            invalid = True
            continue
        speeds.append(math.hypot(*v))
    return dict(visible_moving=len(speeds), invalid_motion=invalid,
                max_visible_speed_mps=max(speeds, default=None))


def integration_checks(streams, duration, end, *, expect_yolo, expect_obstacles, camera_only,
                       interrupted=False, errors=False, dynamic=False, expected_targets=None, minute_windows=None):
    """Single stationary target, optionally with moving obstacles, not a motion-safety certificate."""
    checks = {}
    def chk(key, value, limit, predicate):
        checks[key] = dict(value=value, limit=limit, passed=value is not None and bool(predicate(value, limit)))
    def metrics(topic, prefix, hz, age_limit):
        s = streams.get(topic)
        chk(prefix+"_hz", s.n/duration if s and duration > 0 else None, hz, lambda a,b: a>=b)
        samples = s.samples if s else {}
        # Prefer the oldest contributing capture; receive_age is a legacy fallback.
        ages = samples.get("oldest_capture_age_ms") or samples.get("receive_age_ms") or []
        chk(prefix+"_p95_age_ms", percentiles(ages)["p95"] if ages else None, age_limit, lambda a,b:a<=b)
        chk(prefix+"_age_sample_fraction", len(ages)/s.n if s and s.n else None, 1., lambda a,b:a>=b)
        chk(prefix+"_world_tf_fraction", s.states.get("world_tf=True",0)/s.n if s and s.n else None,
            1., lambda a,b:a>=b)
        gaps = list(samples.get("interval_ms", []))
        if s and s.first_recv is not None and s.last_recv is not None:
            gaps += [max(0, s.first_recv-(end-duration))*1000, max(0, end-s.last_recv)*1000]
        chk(prefix+"_max_gap_ms", max(gaps) if gaps else None, 500, lambda a,b:a<=b)
        return s
    if expect_yolo:
        s = metrics("/targets/json", "target", 12, 250)
        if expected_targets is not None:
            counts = s.samples.get("objects", []) if s else []
            valid = s and s.n and len(counts) == s.n
            chk("exact_target_count_fraction",
                sum(n == expected_targets for n in counts)/s.n if valid else None, 1., lambda a,b:a==b)
        for field in ("stable", "graspable"):
            values = s.samples.get(field, []) if s else []
            chk("target_"+field+"_fraction", sum(v>=1 for v in values)/s.n if s and s.n else None,
                .99, lambda a,b:a>=b)
        y = streams.get("/yolo_detector")
        chk("yolo_depth_available_fraction", y.states.get("depth_available=True",0)/y.n if y and y.n else None,
            .99, lambda a,b:a>=b)
    if expect_obstacles:
        obs = metrics("/obstacles/json", "obstacle", 25, 100)
        # Age of the last available observation immediately BEFORE the
        # next one arrives, including the final silence. Start with the
        # wait for the first sample since pre-window history is unknown.
        ages = obs.samples.get("receive_age_ms", []) if obs else []
        intervals = obs.samples.get("interval_ms", []) if obs else []
        peak = None
        if obs and obs.n and len(ages) == obs.n and len(intervals) == obs.n - 1:
            waits = chain(intervals, (max(0., end-obs.last_recv)*1000,))
            peak = max((obs.first_recv-end+duration)*1000,
                       max(age+wait for age, wait in zip(ages, waits)))
        chk("obstacle_peak_age_ms", peak, 200, lambda a,b:a<=b)
        invalid = sum(obs.counts[k] for k in ("missing_stamp", "duplicate_stamp",
                      "backward_stamp", "invalid_clock_age")) if obs and obs.n else None
        chk("obstacle_stamp_errors", invalid, 0, lambda a,b:a==b)
        if dynamic:
            moving = obs.samples.get("visible_moving", []) if obs else []
            chk("visible_motion_frames", sum(v>0 for v in moving), 30, lambda a,b:a>=b)
            chk("invalid_motion_frames", obs.states["invalid_motion=True"] if obs and obs.n else None,
                0, lambda a,b:a==b)
        if not camera_only:
            s=streams.get("/vision_scene_sync/status")
            chk("scene_ok_fraction", s.states.get("ok=True",0)/s.n if s and s.n else None, 1., lambda a,b:a>=b)
            chk("scene_status_hz", s.n/duration if s and duration>0 else None, 4., lambda a,b:a>=b)
            gaps=list(s.samples.get("interval_ms",[])) if s else []
            if s and s.first_recv is not None and s.last_recv is not None:
                gaps += [max(0,s.first_recv-(end-duration))*1000,max(0,end-s.last_recv)*1000]
            chk("scene_status_max_gap_ms",max(gaps) if gaps else None,500,lambda a,b:a<=b)
            o=streams.get("/obstacle_detector")
            chk("robot_tf_complete_fraction", o.states.get("robot_tf_complete=True",0)/o.n if o and o.n else None,
                1., lambda a,b:a>=b)
    if minute_windows is not None:
        full = [w for w in minute_windows if w["duration_s"] == 60]
        chk("full_minute_count", len(full), int(duration//60), lambda a,b:a==b and a>=5)
        for field, limit in (("target_hz", 12.), ("obstacle_hz", 25.)):
            chk("min_minute_"+field, min((w[field] for w in full), default=None), limit, lambda a,b:a>=b)
    system=streams.get("system")
    cpu=system.samples.get("cpu_pct",[]) if system else []
    chk("cpu_mean_pct", statistics.mean(cpu) if cpu else None, 65, lambda a,b:a<=b)
    chk("duration_s", duration, 300, lambda a,b:a>=b)
    chk("interrupted", int(interrupted), 0, lambda a,b:a==b)
    chk("benchmark_errors", int(bool(errors)), 0, lambda a,b:a==b)
    return dict(profile="dynamic_obstacles" if dynamic else "stationary_single_target", passed=all(x["passed"] for x in checks.values()), checks=checks)


def network_snapshot(proc="/proc"):
    """System-wide UDP errors and socket buffer settings; not DDS attribution."""
    result={}
    try:
        lines=(Path(proc)/"net/snmp").read_text().splitlines()
        udp=[line.split()[1:] for line in lines if line.startswith("Udp:")]
        if len(udp)==2:
            result["udp"]={k:int(v) for k,v in zip(*udp)}
    except (OSError, ValueError):
        pass
    for k in ("rmem_max", "wmem_max", "rmem_default", "wmem_default"):
        try:
            result[k]=int((Path(proc)/"sys/net/core"/k).read_text())
        except (OSError, ValueError):
            pass
    return result


def network_delta(first, last):
    a,b=first.get("udp",{}),last.get("udp",{})
    return {k:b[k]-a[k] for k in a.keys() & b.keys() if b[k]>=a[k]}


class Counters:
    def __init__(self):
        self.sessions = {}

    def observe(self, node, session, seq, counts):
        entry = self.sessions.setdefault((node, session), {"first": dict(counts), "last": dict(counts),
                                        "seq_min": seq, "seq_max": seq, "received": 0})
        entry["seq_min"] = min(entry["seq_min"], seq)
        entry["seq_max"] = max(entry["seq_max"], seq)
        entry["received"] += 1
        for k,v in counts.items():
            entry["last"][k] = max(v, entry["last"].get(k, 0))

    def summary(self):
        return [{"node": node, "session": session, "counter_delta": {
            k: v-e["first"].get(k,0) for k,v in e["last"].items()},
            "telemetry_seq_gap_estimate": max(0,e["seq_max"]-e["seq_min"]+1-e["received"])}
            for (node,session),e in self.sessions.items()]


def proc_snapshot(previous):
    try:
        with open("/proc/stat") as f:
            cpu = list(map(int, f.readline().split()[1:9]))
        total, idle = sum(cpu), cpu[3]+cpu[4]
        with open("/proc/meminfo") as f:
            mem = {line.split(":")[0]: int(line.split()[1]) for line in f if len(line.split()) >= 2}
        result = {"memory_used_mib": (mem["MemTotal"]-mem["MemAvailable"])/1024}
        if previous and total > previous[0]:
            result["cpu_pct"] = 100*(1-(idle-previous[1])/(total-previous[0]))
        return (total,idle), result
    except (OSError, ValueError, KeyError, IndexError):
        return previous, {}



def process_stat(text):
    """Parse /proc/PID/stat; comm can contain spaces and parentheses."""
    left, right = text.index("("), text.rindex(")")
    pid = int(text[:left].strip())
    fields = text[right+1:].split()  # starts at field 3 (state)
    return (pid, int(fields[19])), {
        "name": text[left+1:right],
        "ticks": int(fields[11])+int(fields[12]),
        "threads": int(fields[17]),
        "rss_pages": int(fields[21]),
    }


def process_snapshot(proc="/proc"):
    """Best-effort snapshot; disappearing processes are normal."""
    result = {}
    try:
        for path in Path(proc).iterdir():
            if not path.name.isdigit():
                continue
            try:
                key, info = process_stat((path/"stat").read_text())
                # Identify e.g. depth_filter_fast without collecting full argv.
                try:
                    for arg in (path/"cmdline").read_bytes().split(b"\0"):
                        if arg.startswith(b"__node:="):
                            node_name = arg[len(b"__node:="):].decode("ascii")
                            if node_name and len(node_name) <= 128 and all(c.isalnum() or c == "_" for c in node_name):
                                info["name"] += ":" + node_name
                            break
                except (OSError, UnicodeError):
                    pass
                result[key] = info
            except (OSError, ValueError, IndexError, UnicodeError):
                continue
    except OSError:
        pass
    return result


def process_delta(previous, current, elapsed, tick_hz, page_size):
    """CPU percent on ONE logical core; a multithreaded process may exceed 100."""
    if elapsed <= 0 or tick_hz <= 0:
        return []
    rows = []
    for key, info in current.items():
        old = previous.get(key)
        if old is None or info["ticks"] < old["ticks"]:
            continue  # new PID/session or invalid counters
        rows.append({"pid": key[0], "start_ticks": key[1], "name": info["name"],
                     "cpu_core_pct": 100*(info["ticks"]-old["ticks"])/(tick_hz*elapsed),
                     "rss_mib": max(0, info["rss_pages"])*page_size/1048576,
                     "threads": info["threads"]})
    return rows


class ProcessStats:
    def __init__(self):
        self.items = {}

    def update(self, rows):
        for row in rows:
            key = (row["pid"], row["start_ticks"])
            name, stream = self.items.setdefault(key, (row["name"], Stream()))
            for metric in ("cpu_core_pct", "rss_mib", "threads"):
                stream.sample(metric, row[metric])

    def summary(self):
        out = [{"pid": pid, "start_ticks": start, "name": name,
                **{metric: percentiles(values) for metric, values in stream.samples.items()},
                "sample_limits": dict(stream.counts)}
               for (pid, start), (name, stream) in self.items.items()]
        return sorted(out, key=lambda x: x["cpu_core_pct"]["mean"], reverse=True)


class Resources:
    def __init__(self, gpu, processes=False):
        self.stop = threading.Event()
        self.latest = (0, {}, [], None)
        self.gpu = gpu
        self.processes = processes
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        prev = None
        previous_processes, previous_time = {}, None
        tick_hz, page_size = os.sysconf("SC_CLK_TCK"), os.sysconf("SC_PAGE_SIZE")
        seq = 0
        while not self.stop.is_set():
            prev, result = proc_snapshot(prev)
            rows = []
            sockets = None
            if self.processes:
                from .transport_probe import udp_snapshot, socket_limits
                current_time = time.monotonic()
                current_processes = process_snapshot()
                snapshot = udp_snapshot(current_processes)
                sockets = (current_time, snapshot, socket_limits() if seq % 10 == 0 else {})
                if previous_time is not None:
                    rows = process_delta(previous_processes, current_processes,
                                         current_time-previous_time, tick_hz, page_size)
                previous_processes, previous_time = current_processes, current_time
            if self.gpu:
                try:
                    s = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total",
                                        "--format=csv,noheader,nounits"], capture_output=True, text=True,
                                       timeout=1.5, check=True)
                    for i, line in enumerate(s.stdout.splitlines()):
                        a,b,c = map(float,line.split(","))
                        result.update({f"gpu{i}_pct":a,f"gpu{i}_memory_mib":b,f"gpu{i}_total_mib":c})
                except (OSError, ValueError, subprocess.SubprocessError):
                    result["gpu_sample_failed"] = True
            seq += 1
            self.latest = (seq, result, rows, sockets)
            self.stop.wait(1.0)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import Image
    from .perf_probe import stamp_ns

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seconds", type=float, default=60)
    p.add_argument("--warmup", type=float, default=5)
    p.add_argument("--out", default=str(Path.home()/"vision_bench"/datetime.now().strftime("%Y%m%d_%H%M%S_%f")))
    p.add_argument("--label", default="")
    p.add_argument("--gpu", action="store_true")
    p.add_argument("--minute-gates", action="store_true", help="Require >=12 target Hz and >=25 obstacle Hz in each complete minute.")
    p.add_argument("--processes", action="store_true", help="Sample Linux process CPU, RSS and threads once per resource interval.")
    p.add_argument("--images", action="store_true", help="Active image subscriptions add DDS load and may wake idle lanes.")
    p.add_argument("--expected-targets", type=int, default=None,
                   help="Require this many entries per target message, including held entries.")
    p.add_argument("--expect-yolo", action="store_true")
    p.add_argument("--dynamic-obstacles", action="store_true", help="Check motion evidence and peak age.")
    p.add_argument("--expect-obstacles", action="store_true")
    p.add_argument("--camera-only", action="store_true", help="Do not require Planning Scene sync status for camera-only benchmarks.")
    a, ros_args = p.parse_known_args(args)
    if a.expected_targets is not None and (a.expected_targets < 1 or not a.expect_yolo
                                           or not a.expect_obstacles or a.camera_only):
        p.error("--expected-targets requires a positive count and a full YOLO + obstacle benchmark")
    if a.minute_gates and (not a.expect_yolo or not a.expect_obstacles or a.camera_only or a.seconds < 300):
        p.error("--minute-gates requires a full benchmark of at least 300 seconds")
    if a.dynamic_obstacles and not a.expect_obstacles:
        p.error("--dynamic-obstacles requires --expect-obstacles")
    if not math.isfinite(a.seconds) or not math.isfinite(a.warmup) or a.seconds <= 0 or a.warmup < 0:
        p.error("seconds > 0 and warmup >= 0 must be finite")
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=False)
    streams = defaultdict(Stream)
    counters = Counters()
    ingress_counters = Counters()
    ingress_streams = defaultdict(Stream)
    ingress_latest = {}
    net_initial = None
    rclpy.init(args=ros_args)
    node = Node("vision_benchmark")
    resource = Resources(a.gpu, a.processes)
    from .transport_probe import SocketStats
    socket_stats = SocketStats()
    process_stats = ProcessStats()
    last_resource_seq = 0
    begin = time.monotonic()+a.warmup
    deadline = begin+a.seconds
    log = (out/"events.jsonl").open("w", encoding="utf-8")
    errors = Counter()
    from .vision_diagnostics import Tracks, depth_rates, SceneEvidence, PeakTrace
    evidence, trace = SceneEvidence(), PeakTrace()
    windows = MinuteWindows(a.expected_targets)
    short_windows = MinuteWindows(a.expected_targets, span=10)
    tracks = Tracks()
    node_metadata = {}
    nominals = {"/color_enhance":30, "/depth_filter_fast":30, "/yolo_detector":15,
                "/obstacle_detector":30, "/targets/json":15, "/obstacles/json":30}
    def active(t):
        return begin <= t < deadline
    def emit(source, d, t, **extra):
        log.write(json.dumps({"elapsed_s": t-begin, "source":source, "data":d, **extra}, ensure_ascii=False,
                             separators=(",",":"), allow_nan=False)+"\n")
    def on_perf(msg):
        t = time.monotonic()
        if not active(t):
            return
        try:
            d = json.loads(msg.data)
            name = d["node"]
            counters.observe(name,d["session"],int(d["seq"]),d["counts"])
            if d.get("metadata"):
                node_metadata[name] = d["metadata"]
            emit(name,d,t)
            if "ingress" in d:
                h=d["ingress"]
                ingress_latest[name]={k:v for k,v in h.items() if k!="samples"}
                # Counter baselines per session; first heartbeat window can overlap warmup.
                ingress_counters.observe(name,d["session"],int(d["seq"]),h["counts"])
                stream=ingress_streams[name]
                stream.event(t, {"callback_silence_ms":h["callback_silence_ms"],
                                 "fresh_silence_ms":h["fresh_silence_ms"],
                                 "recovery_streak":h["recovery_streak"]})
                stream.states["health="+h["state"]]+=1
                for key,values in h["samples"].items():
                    for v in values:
                        stream.sample(key,v)
            if d["kind"] == "frame":
                m = dict(d["metrics"])
                if d["capture_ns"] > 0:
                    age = (d["publish_ns"]-d["capture_ns"])/1e6
                    if 0 <= age <= 60000:
                        m["publish_age_ms"] = age
                streams[name].frame(t,d["capture_ns"],node.get_clock().now().nanoseconds,m)
                trace.stage(t-begin, name, m)
        except (ValueError, TypeError, KeyError, OverflowError, AttributeError):
            errors["invalid_perf"] += 1
    def on_result(msg, topic):
        t = time.monotonic()
        if not active(t):
            return
        try:
            received_ns = node.get_clock().now().nanoseconds
            d=json.loads(msg.data)
            if topic == "/vision_scene_sync/status":
                m={"ok":bool(d.get("ok")), "scene_ok":bool(d.get("scene_ok")), "reported_age_s":d.get("age_s"),
                   "applied_capture_age_s":d.get("applied_capture_age_s"), "fresh_limit_s":d.get("fresh_s")}
                stamp=None
            elif topic.endswith("/status"):
                m={k:v for k,v in d.items() if isinstance(v,(int,float,bool))}
                stamp=None
            else:
                items=d.get("targets" if topic=="/targets/json" else "obstacles",[])
                m={"objects":len(items),"world_tf":bool(d.get("world_frame"))}
                if topic=="/targets/json":
                    m.update(stable=sum(bool(x.get("stable")) for x in items),
                             graspable=sum(bool(x.get("graspable")) for x in items),
                             depth_only=sum(x.get("pose_src")=="depth" for x in items))
                    if len(items)==1 and items[0].get("ok"):
                        x=items[0]
                        for k,v in zip(("single_x_mm","single_y_mm","single_z_mm"),x.get("center_world_mm",[])):
                            m[k]=v
                        m["single_yaw_deg"]=x.get("yaw_world_deg")
                        m["single_valid_pct"]=x.get("valid_pct")
                else:
                    m["occluded"]=sum(bool(x.get("occluded")) for x in items)
                    m["moving"]=sum(bool(x.get("is_moving")) for x in items)
                    m.update(motion_metrics(items))
                    tracks.observe(items, float(d.get("stamp", 0)))
                stamp=int(float(d.get("stamp",0))*1e9)
                if "capture_stamp" in d:
                    oldest_ns = int(float(d["capture_stamp"])*1e9)
                    if oldest_ns > 0:
                        age = (received_ns-oldest_ns)/1e6
                        if 0 <= age <= 60000:
                            m["oldest_capture_age_ms"] = age
            if topic == "/targets/json":
                windows.target(t-begin, len(items))
                short_windows.target(t-begin, len(items))
            emit(topic,d,t,received_ns=received_ns)
            if stamp is None:
                streams[topic].event(t, m)
            else:
                streams[topic].frame(t,stamp,received_ns,m)
                if topic == "/targets/json":
                    for key, value in evidence.target_frame(items, t-begin).items():
                        streams[topic].sample(key, value)
                if topic == "/obstacles/json" and stamp > 0 and 0 <= received_ns - stamp <= 60000000000:
                    windows.obstacle(t-begin, (received_ns-stamp)/1e6)
                    short_windows.obstacle(t-begin, (received_ns-stamp)/1e6)
                    trace.update(t-begin, (received_ns-stamp)/1e6, stamp)
                    evidence.obstacles(items, float(d.get("stamp", 0)), t-begin)
        except (ValueError, TypeError, KeyError, OverflowError, AttributeError):
            errors["invalid_result:"+topic] += 1
    def on_image(msg, topic):
        t=time.monotonic()
        if active(t):
            m={"width":msg.width,"height":msg.height,"bytes":len(msg.data)}
            st=stamp_ns(msg.header)
            streams[topic].frame(t,st,node.get_clock().now().nanoseconds,m)
            emit(topic,{"capture_ns":st,**m},t)
    subs=[node.create_subscription(String,"/vision/performance",on_perf,qos_profile_sensor_data)]
    topics=["/targets/json","/obstacles/json","/vision_scene_sync/status","/depth_filter/status","/depth_filter_fast/status"]
    for topic in topics:
        subs.append(node.create_subscription(String,topic,lambda msg,t=topic:on_result(msg,t),qos_profile_sensor_data))
    if a.images:
        for topic in ("/camera/color/image_raw","/camera/depth/image_raw","/camera/color_enhanced/image_raw",
                      "/camera/depth_filtered/image_raw","/camera/depth_fast/image_raw"):
            subs.append(node.create_subscription(Image,topic,lambda msg,t=topic:on_image(msg,t),qos_profile_sensor_data))
    def system_sample():
        nonlocal last_resource_seq, net_initial
        t=time.monotonic()
        seq,d,rows,sockets=resource.latest
        if active(t) and seq != last_resource_seq:
            if net_initial is None:
                net_initial = network_snapshot()
            last_resource_seq = seq
            emit("system",d,t)
            streams["system"].event(t,d)
            rss = next((r["rss_mib"] for r in rows if r["pid"] == os.getpid()), None) if a.processes else None
            windows.system(t-begin, dict(d, benchmark_rss_mib=rss))
            short_windows.system(t-begin, dict(d, benchmark_rss_mib=rss))
            if a.processes:
                emit("processes",rows,t)
                process_stats.update(rows)
                if sockets and active(sockets[0]):
                    interval = socket_stats.update(*sockets)
                    emit("udp_sockets", {"sample_elapsed_s": sockets[0]-begin,
                                         "sockets": interval}, t)
    timer=node.create_timer(1.0,system_sample)
    print(f"Benchmark {a.label}: warmup {a.warmup}s, capture {a.seconds}s -> {out}",flush=True)
    interrupted=False
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.1)
    except KeyboardInterrupt:
        interrupted=True
    finally:
        end=min(time.monotonic(),deadline)
        duration=capture_duration(begin, end, a.seconds)
        resource.stop.set()
        resource.thread.join(timeout=2)
        log.close()
        expected=[]
        if a.expect_yolo: expected += ["/yolo_detector","/targets/json"]
        if a.expect_obstacles:
            expected += ["/obstacle_detector", "/obstacles/json"]
            if not a.camera_only:
                expected.append("/vision_scene_sync/status")
        try:
            package_version = version("robot7dof-vision")
        except PackageNotFoundError:
            package_version = None
        net_final=network_snapshot()
        checks=integration_checks(streams,duration,end,expect_yolo=a.expect_yolo,expect_obstacles=a.expect_obstacles,
                                  camera_only=a.camera_only,interrupted=interrupted,errors=errors, dynamic=a.dynamic_obstacles, expected_targets=a.expected_targets,
                                  minute_windows=windows.finish(duration) if a.minute_gates else None) if a.dynamic_obstacles or (a.expect_yolo and a.expect_obstacles and not a.camera_only) else None
        report={"schema":1,"result_age_clock":"callback_entry","vision_package_version":package_version,"camera_only":a.camera_only,"label":a.label,"duration_s":duration,"interrupted":interrupted,
                "active_image_probe":a.images,"errors":dict(errors),
                "missing_expected":[s for s in expected if streams[s].n==0],
                "streams":{k:v.summary(duration,end,nominals.get(k)) for k,v in streams.items()},
                "node_counters":counters.summary(),"node_metadata":node_metadata,
                "ingress_health":{"streams":{k:v.summary(duration,end) for k,v in ingress_streams.items()},
                                  "counter_deltas":[{k:v for k,v in row.items() if k!="telemetry_seq_gap_estimate"}
                                                    for row in ingress_counters.summary()],
                                  "latest":ingress_latest},
                "network":{"initial":net_initial,"final":net_final,
                           "udp_delta":network_delta(net_initial or {},net_final),
                           "rmw_implementation":os.environ.get("RMW_IMPLEMENTATION"),
                           "ros_domain_id":os.environ.get("ROS_DOMAIN_ID")},
                "integration_checks":checks,
                "process_probe":a.processes, "linux_logical_cpus":os.cpu_count(),
                "processes":process_stats.summary()}
        if a.processes:
            report["network"]["udp_sockets"] = socket_stats.summary()
        report["tracking"] = tracks.summary()
        report["minute_windows"] = windows.finish(duration)
        report["short_windows"] = short_windows.finish(duration)
        report["minute_gates"] = a.minute_gates
        report["expected_targets"] = a.expected_targets
        report["scene_evidence"] = evidence.summary()
        obs = streams.get("/obstacles/json")
        report["obstacle_peak_trace"] = None
        if a.expect_obstacles or obs is not None:
            report["obstacle_peak_trace"], report["obstacle_peak_episodes"] = finalize_obstacle_trace(
                trace, obs, duration, out)
        report["depth_rates"] = depth_rates(ingress_streams, report["streams"])
        (out/"summary.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
        print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
