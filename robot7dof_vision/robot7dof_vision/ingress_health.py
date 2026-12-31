"""Bounded, in-process ingress diagnostics; never change image timestamps.

Monotonic time measures callback silence; ROS time measures acquisition age.
A healthy ingress is not proof of a valid 3-D result or safe Planning Scene.
"""
from collections import Counter, defaultdict
import math
from threading import Lock

from robot7dof_bridge.vision_freshness import FUTURE_TOL_S


def capture_reason(stamp, now_ros, limit_s, reserve_s=0.0):
    """Same admission semantics as CaptureGuard, with an explicit reason."""
    if limit_s == 0:
        return "disabled"
    try:
        stamp, now_ros = float(stamp), float(now_ros)
    except (TypeError, ValueError, OverflowError):
        return "invalid_stamp"
    if not all(math.isfinite(v) for v in (stamp, now_ros)) or min(stamp, now_ros) <= 0:
        return "invalid_stamp"
    age = now_ros - stamp
    if age < -FUTURE_TOL_S:
        return "future_stamp"
    if not math.isfinite(reserve_s) or reserve_s < 0:
        return "invalid_budget"
    return "too_old" if max(0.0, age) + reserve_s > limit_s else "accepted"


class IngressHealth:
    """One lock, bounded samples, no ROS/image subscription or IO per frame."""
    def __init__(self, start_mono, silence_s=0.5, recovery_frames=3, sample_cap=256):
        self.start = start_mono
        self.silence_s = silence_s
        self.recovery_frames = recovery_frames
        self.cap = sample_cap
        self.lock = Lock()
        self.last_recv = self.last_stamp = self.last_fresh = self.last_ros = None
        self.streak = 0
        self.counts = Counter()
        self.samples = defaultdict(list)
        self.max_gap_ms = 0.0
        self.last_reason = None
        self.enabled = True

    def _sample(self, key, value):
        if math.isfinite(value):
            if len(self.samples[key]) < self.cap:
                self.samples[key].append(round(value, 3))
            else:
                self.counts["sample_overflow:" + key] += 1

    def observe(self, stamp, now_ros, mono, reason):
        with self.lock:
            self.enabled = reason != "disabled"
            self.counts[reason] += 1
            if math.isfinite(stamp) and stamp > 0 and math.isfinite(now_ros) and now_ros > 0:
                self._sample("signed_age_ms", (now_ros - stamp) * 1000)
            if self.last_recv is not None:
                gap = mono - self.last_recv
                self._sample("callback_interval_ms", gap * 1000)
                if self.last_ros is not None and math.isfinite(now_ros):
                    self._sample("ros_minus_monotonic_step_ms", (now_ros-self.last_ros-gap)*1000)
                self.max_gap_ms = max(self.max_gap_ms, gap * 1000)
                for t in (.25, .5, 1.0):
                    if gap > t:
                        self.counts[f"gap_over_{int(t*1000)}ms"] += 1
                if gap > self.silence_s:
                    self.streak = 0
            self.last_recv = mono
            self.last_ros = now_ros if math.isfinite(now_ros) else None
            advancing = math.isfinite(stamp) and stamp > 0
            if advancing and self.last_stamp is not None:
                dt = stamp - self.last_stamp
                self._sample("capture_interval_ms", dt * 1000)
                if dt <= 0:
                    self.counts["duplicate_stamp" if dt == 0 else "backward_stamp"] += 1
                    advancing = False
            if math.isfinite(stamp) and stamp > 0:
                self.last_stamp = stamp
            if reason == "accepted" and advancing:
                if self.last_fresh is None or mono - self.last_fresh > self.silence_s:
                    self.streak = 0
                self.last_fresh = mono
                self.streak = min(self.recovery_frames, self.streak + 1)
            else:
                self.streak = 0
            self.last_reason = reason

    def snapshot(self, mono):
        """Drain bounded samples; retain cumulative counters and gap maxima."""
        with self.lock:
            since_rx = max(0.0, mono - (self.start if self.last_recv is None else self.last_recv))
            since_fresh = None if self.last_fresh is None else max(0.0, mono - self.last_fresh)
            if not self.enabled:
                state = "disabled"
            elif since_rx > self.silence_s:
                self.streak = 0
                state = "no_input"
            elif self.last_recv is None:
                state = "starting"
            elif since_fresh is None or since_fresh > self.silence_s:
                self.streak = 0
                state = "no_fresh_input"
            elif self.streak < self.recovery_frames:
                state = "recovering"
            else:
                state = "healthy"
            data = dict(state=state, last_reason=self.last_reason, counts=dict(self.counts),
                        samples=dict(self.samples), callback_silence_ms=since_rx*1000,
                        fresh_silence_ms=None if since_fresh is None else since_fresh*1000,
                        max_completed_callback_gap_ms=self.max_gap_ms,
                        recovery_streak=self.streak)
            self.samples.clear()
            return data
