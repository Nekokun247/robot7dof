"""ROS-independent capture cadence and bounded RGB-D pairing.

Capture timestamps govern rate selection; monotonic time governs queue age.
Never use wall-clock arrival jitter to decide which 30 Hz depth frames to keep.
"""
from collections import deque
import threading
import time


class CaptureRateGate:
    """Phase-based nominal rate limit with a small early-frame tolerance.

    No accumulating callback-time drift; a large gap starts a new phase.
    A valid stamp is consumed once, even if the rate limiter skips it.
    Unstamped frames fall back to monotonic arrival time.
    """
    def __init__(self, *, adaptive=False):
        self.adaptive = adaptive
        self.last_stamp = None
        self.due = None
        self.mode = None
        self.rate = None
        self.last_admitted = None
        self.forced = False
        self.deferred = False

    def check(self, stamp, now, rate_hz, *, max_wait_s=None, defer=False):
        self.forced = False
        stamped = stamp > 0.0
        if stamped and self.last_stamp is not None:
            if stamp == self.last_stamp:
                return "duplicate_skip"
            if stamp < self.last_stamp:
                if self.last_stamp - stamp <= 1.0:
                    return "backward_skip"
                self.due = None  # camera/clock epoch changed
                self.last_admitted = None
                self.deferred = False
        if stamped:
            self.last_stamp = stamp
        t = stamp if stamped else now
        if self.mode != stamped:
            self.due = None
            self.last_admitted = None
            self.deferred = False
        elif self.rate != rate_hz and self.due is not None:
            if self.adaptive and rate_hz > 0:
                # Retain the unspent fraction of the previous period. Resetting
                # on every budget change would admit bursts into the HD lane.
                if self.rate > 0:
                    self.due = t + (self.due - t) * (self.rate / rate_hz)
                else:
                    self.due += 1.0 / rate_hz
            else:
                self.due = None
        self.mode, self.rate = stamped, rate_hz
        if rate_hz <= 0.0:
            self.due = t
            self.deferred = False
            self.last_admitted = now
            return None
        period = 1.0 / rate_hz
        # An advisory stall may delay an otherwise eligible HD frame, but
        # does not consume its phase or refresh last_admitted. Always permit
        # initial/epoch frames and stop delaying at the existing cadence bound.
        if (defer and max_wait_s is not None and self.last_admitted is not None
                and 0 <= now - self.last_admitted < max(max_wait_s, period)
                and (self.due is None or t + .15 * period >= self.due)):
            self.deferred = True
            return "hd_fast_stall_skip"
        if self.due is None or t >= self.due + period:
            self.due = t + period
            self.deferred = False
            self.last_admitted = now
            return None
        if t + 0.15 * period < self.due:
            # A changing pressure ceiling must not postpone every due frame.
            # Respect the current rate and the operator ceiling, then reset phase.
            if (max_wait_s is not None and self.last_admitted is not None
                    and now - self.last_admitted >= max(max_wait_s, period)):
                self.due = t + period
                self.deferred = False
                self.last_admitted = now
                self.forced = True
                return None
            return "rate_skip"
        self.due = t + period if self.deferred else self.due + period
        self.deferred = False
        self.last_admitted = now
        return None


class InferencePacer:
    """Recover at most 1/4 period of jitter after waiting for a pair."""
    def __init__(self):
        self.due = self.rate = self.last = None

    def remaining(self, now, rate):
        if rate <= 0 or self.last is None:
            return 0.
        due = self.due if rate == self.rate else self.last + 1. / rate
        return max(0., due - now)

    def started(self, now, rate, paired):
        if rate > 0:
            period = 1. / rate
            start = now
            if paired and self.rate == rate and self.due is not None:
                start = max(self.due, now - .25 * period)
            self.due = start + period
        else:
            self.due = None
        self.last, self.rate = now, rate


class FramePairer:
    """Newest available matched depth/color pair, each color used at most once.

    Keep the original nearest-stamp and grace-window semantics. Do not drain a
    backlog of old depth frames; depth queue age is measured from reception,
    independently of camera/ROS clock alignment.
    """
    def __init__(self, n_color=24, alive_s=0.7, grace_s=0.1,
                 clock=time.monotonic, max_queue_s=0.25, count=None, preferred_dt_s=None, deadline_wait=False):
        self.cond = threading.Condition()
        self.colors = deque(maxlen=n_color)  # stamp, reception, message
        self.depths = deque(maxlen=8)
        self.t_depth = -1e9
        self.alive_s, self.grace_s, self.clock = float(alive_s), float(grace_s), clock
        self.max_queue_s = max_queue_s
        # None preserves v0.4.2 pairing for diagnostics and older callers.
        self.preferred_dt_s = preferred_dt_s
        self.deadline_wait = deadline_wait and preferred_dt_s is not None
        self.count = count or (lambda key: None)
        self._last_color = -float("inf")
        self._last_color_in = None
        self._last_depth_in = None
        self.last_wait_ms = None

    def _reset(self):
        self.colors.clear()
        self.depths.clear()
        self._last_color = -float("inf")
        self._last_color_in = self._last_depth_in = None
        self.t_depth = -1e9
        self.count("pair_clock_reset")

    def _accept(self, stamp, last, stream):
        if last is not None and stamp <= last:
            if stamp == last:
                self.count("pair_duplicate_" + stream)
                return False
            if last - stamp < 1.0:
                self.count("pair_backward_" + stream)
                return False
            self._reset()
        return True

    def add_color(self, stamp, msg):
        with self.cond:
            if not self._accept(stamp, self._last_color_in, "color"):
                return
            self._last_color_in = stamp
            self.colors.append((stamp, self.clock(), msg))
            self.cond.notify_all()

    def add_depth(self, stamp, msg):
        with self.cond:
            if not self._accept(stamp, self._last_depth_in, "depth"):
                return
            self._last_depth_in = stamp
            self.t_depth = self.clock()
            if len(self.depths) == self.depths.maxlen:
                self.count("pair_superseded_depth")
            self.depths.append((stamp, self.t_depth, msg))
            self.cond.notify_all()

    def _match(self, max_dt_s, now):
        while self.depths and now - self.depths[0][1] > self.max_queue_s:
            self.depths.popleft()
            self.count("pair_stale_depth")
        if self.preferred_dt_s is not None:
            return self._match_ready(max_dt_s, now)
        for i in range(len(self.depths) - 1, -1, -1):
            td, t_in, dmsg = self.depths[i]
            if not self.colors or (self.colors[-1][0] < td - 1e-4 and now - t_in < self.grace_s):
                continue
            tc, _, cmsg = min(self.colors, key=lambda c: abs(c[0] - td))
            if tc <= self._last_color:
                # A depth frame may arrive after a color-only result, or two
                # depths may choose the same color. Wait for a new color only
                # within grace; never relabel an older pose with a new stamp.
                if now - t_in < self.grace_s:
                    continue
                for _ in range(i):
                    self.depths.popleft()
                    self.count("pair_superseded_depth")
                self.depths.popleft()
                self.count("pair_reused_color_skip")
                return None
            for _ in range(i):
                self.depths.popleft()
                self.count("pair_superseded_depth")
            self.depths.popleft()
            if abs(tc - td) <= max_dt_s:
                self._last_color = tc
                self.last_wait_ms = max(0.0, now - t_in) * 1000
                return cmsg, dmsg
            self.count("pair_no_match")
            return None
        return None

    def _match_ready(self, max_dt_s, now):
        """Choose the newest ready pair, without head-of-line blocking.

        Prefer a near-synchronous pair immediately. If the newest available
        color precedes depth by more than the preferred skew, allow a short
        grace for a better color. An unmatched newer depth must not discard
        an older valid pair. All selected stamps are strictly increasing.
        """
        pref = min(max_dt_s, self.preferred_dt_s)
        # Consumed colors can never be chosen again. Unlike a reception-age
        # gate, keep recent capture history for slow depth registration.
        while self.colors and self.colors[0][0] <= self._last_color:
            self.colors.popleft()
        rejected = []
        ready = []
        for i in range(len(self.depths) - 1, -1, -1):
            td, arrived, dm = self.depths[i]
            if not self.colors:
                if now - arrived >= self.grace_s:
                    rejected.append((i, "pair_no_match"))
                continue
            tc, _, cm = min(self.colors, key=lambda c: abs(c[0] - td))
            skew = abs(tc - td)
            # Only shorten the wait for a usable color within one 30 Hz frame.
            grace = self.grace_s
            if self.deadline_wait and skew <= min(max_dt_s, 1/30):
                grace = min(grace, .015)
            waiting = self.colors[-1][0] < td and now - arrived < grace
            if skew <= pref or (skew <= max_dt_s and not waiting):
                ready.append((i, tc, cm, dm, arrived, skew))
            elif not waiting and (self.colors[-1][0] >= td or now - arrived >= self.grace_s):
                rejected.append((i, "pair_no_match"))
        if ready:
            # Prefer a near-synchronous pair over a newer poorly matched one.
            i, tc, cm, dm, arrived, skew = next(
                (r for r in ready if r[5] <= pref), ready[0])
            # Reject expired newer depths only; older pending work is
            # superseded by the selected capture. Retain newer unready ones.
            for j, reason in rejected:  # descending indices
                if j > i:
                    del self.depths[j]
                    self.count(reason)
            for _ in range(i):
                self.depths.popleft()
                self.count("pair_superseded_depth")
            self.depths.popleft()
            self._last_color = tc
            self.last_wait_ms = max(0.0, now - arrived) * 1000
            if skew > pref:
                self.count("pair_relaxed_skew")
            return cm, dm
        for i, reason in rejected:
            del self.depths[i]
            self.count(reason)
        return None

    def next(self, max_dt_s, timeout_s=0.5):
        t_end = self.clock() + timeout_s
        with self.cond:
            while True:
                now = self.clock()
                pair = self._match(max_dt_s, now)
                if pair is not None:
                    return pair
                if now - self.t_depth > self.alive_s and self.colors:
                    tc, arrived, cmsg = self.colors[-1]
                    if tc > self._last_color and now - arrived <= self.max_queue_s:
                        self._last_color = tc
                        self.last_wait_ms = max(0.0, now - arrived) * 1000
                        return cmsg, None
                if now >= t_end:
                    return None
                delay = min(t_end - now, 0.05)
                if self.deadline_wait:
                    # A condition notification is not guaranteed at grace expiry.
                    for _, arrived, _ in self.depths:
                        for limit in (min(.015, self.grace_s), self.grace_s):
                            remaining = limit - (now - arrived)
                            if remaining > 0:
                                delay = min(delay, remaining)
                self.cond.wait(delay)


class LatestSlot:
    """Bounded (one pending item) handoff; exactly one consumer owns work."""
    def __init__(self):
        self.cond = threading.Condition()
        self.item = None
        self.closed = False

    def put(self, item):
        """Return True if older pending work was replaced."""
        with self.cond:
            if self.closed:
                return False
            replaced = self.item is not None
            self.item = item
            self.cond.notify()
            return replaced

    def get(self, timeout=0.5):
        with self.cond:
            self.cond.wait_for(lambda: self.closed or self.item is not None, timeout)
            if self.closed:
                return None
            item, self.item = self.item, None
            return item

    def pending(self):
        with self.cond:
            return not self.closed and self.item is not None

    def close(self):
        with self.cond:
            self.closed = True
            self.item = None
            self.cond.notify_all()
