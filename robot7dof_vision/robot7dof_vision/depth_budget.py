"""Load shedding for live RGB-D. No timestamp changes or frame admission here."""
from threading import Lock


class DepthBudget:
    """Fast lane reports deadline pressure, HD lane reads a rate ceiling.

    Level changes require sustained pressure or sustained good frames.
    Only increasing fresh camera stamps count towards recovery. State is
    bounded and no lock is held across an image operation or ROS call.
    """
    CAPS = (0.0, 12.0, 8.0)

    def __init__(self, dynamic=False, windowed=False, balanced=False, redistribute=False, fast_priority=False, rapid=False, early=False, protect=False, latency=False):
        self.windowed = dynamic and windowed
        self.balanced = self.windowed and balanced
        self.redistribute = self.balanced and redistribute
        self.fast_priority = self.redistribute and fast_priority
        self.rapid = self.fast_priority and rapid
        self.early = self.rapid and early
        self.protect = self.early and protect
        self.latency = self.protect and latency
        self.last_hd_registration = None
        self.obstacle_until = 0.
        self.obstacle_level = 0
        self.warning_until = self.last_hd_start = None
        self.burst = self.recovered = 0
        self.last_output = None
        self.relief_until = None
        self.headroom = False
        self.start = None
        self.inputs = self.outputs = self.slow = self.overwrites = 0
        self.hot = self.cool = 0
        self.window = {}
        self.invalid = 0
        self.dynamic = dynamic
        self.caps = self.CAPS + (4.,) if dynamic else self.CAPS
        self.lock = Lock()
        self.level = self.bad = self.good = 0
        self.last = self.stamp = None
        self.late = False

    def _stress_locked(self, level):
        if self.rapid:
            self.burst = max(level, self.burst)
            self.recovered = 0
            self.headroom = False

    def ingress(self, now, age):
        """Before lane fan-out, flag a callback already half a Fast period late."""
        if not self.early or not age >= 1. / 60:
            return False
        with self.lock:
            self.warning_until = now + 1. / 30
            self._stress_locked(3 if age >= 1. / 30 else 2)
        return True

    def report_obstacle(self, level, now):
        """Advisory only: one short lease, no change to capture validity."""
        if self.latency and level in (2, 3):
            with self.lock:
                # A lower severity must not cancel a still-active severe lease.
                if now >= self.obstacle_until or level >= self.obstacle_level:
                    self.obstacle_level = level
                    self.obstacle_until = now + .12

    def defer_hd_registration(self, now):
        """Avoid spending registration time on a likely deferred HD frame."""
        if not self.latency:
            return False
        with self.lock:
            active = self.last is not None and 0 <= now - self.last < .1
            pressure = self._pressure_locked(now)
            recent = max((x for x in (self.last_hd_start, self.last_hd_registration)
                          if x is not None), default=-float("inf"))
            if active and pressure >= 2:
                # At level 2 retain 8Hz opportunity; at level 3 retain recovery probes.
                interval = .11 if pressure == 2 else .18
                if now - recent < interval:
                    return True
            self.last_hd_registration = now
            return False

    def serial_filter(self, fast, pressure, work_ms):
        if not self.latency:
            return not fast and pressure >= 3
        # Parallel remains faster in a dense/noisy scene; only trade parallelism
        # for fewer thread handoffs when recent Fast CPU work fits a 12ms budget.
        if fast:
            return pressure >= 2 and work_ms is not None and 0 <= work_ms <= 12.
        return pressure >= 3 or (pressure == 2 and work_ms is not None and 0 <= work_ms <= 32.)

    def yield_hd(self, now, queue_s):
        """Check again AFTER registration, before starting the HD band workers.

        An admitted frame can already be costly by the time filtering starts.
        Shed only while Fast is active. Permit a probe after 180 ms even if
        pressure persists. The normal rate and freshness gates still apply.
        """
        if not self.early:
            return False
        with self.lock:
            active = self.last is not None and 0 <= now - self.last < .1
            warning = self.warning_until is not None and now < self.warning_until
            gap = self.last_output is not None and now - self.last_output > .045
            # During recovery retain the existing probe cadence. A deferred
            # probe must not itself restart the Fast recovery counter.
            if (self.protect and self._pressure_locked(now) >= 3
                    and self.last_hd_start is not None and 0 <= now - self.last_hd_start < .180):
                return True
            if active and (warning or gap or queue_s > .010):
                self._stress_locked(3 if gap else 2)
                if self.last_hd_start is not None and 0 <= now - self.last_hd_start < .180:
                    return True
            self.last_hd_start = now
            return False

    def stalled(self):
        with self.lock:
            self._stress_locked(3)

    def _relieve_locked(self):
        # Anchor to the Fast ingress monotonic clock, never camera time.
        if self.fast_priority and self.last is not None:
            self.relief_until = self.last + .25
            self.headroom = False

    def queued(self, delay):
        # Half a 30 Hz frame spent waiting before filtering is early
        # pressure, not a missed deadline. Do not advance the fault level.
        if not self.fast_priority or delay <= 1. / 60:
            return False
        with self.lock:
            self._stress_locked(2)
            self._relieve_locked()
        return True

    def overrun(self):
        with self.lock:
            self.late = True
            self._stress_locked(3)
            self._relieve_locked()

    def published(self, age, now=None):
        with self.lock:
            self.outputs += 1
            self.slow += int(age > .075)
            if self.rapid:
                output_dt = now - self.last_output if now is not None and self.last_output is not None else 0.
                gap = output_dt > .067
                self.last_output = now
                if gap or not 0 <= age < .075:
                    self._stress_locked(3)
                elif age >= (.040 if self.latency else (.033 if self.early else .050)) or (self.latency and output_dt > .045):
                    self._stress_locked(2)
                elif self.burst:
                    self.recovered += 1
                    if self.recovered >= 5:
                        self.burst -= 1
                        self.recovered = 0

    def overwritten(self):
        with self.lock:
            self.overwrites += 1
            self._stress_locked(3)
            self._relieve_locked()

    def _tick(self, now, gap):
        if self.start is None or gap:
            self.headroom = False
            self.invalid = 0
            self.start = now
            self.inputs = self.outputs = self.overwrites = self.slow = 0
            self.hot = self.cool = 0
        elapsed = now - self.start
        if elapsed >= 1.:
            rate = self.outputs / elapsed
            loss = self.overwrites / max(1, self.inputs)
            late = self.slow / max(1, self.outputs)
            self.window = dict(fast_hz=rate, fast_overwrite_fraction=loss,
                               fast_late_fraction=late, fast_input_hz=self.inputs/elapsed)
            # A slow source alone cannot be repaired by starving HD.
            hot = not self.outputs or late >= .20 or (rate < 25 and loss >= .10)
            cool = self.outputs and not self.invalid and late <= .05 and loss <= .04
            # Permit extra HD work only after a productive Fast window.
            # Do not infer CPU saturation from a slow camera alone.
            min_fast = 25 if self.redistribute else 24
            self.headroom = (rate >= min_fast and loss < .10 and late < .15 and not self.invalid)
            self.hot = self.hot + 1 if hot else 0
            self.cool = self.cool + 1 if cool else 0
            if self.hot >= 2:
                self.level = min(len(self.caps)-1, self.level+1)
                self.hot = self.cool = 0
            elif self.cool >= 3:
                self.level = max(0, self.level-1)
                self.cool = 0
            self.invalid = 0
            self.start = now
            self.inputs = self.outputs = self.overwrites = self.slow = 0
        self.inputs += 1

    def observe(self, now, stamp, accepted, age):
        with self.lock:
            old = self.level
            gap = self.last is not None and now - self.last > .5
            advancing = self.stamp is None or stamp > self.stamp
            if gap or (self.stamp is not None and stamp < self.stamp - 1.0):
                self.good = self.bad = 0
                self.stamp = None
            if accepted and (self.stamp is None or advancing):
                self.stamp = stamp
            self.last = now
            if self.rapid and (gap or not accepted or not advancing or age >= .035
                               or (self.last_output is not None and now - self.last_output > .067)):
                self._stress_locked(3 if gap or age >= .050 or not accepted else 2)
            if self.windowed:
                self._tick(now, gap)
                if not accepted or not advancing or not 0 <= age < .070:
                    self.invalid += 1
            if gap or self.late or not accepted or not advancing or age >= .070 or (self.redistribute and not 0 <= age):
                self.headroom = False
                self.bad += 1
                self.good = 0
                if self.bad >= 5 or gap:
                    # Keep the outage cap until Fast demonstrates recovery.
                    maximum = len(self.caps) - 1
                    self.level = maximum if gap and self.dynamic else min(maximum, old + 1)
                    self.bad = 0
                    self.hot = self.cool = 0
            else:
                self.bad = 0
                self.good = self.good + 1 if age < .050 else 0
                if not self.windowed and self.good >= 60:
                    self.level = max(0, self.level - 1)
                    self.good = 0
            self.late = False
            return old, self.level

    def _pressure_locked(self, now):
        if self.last is None or now - self.last > .5:
            return len(self.caps) - 1
        # HD may run before Fast observes the next input. Protect that
        # interval even if the Fast worker is blocked in native filtering.
        if self.rapid and self.last_output is not None and now - self.last_output > .067:
            return 3
        obstacle = self.obstacle_level if self.latency and now < self.obstacle_until else 0
        return max(self.level, self.burst, obstacle)

    def pressure(self, now):
        with self.lock:
            return self._pressure_locked(now)

    def rate(self, requested, now=None):
        with self.lock:
            level = self._pressure_locked(now) if self.dynamic and now is not None else self.level
            level = max(level, self.burst)
            cap = self.caps[level]
            if (self.balanced and not self.burst and self.headroom and level in (1, 2)
                    and not (self.latency and now is not None and now < self.obstacle_until)):
                # Reinvest at most 1 Hz of the released color work. Never
                # change the overload caps (12/8/4) or the operator's ceiling.
                cap = (0., 15., 14.)[level] if self.redistribute else (0., 14., 13.)[level]
            if self.fast_priority:
                relief = self.relief_until is not None and (now is None or now < self.relief_until)
                # Never override the stronger 8/4 Hz pressure caps.
                if relief:
                    cap = self.caps[level]
                cap = min(cap or 14., 12. if relief else 14.)
        if not cap:
            return requested
        return min(requested, cap) if requested > 0 else cap


def obstacle_pressure(age, compute):
    """Seconds from capture and local compute; advisory, not a safety gate."""
    if age >= .150 or compute >= .060:
        return 3
    if age >= .090 or compute >= .033:
        return 2
    return 0


class RGBFallback:
    """Throttle RGB-only inference during a depth outage, never paired frames."""
    def __init__(self):
        self.next_due = 0.0

    def skip(self, now, paired):
        if paired:
            self.next_due = 0.0
            return False
        if now < self.next_due:
            return True
        self.next_due = now + .2
        return False


class ColorBudget:
    """Local monotonic lease on advisory Fast-lane pressure. No image traffic."""
    def __init__(self, balanced=False, redistribute=False):
        self.caps = (0., 20., 16., 8.) if balanced else (0., 24., 15., 8.)
        if balanced and redistribute:
            # One extra color frame/s above HD for pairing. Do not process
            # all 30 Hz while waiting for the first pressure message.
            self.caps = (16., 16., 15., 8.)
        self.level = 0
        self.until = 0.

    def update(self, level, now):
        if level in (0, 1, 2, 3):
            self.level, self.until = level, now + 1.

    def rate(self, requested, now):
        cap = self.caps[self.level if now < self.until else 0]
        if not cap:
            return requested
        return min(requested, cap) if requested > 0 else cap


def lower_hd_priority():
    """Linux nice is per thread. Never raise priority or modify other tasks."""
    import os
    import sys
    import threading
    if not sys.platform.startswith("linux"):
        return None
    tid = threading.get_native_id()
    try:
        old = os.getpriority(os.PRIO_PROCESS, tid)
        os.setpriority(os.PRIO_PROCESS, tid, max(old, 4))
        return os.getpriority(os.PRIO_PROCESS, tid)
    except OSError:
        return None
