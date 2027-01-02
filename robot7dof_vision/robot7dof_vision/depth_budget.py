"""Load shedding for live RGB-D. No timestamp changes or frame admission here."""
from threading import Lock


class FastSerialPolicy:
    """Conservative trial; decide using completed CPU AND elapsed work.
    Used exclusively by the Fast filter worker, never by registration.
    """
    def __init__(self, recovery=False, adaptive=False):
        self.adaptive = adaptive
        self.stall_trial = False
        self.recovery = recovery
        self.light = 0
        self.ready = 0
        self.cooldown = 0
        self.serial_ok = False

    def choose(self, pressure, queue_ms, age_s=None):
        if self.adaptive:
            import math
            trial, self.stall_trial = self.stall_trial, False
            # T28 live profile: reserve up to 70 ms for detection + DDS,
            # 18 ms for serial filtering and 10 ms for depth publication.
            if (age_s is None or not math.isfinite(age_s) or not 0 <= age_s <= .102
                    or not math.isfinite(queue_ms) or queue_ms < 0):
                self.ready = 0
                self.serial_ok = False
                return False
            if trial and pressure >= 3 and queue_ms <= 1000. / 30 and not self.cooldown:
                return True
        if pressure < 2 or queue_ms > 10.:
            self.serial_ok = False
            self.ready = 0
            return False
        # Severe pressure often begins suddenly. Use two immediately
        # preceding cheap frames, even if pressure was low at that time.
        trial = self.recovery and pressure >= 3 and self.light >= 2
        return not self.cooldown and (self.serial_ok or self.ready >= 3 or trial)

    def observe(self, serial, cpu_ms, wall_ms):
        import math
        valid = (cpu_ms is not None and math.isfinite(cpu_ms)
                 and math.isfinite(wall_ms) and cpu_ms >= 0 and wall_ms >= 0)
        # One trial after a slow parallel frame with cheap total CPU work.
        # A slow serial trial still causes the normal 30-frame cooldown.
        self.stall_trial = (self.adaptive and valid and not serial and not self.cooldown
                            and 0 < cpu_ms <= 12. and wall_ms >= 33.
                            and wall_ms - cpu_ms >= 20.)
        if self.recovery:
            self.light = (min(2, self.light + 1) if valid and not self.cooldown
                          and cpu_ms <= 8. and wall_ms <= 16. else 0)
        if self.cooldown:
            self.cooldown -= 1
        if serial:
            self.ready = 0
            self.serial_ok = valid and cpu_ms <= 12. and wall_ms <= 18.
            if not self.serial_ok:
                self.cooldown = 30
        else:
            self.serial_ok = False
            # Serial trial only with low work, bounded wall time and evidence
            # of parallel dispatch/wait overhead. A long deschedule is NOT headroom.
            eligible = valid and cpu_ms <= 12. and cpu_ms + 4. <= wall_ms <= 22.
            self.ready = min(3, self.ready + 1) if eligible and not self.cooldown else 0

    def dropped(self):
        # A skipped frame is not a failed serial trial. Require fresh
        # samples, but do not restart or erase a prior failure cooldown.
        if not self.recovery:
            self.reset()
            return
        self.stall_trial = False
        self.light = self.ready = 0
        self.serial_ok = False

    def reset(self):
        self.stall_trial = False
        self.light = 0
        self.ready = 0
        self.serial_ok = False
        self.cooldown = 30


class DepthBudget:
    """Fast lane reports deadline pressure, HD lane reads a rate ceiling.

    Level changes require sustained pressure or sustained good frames.
    Only increasing fresh camera stamps count towards recovery. State is
    bounded and no lock is held across an image operation or ROS call.
    """
    CAPS = (0.0, 12.0, 8.0)

    def __init__(self, dynamic=False, windowed=False, balanced=False, redistribute=False, fast_priority=False, rapid=False, early=False, protect=False, latency=False, unified=False, reliable=False, recovery=False, guarded=False, adaptive=False, lifecycle=False):
        self.windowed = dynamic and windowed
        self.balanced = self.windowed and balanced
        self.redistribute = self.balanced and redistribute
        self.fast_priority = self.redistribute and fast_priority
        self.rapid = self.fast_priority and rapid
        self.early = self.rapid and early
        self.protect = self.early and protect
        self.latency = self.protect and latency
        self.unified = self.latency and unified
        self.reliable = self.unified and reliable
        self.clean_fast_window = False
        self.recovery = self.reliable and recovery
        self.guarded = self.recovery and guarded
        self.healthy_intervals = 0
        # Require measured dispatch overhead for a serial trial, as in T25.
        self.adaptive = self.guarded and adaptive
        self.lifecycle = self.adaptive and lifecycle
        self.fast_mode = FastSerialPolicy(self.recovery and not self.guarded, self.adaptive)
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
            self.healthy_intervals = 0
            self.burst = max(level, self.burst)
            self.recovered = 0
            self.headroom = False

    def ingress(self, now, age):
        """Before lane fan-out, flag a callback already half a Fast period late."""
        if not self.early or not age >= 1. / 60:
            return False
        with self.lock:
            self.warning_until = now + 1. / 30
            # A late callback alone need not cap HD at 8 Hz if Fast is
            # keeping up. Never downgrade an existing pressure or lease.
            mild = (self.reliable and age < 1. / 30 and self.clean_fast_window
                    and self.last_output is not None and 0 <= now - self.last_output <= .045
                    and now >= self.obstacle_until and not self.invalid
                    and not self.overwrites and not self.slow)
            self._stress_locked(3 if age >= 1. / 30 else (1 if mild else 2))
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
        if not self.latency or self.unified:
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

    def serial_filter(self, fast, pressure, work_ms, queue_ms=0., age_s=None):
        if self.unified and fast:
            return self.fast_mode.choose(pressure, queue_ms, age_s)
        if not self.latency:
            return not fast and pressure >= 3
        # Parallel remains faster in a dense/noisy scene; only trade parallelism
        # for fewer thread handoffs when recent Fast CPU work fits a 12ms budget.
        if fast:
            return pressure >= 2 and work_ms is not None and 0 <= work_ms <= 12.
        return pressure >= 3 or (pressure == 2 and work_ms is not None and 0 <= work_ms <= 32.)

    def hd_stall(self, now):
        """Advisory, before HD registration; bounded by the single cadence gate."""
        if not self.lifecycle:
            return False
        with self.lock:
            active = self.last is not None and 0 <= now - self.last <= .045
            if not active or self.last_output is None:
                return False
            gap = now - self.last_output
            warning = self.warning_until is not None and now < self.warning_until
            return gap > .067 or (gap > .045 and warning)

    def yield_hd(self, now, queue_s):
        """Check again AFTER registration, before starting the HD band workers.

        An admitted frame can already be costly by the time filtering starts.
        Shed only while Fast is active. Permit a probe after 180 ms even if
        pressure persists. The normal rate and freshness gates still apply.
        """
        if not self.early or self.unified:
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
                    # Only accelerate recovery after three fresh, regularly
                    # spaced outputs. A backlog draining at once is not recovery.
                    if self.guarded:
                        healthy = (age <= .030 and .020 <= output_dt <= .040
                                   and now >= self.obstacle_until and self.level == 0)
                        self.healthy_intervals = self.healthy_intervals + 1 if healthy else 0
                    if self.recovered >= 5 or self.healthy_intervals >= 3:
                        self.healthy_intervals = 0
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
            self.clean_fast_window = rate >= 28 and not (self.overwrites or self.slow or self.invalid)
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
            if gap:
                self.clean_fast_window = False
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
        # Keep the unified cadence gate (including recovery probes).
        # Escalate only while Fast input is active, without latching a
        # burst or charging a missed HD opportunity to the next period.
        if (self.recovery and not self.guarded and self.last_output is not None
                and 0 <= now - self.last <= .045 and now - self.last_output > .045):
            return 3
        if self.rapid and self.last_output is not None and now - self.last_output > .067:
            return 3
        obstacle = self.obstacle_level if self.latency and now < self.obstacle_until else 0
        # One late period is advisory. Never mask a severe lease, a
        # missing output beyond two periods or an actual overwrite.
        warning = (self.guarded and self.last_output is not None
                   and 0 <= now - self.last <= .045 and now - self.last_output > .045)
        return max(self.level, self.burst, obstacle, 2 if warning else 0)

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


class ObstacleWorkBudget:
    """Compute admission only, not a replacement for the capture freshness gate.
    Use observed elapsed time including descheduling; allow a small DDS margin.
    No unbounded growth of the estimate after a scheduling outlier.
    """
    def __init__(self):
        self.full_s = .025
        self.tail_s = .012
        self._rejected_at = [None, None]  # full and tail gates recover independently

    @staticmethod
    def _update(previous, measured, floor, ceiling):
        import math
        if not math.isfinite(measured) or measured < 0:
            return previous
        return min(ceiling, max(floor, .85 * previous, measured))

    def observe(self, full_s, tail_s):
        self.full_s = self._update(self.full_s, full_s, .020, .060)
        self.tail_s = self._update(self.tail_s, tail_s, .010, .035)
        self._rejected_at = [None, None]

    def reserve(self, tail=False):
        return (self.tail_s if tail else self.full_s) + .010

    def accepts(self, age, limit, tail=False):
        import math
        return (age is not None and math.isfinite(age) and math.isfinite(limit)
                and 0 <= age <= limit - self.reserve(tail))

    def admit(self, age, limit, now, tail=False):
        """Recover from an estimate that prevents collecting new observations.

        Repeated *fresh* budget rejections permit one bounded decay every
        67 ms. Never reduce below the original reserve floors, including the
        DDS margin. A stale/invalid capture never buys an admission.
        """
        import math
        i = int(tail)
        if self.accepts(age, limit, tail):
            self._rejected_at[i] = None
            return True
        floor = .010 if tail else .020
        if (age is None or not math.isfinite(age) or not math.isfinite(limit)
                or not math.isfinite(now) or not 0 <= age <= limit - (floor + .010)):
            # Do not let alternating stale frames prevent recovery for
            # the viable ones. Invalid frames themselves never decay it.
            return False
        last = self._rejected_at[i]
        if last is None or now < last:
            self._rejected_at[i] = now
            return False
        if now - last >= .067:
            key = "tail_s" if tail else "full_s"
            setattr(self, key, max(floor, getattr(self, key) * .85))
            self._rejected_at[i] = now
        if self.accepts(age, limit, tail):
            self._rejected_at[i] = None
            return True
        return False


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
