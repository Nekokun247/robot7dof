"""Load shedding for live RGB-D. No timestamp changes or frame admission here."""
from threading import Lock


class DepthBudget:
    """Fast lane reports deadline pressure, HD lane reads a rate ceiling.

    Level changes require sustained pressure or sustained good frames.
    Only increasing fresh camera stamps count towards recovery. State is
    bounded and no lock is held across an image operation or ROS call.
    """
    CAPS = (0.0, 12.0, 8.0)

    def __init__(self, dynamic=False):
        self.dynamic = dynamic
        self.caps = self.CAPS + (4.,) if dynamic else self.CAPS
        self.lock = Lock()
        self.level = self.bad = self.good = 0
        self.last = self.stamp = None
        self.late = False

    def overrun(self):
        with self.lock:
            self.late = True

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
            if gap or self.late or not accepted or not advancing or age >= .070:
                self.bad += 1
                self.good = 0
                if self.bad >= 5 or gap:
                    # Keep the outage cap until Fast demonstrates recovery.
                    maximum = len(self.caps) - 1
                    self.level = maximum if gap and self.dynamic else min(maximum, self.level + 1)
                    self.bad = 0
            else:
                self.bad = 0
                self.good = self.good + 1 if age < .050 else 0
                if self.good >= 60:
                    self.level = max(0, self.level - 1)
                    self.good = 0
            self.late = False
            return old, self.level

    def _pressure_locked(self, now):
        if self.last is None or now - self.last > .5:
            return len(self.caps) - 1
        return self.level

    def pressure(self, now):
        with self.lock:
            return self._pressure_locked(now)

    def rate(self, requested, now=None):
        with self.lock:
            level = self._pressure_locked(now) if self.dynamic and now is not None else self.level
            cap = self.caps[level]
        if not cap:
            return requested
        return min(requested, cap) if requested > 0 else cap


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
    def __init__(self):
        self.level = 0
        self.until = 0.

    def update(self, level, now):
        if level in (0, 1, 2, 3):
            self.level, self.until = level, now + 1.

    def rate(self, requested, now):
        if now >= self.until or not self.level:
            return requested
        cap = (0., 24., 15., 8.)[self.level]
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
