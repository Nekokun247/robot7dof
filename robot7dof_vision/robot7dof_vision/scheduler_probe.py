"""Per-thread, opt-in diagnostics. No scheduling or timestamp changes."""
import threading
import time


def _runqueue_ns():
    # Linux schedstat field 2 is time runnable but waiting on a runqueue.
    # Disabled accounting can leave both cumulative times zero.
    try:
        with open("/proc/thread-self/schedstat", "rb") as f:
            runtime, waiting, _ = map(int, f.read(128).split())
        return waiting if runtime > 0 and waiting >= 0 else None
    except (OSError, ValueError):
        return None


def start(enabled, *, runqueue=True):
    if not enabled:
        return None
    return (threading.get_ident(), time.perf_counter_ns(), time.thread_time_ns(), _runqueue_ns() if runqueue else None)


def finish(begin, prefix):
    if begin is None or begin[0] != threading.get_ident():
        return {}
    _, wall, cpu, wait = begin
    elapsed = time.perf_counter_ns() - wall
    running = time.thread_time_ns() - cpu
    result = {prefix + "_cpu_ms": running / 1e6,
              prefix + "_offcpu_ms": max(0, elapsed - running) / 1e6}
    if wait is not None:
        end = _runqueue_ns()
        if end is not None and end >= wait:
            result[prefix + "_runqueue_ms"] = (end - wait) / 1e6
    return result
