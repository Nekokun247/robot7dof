"""Read-only Linux UDP counters for vision processes. Never collect peer addresses."""
import os
from pathlib import Path
import re
import subprocess


NODES = {"depth_pipeline", "camera_container", "color_enhance", "obstacle_detect",
         "obstacle_detector", "yolo_detector", "unity_endpoint", "UnityEndpoint"}


def socket_limits():
    """Optional ss receive limits (kernel accounting, not payload bytes)."""
    try:
        result = subprocess.run(["ss", "-uanmeH"], capture_output=True, timeout=1,
                                text=True, check=True)
    except (OSError, subprocess.SubprocessError, UnicodeError):
        return {}
    limits = {}
    for row in re.split(r"\n(?=\S)", result.stdout):
        inode = re.search(r"\bino:(\d+)", row)
        rb = re.search(r"\brb(\d+)", row)
        if inode and rb:
            limits[int(inode[1])] = int(rb[1])
    return limits


def udp_snapshot(processes, proc="/proc"):
    """Match socket inodes, counting duplicate file descriptors just once."""
    root = Path(proc)
    sockets = {}
    for proto in ("udp", "udp6"):
        try:
            rows = (root/"net"/proto).read_text().splitlines()[1:]
        except (OSError, UnicodeError):
            continue
        for row in rows:
            fields = row.split()
            if len(fields) < 13:
                continue
            try:
                inode = int(fields[9])
                if inode:
                    sockets[inode] = int(fields[-1]), int(fields[4].split(":")[1], 16)
            except (ValueError, IndexError):
                continue
    found = {}
    for (pid, start), info in processes.items():
        name = info["name"]
        if NODES.isdisjoint(name.split(":")):
            continue
        try:
            for fd in (root/str(pid)/"fd").iterdir():
                try:
                    match = re.fullmatch(r"socket:\[(\d+)\]", os.readlink(fd))
                except OSError:
                    continue
                if match and (inode := int(match[1])) in sockets:
                    found[pid, start, name, inode] = sockets[inode]
        except OSError:
            continue
    return found


class SocketStats:
    """Summarize intervals only for consecutive, monotonic socket observations."""
    def __init__(self):
        self.prev = {}
        self.last = None
        self.rows = {}
        self.samples = 0

    def update(self, now, snapshot, limits=None):
        self.samples += 1
        interval = []
        for key, (drops, rx) in snapshot.items():
            pid, start, name, inode = key
            row = self.rows.setdefault(key, dict(pid=pid, start_ticks=start, name=name,
                inode=inode, drops_delta=None, observed_s=0., rx_queue_peak_bytes=0,
                receive_limit_bytes=None, discontinuities=0, samples=0))
            if limits and inode in limits:
                row["receive_limit_bytes"] = limits[inode]
            row["rx_queue_peak_bytes"] = max(row["rx_queue_peak_bytes"], rx)
            delta = elapsed = None
            if key in self.prev and drops >= self.prev[key][0] and now > self.last:
                delta, elapsed = drops - self.prev[key][0], now - self.last
                row["drops_delta"] = (row["drops_delta"] or 0) + delta
                row["observed_s"] += elapsed
            elif row["samples"]:
                row["discontinuities"] += 1
            row["samples"] += 1
            interval.append(dict(pid=pid, start_ticks=start, name=name, inode=inode,
                                 drops_delta=delta, observed_s=elapsed, rx_queue_bytes=rx))
        self.prev, self.last = snapshot, now
        return interval

    def summary(self):
        return {"samples": self.samples, "sockets": list(self.rows.values()),
                "comparable": any(r["drops_delta"] is not None for r in self.rows.values())}
