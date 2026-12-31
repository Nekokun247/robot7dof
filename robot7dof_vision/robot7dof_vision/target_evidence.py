"""Optional single-producer capture of anomalous YOLO frames, outside ROS I/O."""
import json
import math
from pathlib import Path
import queue
import threading
import time
import uuid

import cv2

from .targets import rejection


def _number(value):
    # Invalid measurements are precisely the frames needed for diagnosis.
    return float(value) if math.isfinite(value) else None


class TargetEvidence:
    def __init__(self, directory, count, burst=False):
        self.root = Path(directory).expanduser() / uuid.uuid4().hex
        self.count = count
        self.remaining = 60
        self.next_time = 0.
        self.worker = None
        self.pending = queue.Queue(maxsize=4)
        self.burst = burst
        self.left = 0
        self.until = 0.
        self.closed = threading.Event()

    def capture(self, stamp, depth_stamp, bgr, raw, nominal, *, depth=None):
        now = time.monotonic()
        if self.closed.is_set() or not self.remaining:
            return
        if now >= self.next_time:
            self.left = 4 if self.burst else 1
            self.until = now + .5
            self.next_time = now + 2.
        if not self.left or now > self.until:
            return
        if self.pending.full():
            self.count("evidence_busy")
            return
        try:
            # Freeze before color fitting mutates the depth measurements.
            record = dict(stamp=stamp, depth_stamp=depth_stamp, nominal_mm=nominal,
                          candidates=[dict(name=t.name, conf=_number(t.conf),
                                           poly_px=[[_number(x), _number(y)] for x, y in t.poly_px],
                                           size_mm=list(map(_number, t.size_mm)), reason=t.reason,
                                           rejected=rejection(t, nominal)) for t in raw])
            if self.worker is None:
                worker = threading.Thread(target=self._drain, name="target_evidence", daemon=True)
                worker.start()
                self.worker = worker
            self.pending.put_nowait((bgr.copy(), record, depth.copy() if depth is not None else None))
            self.remaining -= 1
            self.left -= 1
        except Exception:
            self.count("evidence_error")

    def _drain(self):
        while not self.closed.is_set() or not self.pending.empty():
            try:
                item = self.pending.get(timeout=.05)
            except queue.Empty:
                continue
            self._save(*item)
            del item

    def _save(self, image, record, depth):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            stem = str(round(record["stamp"] * 1e9)) + "_" + uuid.uuid4().hex[:8]
            if depth is not None:
                record["depth_mm"] = stem + "_depth.png"
            payload = json.dumps(record, ensure_ascii=False, allow_nan=False)
            if depth is not None:
                if not cv2.imwrite(str(self.root / record["depth_mm"]), depth,
                                   [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                    raise OSError("Depth write failed")
            if not cv2.imwrite(str(self.root / (stem + ".jpg")), image):
                raise OSError("JPEG write failed")
            (self.root / (stem + ".json")).write_text(payload, encoding="utf-8")
            self.count("evidence_saved")
        except Exception:
            self.count("evidence_error")

    def close(self):
        self.closed.set()
        if self.worker:
            self.worker.join(timeout=2.)
