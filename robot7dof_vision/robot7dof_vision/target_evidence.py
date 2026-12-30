"""Optional single-producer capture of anomalous YOLO frames, outside ROS I/O."""
import json
from pathlib import Path
import threading
import time
import uuid

import cv2

from .targets import rejection


class TargetEvidence:
    def __init__(self, directory, count):
        self.root = Path(directory).expanduser() / uuid.uuid4().hex
        self.count = count
        self.remaining = 60
        self.next_time = 0.
        self.worker = None

    def capture(self, stamp, depth_stamp, bgr, raw, nominal):
        now = time.monotonic()
        if not self.remaining or now < self.next_time:
            return
        if self.worker and self.worker.is_alive():
            self.count("evidence_busy")
            return
        self.next_time = now + 2.
        self.remaining -= 1
        try:
            # Freeze before color fitting mutates the depth measurements.
            record = dict(stamp=stamp, depth_stamp=depth_stamp, nominal_mm=nominal,
                          candidates=[dict(name=t.name, conf=float(t.conf), poly_px=t.poly_px,
                                           size_mm=list(map(float, t.size_mm)), reason=t.reason,
                                           rejected=rejection(t, nominal)) for t in raw])
            worker = threading.Thread(target=self._save, args=(bgr.copy(), record),
                                      name="target_evidence", daemon=True)
            worker.start()
            self.worker = worker
        except Exception:
            self.count("evidence_error")

    def _save(self, image, record):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            stem = str(round(record["stamp"] * 1e9)) + "_" + uuid.uuid4().hex[:8]
            payload = json.dumps(record, ensure_ascii=False, allow_nan=False)
            if not cv2.imwrite(str(self.root / (stem + ".jpg")), image):
                raise OSError("JPEG write failed")
            (self.root / (stem + ".json")).write_text(payload, encoding="utf-8")
            self.count("evidence_saved")
        except Exception:
            self.count("evidence_error")

    def close(self):
        if self.worker:
            self.worker.join(timeout=2.)
