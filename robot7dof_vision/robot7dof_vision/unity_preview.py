"""Demand-driven RAW preview. No additional camera subscription or FIFO."""
from array import array
import threading

import cv2

from .frame_schedule import LatestSlot
from .ros_utils import color_view

TOPIC = "/vision/unity/color/compressed"
HZ = 5.0


def encode_raw(msg, message_type):
    pixels, encoding = color_view(msg)
    if encoding == "rgb8":
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    ok, jpeg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError("preview JPEG encoding failed")
    output = message_type()
    output.header = msg.header
    output.format = encoding + "; jpeg compressed bgr8"
    payload = array("B")
    payload.frombytes(memoryview(jpeg).cast("B"))
    output.data = payload
    return output


class RawPreview:
    """One producer (color callback), one worker. Never wait for JPEG in the callback."""
    def __init__(self, pub, message_type, fresh, count, warn):
        self.pub, self.message_type = pub, message_type
        self.fresh, self.count, self.warn = fresh, count, warn
        self.due = 0.
        self.slot = LatestSlot()
        self.worker = threading.Thread(target=self._run, name="raw-preview", daemon=True)
        self.worker.start()

    def offer(self, msg, stamp, now):
        if now < self.due:
            return
        self.due = now + 1. / HZ
        # Discovery, encoding and all DDS calls stay off the perception path.
        if self.slot.put((msg, stamp)):
            self.count("preview_overwrite")

    def _run(self):
        while True:
            work = self.slot.get(timeout=None)
            if work is None:
                return
            msg, stamp = work
            try:
                if not self.pub.get_subscription_count():
                    self.count("preview_idle")
                    continue
                if not self.fresh(stamp):
                    self.count("preview_stale")
                    continue
                output = encode_raw(msg, self.message_type)
                if not self.fresh(stamp):
                    self.count("preview_stale")
                    continue
                self.pub.publish(output)
                self.count("preview_published")
            except Exception as exc:
                self.count("preview_error")
                self.warn(f"RAW preview: {exc!r}", throttle_duration_sec=5.)

    def close(self):
        self.slot.close()
        self.worker.join()
