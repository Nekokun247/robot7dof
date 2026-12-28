"""Optional, best-effort telemetry. Never subscribes to images or gates control."""
import json
import time
from collections import Counter
from threading import Lock
from uuid import uuid4


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


class PerfProbe:
    def __init__(self, node):
        from std_msgs.msg import String
        from rclpy.qos import qos_profile_sensor_data
        self.node = node
        self.msg = String
        self.pub = node.create_publisher(String, "/vision/performance", qos_profile_sensor_data)
        self.session = uuid4().hex
        self.lock = Lock()
        self.counts = Counter()
        self.metadata = {}
        self.seq = 0
        self.timer = node.create_timer(1.0, self.heartbeat)

    def count(self, key):
        with self.lock:
            self.counts[key] += 1

    def enabled(self):
        return self.pub.get_subscription_count() > 0

    def _emit(self, data):
        # Diagnostic failures must not interrupt the processing pipeline.
        try:
            if not self.enabled():
                return
            with self.lock:
                self.seq += 1
                data.update(node=self.node.get_fully_qualified_name(), session=self.session,
                            seq=self.seq, counts=dict(self.counts), metadata=dict(self.metadata))
            self.pub.publish(self.msg(data=json.dumps(data, separators=(",", ":"), allow_nan=False)))
        except Exception:
            pass

    def heartbeat(self):
        self._emit({"kind": "heartbeat"})

    def frame(self, header, **metrics):
        self.count("output")
        try:
            if self.enabled():
                self._emit({"kind": "frame", "capture_ns": stamp_ns(header),
                            "publish_ns": self.node.get_clock().now().nanoseconds,
                            "metrics": metrics})
        except Exception:
            pass
