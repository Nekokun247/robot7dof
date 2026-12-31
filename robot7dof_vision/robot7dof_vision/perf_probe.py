"""Optional, best-effort telemetry. Never subscribes to images or gates control."""
import json
import os
import time
from collections import Counter
from threading import Lock
from uuid import uuid4

from .ingress_health import IngressHealth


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
        # Launch intent is distinct from the receive limit observed by ss.
        # Never copy a URI, XML document or full environment into a trace.
        mode = os.environ.get("ROBOT7DOF_VISION_DDS_RX")
        self.metadata = {"dds_rx_profile": mode if mode in (
            "bundled", "custom", "skipped_rmw", "skipped_existing") else "inherited"}
        self.compact_frames = False
        self.seq = 0
        self.ingress = None
        self.ingress_state = None
        from rclpy.clock import Clock, ClockType
        self.timer = node.create_timer(1.0, self.heartbeat,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))

    def enable_ingress(self, topic, guard):
        self.ingress = IngressHealth(time.monotonic())
        self.ingress.enabled = guard.input_limit_s > 0
        self.metadata.update(ingress_topic=topic, ingress_health_schema=1)

    def admit(self, guard, header):
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        now_ros = self.node.get_clock().now().nanoseconds * 1e-9
        reason = guard.reason(stamp, now_ros)
        if self.ingress is not None:
            self.ingress.observe(stamp, now_ros, time.monotonic(), reason)
        return reason in ("accepted", "disabled")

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
                            seq=self.seq, counts=dict(self.counts))
                if not self.compact_frames or data["kind"] == "heartbeat":
                    data["metadata"] = dict(self.metadata)
            self.pub.publish(self.msg(data=json.dumps(data, separators=(",", ":"), allow_nan=False)))
        except Exception:
            pass

    def heartbeat(self):
        data = {"kind": "heartbeat"}
        if self.ingress is not None:
            health = self.ingress.snapshot(time.monotonic())
            state = health["state"]
            if state != self.ingress_state:
                if state in ("no_input", "no_fresh_input"):
                    self.node.get_logger().warning(
                        f"RGB-D ingress {state}: last_reason={health['last_reason']}; "
                        "keep capture guard enabled; inspect /vision/performance")
                elif state == "healthy" and self.ingress_state is not None:
                    self.node.get_logger().info("RGB-D ingress receiving advancing fresh frames again")
                self.ingress_state = state
            data["ingress"] = health
            data["ingress"]["use_sim_time"] = bool(self.node.get_parameter("use_sim_time").value)
            data["ingress"]["ros_now_ns"] = self.node.get_clock().now().nanoseconds
            data["ingress"]["monotonic_s"] = time.monotonic()
        self._emit(data)

    def decision(self, header, reason, **metrics):
        """Exceptional capture decision; never counted as output."""
        try:
            self._emit({"kind": "decision", "capture_ns": stamp_ns(header),
                        "publish_ns": self.node.get_clock().now().nanoseconds,
                        "reason": reason, "metrics": metrics})
        except Exception:
            pass

    def frame(self, header, **metrics):
        self.count("output")
        try:
            if self.enabled():
                self._emit({"kind": "frame", "capture_ns": stamp_ns(header),
                            "publish_ns": self.node.get_clock().now().nanoseconds,
                            "metrics": metrics})
        except Exception:
            pass
