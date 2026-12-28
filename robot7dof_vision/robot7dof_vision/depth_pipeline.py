"""Optional shared raw-depth ingress, with independent HD/Fast processing.

One DDS Image subscription; no second deserialize or image serialization
between lanes. Independent latest-only slots, registration, calibration,
filters, camera info/status, and ROS node names remain intact. Do not use
as the default until camera-only A/B verification on the target.
"""
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from .depth_filter import DepthFilterNode, LATEST_ONLY
from .perf_probe import PerfProbe


from .depth_ingress_config import lane_overrides


class DepthIngress(Node):
    def __init__(self):
        super().__init__("depth_pipeline")
        self.declare_parameter("filter_config", "")
        self.declare_parameter("register", True)
        self.declare_parameter("inv_offset", .077)
        self.declare_parameter("auto_offset", True)
        self.declare_parameter("hd_rate", 15.0)
        self.declare_parameter("hd_threads", -1)
        self.declare_parameter("fast_threads", 2)
        self.declare_parameter("fast_decimate", 2)
        self.declare_parameter("capture_guard", True)
        self.perf = PerfProbe(self)
        self.perf.metadata.update(raw_subscriptions=1, depth_lanes=2,
                                  mode="shared_ingress")
        self.lanes = []

    def create_lanes(self):
        g = lambda name: self.get_parameter(name).value
        cfg = str(g("filter_config"))
        cli = ["--ros-args", "--params-file", cfg] if cfg else None
        hd, fast = lane_overrides(**{k: g(k) for k in (
            "register", "inv_offset", "auto_offset", "hd_rate", "hd_threads",
            "fast_threads", "fast_decimate", "capture_guard", "use_sim_time")})
        for name, values in (("depth_filter", hd), ("depth_filter_fast", fast)):
            node = DepthFilterNode(name, shared_input=True, cli_args=cli,
                                   namespace=self.get_namespace(),
                                   parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
            self.lanes.append(node)
        raw_topics = {str(n.get_parameter("input").value) for n in self.lanes}
        cv_threads = {int(n.get_parameter("cv_threads").value) for n in self.lanes}
        if len(raw_topics) != 1 or len(cv_threads) != 1:
            raise ValueError("shared ingress requires identical raw topic and process-wide OpenCV threads")
        self.sub = self.create_subscription(Image, raw_topics.pop(), self.on_raw, LATEST_ONLY)

    def on_raw(self, msg):
        self.perf.count("input")
        for lane in self.lanes:
            lane.submit_shared_input(msg)
        self.perf.count("fanout")


def main(args=None):
    rclpy.init(args=args)
    ingress = None
    executor = None
    try:
        ingress = DepthIngress()
        ingress.create_lanes()
        # Ingress and the two registration callbacks can progress separately;
        # each lane still owns its existing filter and per-band workers.
        executor = MultiThreadedExecutor(num_threads=3)
        for node in [ingress, *ingress.lanes]:
            executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if ingress is not None:
            for lane in ingress.lanes:
                lane.stop()
                lane.destroy_node()
            ingress.destroy_node()
        rclpy.try_shutdown()
