"""Optional shared raw-depth ingress, with independent HD/Fast processing.

One DDS Image subscription; no second deserialize or image serialization
between lanes. Independent latest-only slots, registration, calibration,
filters, camera info/status, and ROS node names remain intact. Do not use
as the default until camera-only A/B verification on the target.
"""
import threading
import time
from queue import SimpleQueue

import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from .depth_budget import DepthBudget
from .depth_filter import DepthFilterNode, LATEST_ONLY
from .perf_probe import PerfProbe
from .ros_utils import protect_startup_profile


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
        self.isolated = self.declare_parameter("isolated", False).value
        self.dynamic = self.declare_parameter("dynamic_obstacles", False).value
        self.v048 = self.declare_parameter("vision_v048", True).value and self.dynamic
        self.v049 = self.declare_parameter("vision_v049", False).value
        self.v0410 = self.declare_parameter("vision_v0410", False).value
        self.v0411 = self.declare_parameter("vision_v0411", False).value
        self.v0412 = self.declare_parameter("vision_v0412", False).value
        self.v0414 = self.declare_parameter("vision_v0414", False).value
        self.v0415 = self.declare_parameter("vision_v0415", False).value
        self.v0416 = self.declare_parameter("vision_v0416", False).value
        self.v0417 = self.declare_parameter("vision_v0417", False).value
        self.v0418 = self.declare_parameter("vision_v0418", False).value
        self.v0419 = self.declare_parameter("vision_v0419", False).value
        self.v0420 = self.declare_parameter("vision_v0420", False).value
        self.v0421 = self.declare_parameter("vision_v0421", False).value
        self.v0422 = self.declare_parameter("vision_v0422", False).value
        if self.v0422 and not self.v0421:
            raise ValueError("vision_v0422 requires vision_v0421")
        if self.v0421 and not self.v0420:
            raise ValueError("vision_v0421 requires vision_v0420")
        if self.v0420 and not self.v0419:
            raise ValueError("vision_v0420 requires vision_v0419")
        if self.v0419 and not self.v0418:
            raise ValueError("vision_v0419 requires vision_v0418")
        if self.v0418 and not self.v0417:
            raise ValueError("vision_v0418 requires vision_v0417")
        if self.v0417 and not self.v0416:
            raise ValueError("vision_v0417 requires vision_v0416")
        if self.v0416 and not self.v0415:
            raise ValueError("vision_v0416 requires vision_v0415")
        if self.v0415 and not self.v0414:
            raise ValueError("vision_v0415 requires vision_v0414")
        if self.v0414 and not self.v0412:
            raise ValueError("vision_v0414 requires vision_v0412")
        if self.v0412 and not self.v0411:
            raise ValueError("vision_v0412 requires vision_v0411")
        if self.v0411 and not self.v0410:
            raise ValueError("vision_v0411 requires vision_v0410")
        if self.v0410 and not self.v049:
            raise ValueError("vision_v0410 requires vision_v049")
        if self.v049 and not self.v048:
            raise ValueError("vision_v049 requires dynamic_obstacles and vision_v048")
        self.band_schedstat_every = int(self.declare_parameter("band_schedstat_every", 8).value)
        if not 0 <= self.band_schedstat_every <= 10000:
            raise ValueError("band_schedstat_every must be in [0, 10000]")
        self.project_native = None
        if self.dynamic:
            if not self.isolated or not self.get_parameter("register").value:
                raise ValueError("dynamic_obstacles requires isolated software registration")
            from ._projection import project
            self.project_native = project
        self.perf = PerfProbe(self)
        self.perf.compact_frames = self.v0416
        self.perf.metadata.update(dynamic_obstacles=self.dynamic, vision_v049=self.v049, vision_v0422=self.v0422, vision_v0421=self.v0421, vision_v0420=self.v0420, vision_v0419=self.v0419, vision_v0418=self.v0418, vision_v0417=self.v0417, vision_v0416=self.v0416, vision_v0415=self.v0415, vision_v0414=self.v0414, vision_v0412=self.v0412, vision_v0411=self.v0411, vision_v0410=self.v0410)
        self.perf.metadata.update(raw_subscriptions=1, depth_lanes=2,
                                  mode="isolated" if self.isolated else "shared_ingress")
        self.lanes = []
        protect_startup_profile(self, ("band_schedstat_every", "isolated", "dynamic_obstacles", "capture_guard"))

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
        topic = raw_topics.pop()
        if self.isolated:
            if not g("capture_guard"):
                raise ValueError("isolated depth requires capture guard")
            from std_msgs.msg import UInt8
            from rclpy.clock import Clock, ClockType
            budget = DepthBudget(dynamic=self.dynamic, windowed=self.v048, balanced=self.v049, redistribute=self.v0410, fast_priority=self.v0411, rapid=self.v0412, early=self.v0414, protect=self.v0415, latency=self.v0416, unified=self.v0417, reliable=self.v0418, recovery=self.v0419, guarded=self.v0420, adaptive=self.v0421, lifecycle=self.v0422)
            if self.v0416:
                def on_obstacle_pressure(msg):
                    if msg.data in (2, 3):
                        budget.report_obstacle(msg.data, time.monotonic())
                        self.perf.count(f"obstacle_pressure_rx_{msg.data}")
                self.obstacle_pressure_sub = self.create_subscription(
                    UInt8, "/vision/obstacle_pressure", on_obstacle_pressure, LATEST_ONLY)
            self.pressure_pub = self.create_publisher(UInt8, "/vision/depth_pressure", LATEST_ONLY)
            self.pressure_timer = self.create_timer(
                .05 if self.v0414 else .25, lambda: self.pressure_pub.publish(UInt8(data=budget.pressure(time.monotonic()))),
                clock=Clock(clock_type=ClockType.STEADY_TIME))
            for lane in self.lanes:
                if self.v048:
                    from . import _spatial
                    lane.filt.spatial = _spatial
                    if self.v049:
                        lane.filt.native_select = _spatial.temporal
                    if self.v0410:
                        lane.filt.candidate_filter = _spatial.fill_candidates
                    if self.v049 and lane.k == 2:
                        lane.min2 = _spatial.min2
                lane.filt.direct_mm = self.v0410
                lane.filt.trace_join = self.v0421
                lane.filt.measure_work = self.v0416
                lane.band_schedstat_every = self.band_schedstat_every
                lane.band_frame = 0
                lane.perf.compact_frames = self.v0416
                lane.perf.metadata.update(vision_v0422=self.v0422, vision_v0421=self.v0421, vision_v0420=self.v0420, vision_v0419=self.v0419, vision_v0418=self.v0418, vision_v0417=self.v0417, vision_v0416=self.v0416, vision_v0415=self.v0415, vision_v0414=self.v0414, vision_v0412=self.v0412, vision_v0411=self.v0411, vision_v0410=self.v0410, direct_mm=self.v0410,
                                          band_schedstat_every=self.band_schedstat_every if self.v0416 else 1,
                                          vision_v049=self.v049, native_temporal=self.v049,
                                          native_min2=self.v049 and lane.k == 2)
                lane.perf.metadata.update(native_spatial=self.v048, windowed_budget=self.v048)
                lane.budget = budget
                lane._rate_gate.adaptive = self.v049 and lane.k == 1
                lane.project_native = self.project_native
                lane.perf.metadata.update(isolated=True, native_projection=self.dynamic)
            self.lanes.reverse()  # Notify Fast before HD.
            self.perf.enable_ingress(topic, self.lanes[0].guard)
        self.sub = self.create_subscription(Image, topic, self.on_raw, LATEST_ONLY)

    def on_raw(self, msg):
        self.perf.count("input")
        if self.isolated:
            # Measure DDS callback age independently from slot/registration
            # delay. Each lane still applies its own deadline at dequeue.
            self.perf.admit(self.lanes[0].guard, msg.header)
            if self.v0414:
                stamp = msg.header.stamp
                age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1e-9
                if self.lanes[0].budget.ingress(time.monotonic(), age):
                    self.perf.count("fast_ingress_warning")
        for lane in self.lanes:
            lane.submit_shared_input(msg)
        self.perf.count("fanout")


def spin_isolated(ingress):
    """One executor per node so slow HD registration cannot occupy Fast's executor."""
    stop = threading.Event()
    errors = SimpleQueue()
    workers = []
    main_executor = SingleThreadedExecutor()

    def spin_lane(lane):
        try:
            lane.configure_hd_priority("registration")
            executor = SingleThreadedExecutor()
            try:
                executor.add_node(lane)
                while rclpy.ok() and not stop.is_set():
                    executor.spin_once(timeout_sec=.1)
            finally:
                executor.shutdown()
        except ExternalShutdownException:
            stop.set()
        except Exception as exc:
            errors.put(exc)
            stop.set()

    try:
        main_executor.add_node(ingress)
        for lane in ingress.lanes:
            t = threading.Thread(target=spin_lane, args=(lane,), name=lane.get_name())
            t.start()
            workers.append(t)
        while rclpy.ok() and not stop.is_set():
            main_executor.spin_once(timeout_sec=.1)
    finally:
        stop.set()
        for t in workers:
            t.join()
        main_executor.shutdown()
    if not errors.empty():
        raise RuntimeError("Depth lane failed") from errors.get()


def main(args=None):
    rclpy.init(args=args)
    ingress = None
    executor = None
    try:
        ingress = DepthIngress()
        ingress.create_lanes()
        if ingress.isolated:
            spin_isolated(ingress)
            return
        # Ingress and the two registration callbacks can progress separately;
        # each lane still owns its existing filter and per-band workers.
        executor = MultiThreadedExecutor(num_threads=3)
        for node in [ingress, *ingress.lanes]:
            executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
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
