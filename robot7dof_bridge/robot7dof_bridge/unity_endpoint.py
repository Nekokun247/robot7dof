"""Cổng nối Unity <-> ROS 2: ROS-TCP-Endpoint gốc, sửa ba chỗ làm nó sập hoặc cắt kết nối giữa lúc vận hành.

  ros2 run robot7dof_bridge unity_endpoint                       (mặc định nghe 0.0.0.0, cổng 10000)
  ros2 run robot7dof_bridge unity_endpoint --ros-args -p ROS_TCP_PORT:=10001

Bản gốc 0.7.0:
  1. Unity nối lại (bấm Play lại, rớt mạng) là đăng ký lại mọi topic, bản gốc hủy node cũ đúng lúc executor đang chờ trên node đó
     -> rclpy ném InvalidHandle và cả tiến trình sập. Ở đây: cùng topic, cùng kiểu thì giữ nguyên node cũ.
  2. Unity thôi nghe một topic (đổi kênh ảnh) gửi __remove_subscriber, bản gốc không có lệnh này -> AttributeError, cắt kết nối.
  3. Lệnh lạ hoặc sai tham số cũng cắt kết nối. Ở đây: ghi cảnh báo rồi bỏ qua.
"""
import json
import math
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

try:
    from rclpy._rclpy_pybind11 import InvalidHandle
except ImportError:                                               # rclpy bản khác: không có thì không có gì để bắt
    class InvalidHandle(Exception):
        pass

try:
    from ros_tcp_endpoint import TcpServer
    from ros_tcp_endpoint.server import SysCommands
except ImportError:
    TcpServer, SysCommands = object, object


class SafeCommands(SysCommands):
    def _keep(self, table, topic, name, ext="msg"):
        """True: topic đã đăng ký đúng kiểu này, dùng tiếp node đang có."""
        node = table.get(topic)
        return node is not None and self._types.get((id(table), topic)) == (name, ext)

    def _register(self, table, topic, name, ext, make):
        if self._keep(table, topic, name, ext):
            return
        make()
        if topic in table:
            self._types[(id(table), topic)] = (name, ext)

    def __init__(self, tcp_server):
        super().__init__(tcp_server)
        self._types = {}
        # Shared subscriptions belong to the server, not the upstream table
        # of independent nodes (which the executor adds/destroys separately).
        self._shared = {}
        self._lock = threading.RLock()

    def subscribe(self, topic, message_name):
        if self.tcp_server.shared_subscriptions:
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            server = self.tcp_server
            with self._lock:
                old = self._shared.get(topic)
                if old and old[0] == message_name:
                    return
                cls = self.resolve_message_name(message_name) if topic else None
                if cls is None:
                    server.send_unity_error(f"Invalid subscription {topic} ({message_name})")
                    return
                # Preserve upstream depth-10 QoS and per-topic exclusion.
                # A queued callback from a removed generation must not forward.
                token = object()

                def forward(msg):
                    with self._lock:
                        entry = self._shared.get(topic)
                        if entry is None or entry[2] is not token:
                            return
                    server.send_unity_message(topic, msg)

                sub = server.create_subscription(cls, topic, forward, 10,
                                                 callback_group=MutuallyExclusiveCallbackGroup())
                self._shared[topic] = (message_name, sub, token)
                if old:
                    server.destroy_subscription(old[1])
                server.loginfo(f"RegisterSubscriber({topic}, {cls}) OK [shared]")
            return
        self._register(self.tcp_server.subscribers_table, topic, message_name, "msg", lambda: super(SafeCommands, self).subscribe(topic, message_name))

    def publish(self, topic, message_name, queue_size=10, latch=False):
        self._register(self.tcp_server.publishers_table, topic, message_name, "msg",
                       lambda: super(SafeCommands, self).publish(topic, message_name, queue_size, latch))

    def ros_service(self, topic, message_name):
        self._register(self.tcp_server.ros_services_table, topic, message_name, "srv", lambda: super(SafeCommands, self).ros_service(topic, message_name))

    def unity_service(self, topic, message_name):
        self._register(self.tcp_server.unity_services_table, topic, message_name, "srv",
                       lambda: super(SafeCommands, self).unity_service(topic, message_name))

    def _remove(self, table, topic):
        node = table.pop(topic, None)
        self._types.pop((id(table), topic), None)
        if node is None:
            return
        if self.tcp_server.executor is not None:
            self.tcp_server.executor.remove_node(node)           # rút khỏi executor trước, hủy sau
        node.unregister()
        self.tcp_server.loginfo(f"Thôi nghe / phát {topic}")

    def remove_subscriber(self, topic):
        if self.tcp_server.shared_subscriptions:
            with self._lock:
                old = self._shared.pop(topic, None)
                if old:
                    self.tcp_server.destroy_subscription(old[1])
            return
        self._remove(self.tcp_server.subscribers_table, topic)

    def remove_publisher(self, topic):
        self._remove(self.tcp_server.publishers_table, topic)

    def remove_ros_service(self, topic):
        self._remove(self.tcp_server.ros_services_table, topic)

    def remove_unity_service(self, topic):
        self._remove(self.tcp_server.unity_services_table, topic)


# Only these outbound previews may be dropped before TCP serialization.
_PREVIEWS = frozenset({
    "/targets/debug", "/targets/debug/compressed", "/obstacles/debug",
    "/obstacles/debug/compressed", "/camera/color/image_raw",
    "/camera/color/image_raw/compressed", "/camera/color_enhanced/image_raw",
    "/camera/color_enhanced/image_raw/compressed", "/camera/depth/image_raw",
    "/camera/depth_filtered/image_raw", "/camera/depth_fast/image_raw",
})


class SafeTcpServer(TcpServer):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.shared_subscriptions = self.declare_parameter("unity_shared_subscriptions", False).value
        self.syscommands = SafeCommands(self)
        hz = self.declare_parameter("vision_preview_hz", 0.0).value
        if not math.isfinite(hz) or hz < 0:
            raise ValueError("vision_preview_hz must be finite and nonnegative")
        self.preview_period = 1.0 / hz if hz else 0.
        if hz:
            from sensor_msgs.msg import Image, CompressedImage
            self.preview_types = (Image, CompressedImage)
            self.preview_lock = threading.Lock()
            self.preview_due = {}
            self.preview_counts = {}
            self.preview_timer = self.create_timer(10., self.report_preview)

    def wait_for_scene(self):
        """Optional discovery barrier before accepting Unity connections."""
        timeout = self.declare_parameter("unity_scene_wait_s", 0.0).value
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("unity_scene_wait_s must be finite and nonnegative")
        required = self.declare_parameter("unity_require_scene", False).value is True
        if not timeout:
            if required:
                raise ValueError("unity_require_scene requires positive unity_scene_wait_s")
            return
        from moveit_msgs.srv import GetPlanningScene
        client = self.create_client(GetPlanningScene, "/get_planning_scene")
        try:
            if client.wait_for_service(timeout_sec=timeout):
                self.get_logger().info("/get_planning_scene ready before Unity startup")
            elif rclpy.ok() and required:
                raise TimeoutError(f"/get_planning_scene unavailable after {timeout:g}s, Unity port remains closed")
            elif rclpy.ok():
                self.logwarn(f"/get_planning_scene unavailable after {timeout:g}s, starting Unity in degraded mode")
        finally:
            self.destroy_client(client)

    def report_preview(self):
        with self.preview_lock:
            counts, self.preview_counts = self.preview_counts, {}
        self.get_logger().info(f"Unity preview [forwarded, skipped] last interval: {counts}")

    def send_unity_message(self, topic, message):
        if self.preview_period and isinstance(message, self.preview_types):
            key = "/" + topic.lstrip("/")
            if key in _PREVIEWS:
                with self.preview_lock:
                    now = time.monotonic()
                    counts = self.preview_counts.setdefault(key, [0, 0])
                    if now < self.preview_due.get(key, 0.):
                        counts[1] += 1
                        return
                    counts[0] += 1
                    self.preview_due[key] = now + self.preview_period
        return super().send_unity_message(topic, message)

    def handle_syscommand(self, topic, data):
        name = topic[2:]
        fn = None if name.startswith("_") else getattr(self.syscommands, name, None)
        if fn is None:
            self.logwarn(f"bỏ qua lệnh lạ của Unity: {topic}")
            return
        try:
            fn(**json.loads(data.decode("utf-8")[:-1]))
        except Exception as e:  # noqa: BLE001                    một lệnh hỏng không được cắt cả kết nối
            self.logerr(f"lệnh {topic} của Unity bị lỗi, bỏ qua: {type(e).__name__}: {e}")

    def spin_forever(self, spin, ok=rclpy.ok):
        """Node vừa bị hủy trong lúc executor đang chờ thì chạy tiếp, không thoát."""
        while ok():
            try:
                spin()
            except InvalidHandle as e:
                self.logwarn(f"bỏ qua node vừa bị hủy: {e}")

    def setup_executor(self):
        executor = MultiThreadedExecutor(2)                       # biến cục bộ: Node.executor chỉ giữ tham chiếu yếu
        executor.add_node(self)
        for table in (self.publishers_table, self.subscribers_table, self.ros_services_table, self.unity_services_table):
            for node in list(table.values()):
                executor.add_node(node)
        self.spin_forever(executor.spin)


def main(args=None):
    if TcpServer is object:
        sys.exit("chưa có gói ros_tcp_endpoint trong workspace (nhánh main-ros2 của Unity-Technologies/ROS-TCP-Endpoint)")
    rclpy.init(args=args)
    server = SafeTcpServer("UnityEndpoint")
    try:
        server.wait_for_scene()
        if rclpy.ok():
            server.start()
            server.setup_executor()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
