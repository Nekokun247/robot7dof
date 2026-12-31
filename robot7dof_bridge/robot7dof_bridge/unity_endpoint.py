"""Cổng nối Unity <-> ROS 2: ROS-TCP-Endpoint gốc 0.7.0, sửa những chỗ làm nó sập, cắt kết nối, ăn hết một nhân CPU hoặc gửi trễ.

  ros2 run robot7dof_bridge unity_endpoint                       (mặc định nghe 0.0.0.0, cổng 10000)
  ros2 run robot7dof_bridge unity_endpoint --ros-args -p ROS_TCP_PORT:=10001
  ros2 launch robot7dof_bridge robot.launch.py unity:=true ...   (chạy kèm robot, chết thì tự mở lại)

Bản gốc 0.7.0 và cách sửa:
  1. Unity nối lại (bấm Play lại, rớt mạng) là đăng ký lại mọi topic, bản gốc hủy node cũ đúng lúc executor đang chờ trên node đó
     -> rclpy ném InvalidHandle và cả tiến trình sập. Ở đây: cùng topic, cùng kiểu thì giữ nguyên node cũ.
  2. Unity thôi nghe một topic (đổi kênh ảnh) gửi __remove_subscriber, bản gốc không có lệnh này -> AttributeError, cắt kết nối.
  3. Lệnh lạ hoặc sai tham số cũng cắt kết nối. Ở đây: ghi cảnh báo rồi bỏ qua.
  4. Gọi dịch vụ (Unity lấy lại Planning Scene mỗi 5 s): bản gốc chờ bằng vòng lặp rỗng, ăn trọn một nhân CPU tới khi có câu trả lời, và
     không bao giờ thôi nếu move_group tắt giữa chừng. Ở đây: ngủ chờ, quá CALL_TIMEOUT_S thì bỏ.
  5. Hàng đợi gửi không giới hạn: Unity đứng hình thì ảnh dồn lại, khi chạy tiếp phải xem hết ảnh cũ. Ở đây: ứ hàng thì bỏ ảnh.
  6. Gói nhỏ (góc khớp, trạng thái) bị TCP giữ lại chờ gộp (thuật toán Nagle). Ở đây: TCP_NODELAY.
  7. Tin từ ROS được giải mã rồi mã hóa lại y như cũ. Ở đây: chuyển thẳng các byte gốc.

Hai tham số giảm tải khi chạy cùng thị giác (từ gpt/main, mặc định tắt):
  vision_preview_hz (0 = không giới hạn): mỗi kênh ảnh xem trước (PREVIEWS) gửi Unity nhiều nhất ngần này ảnh mỗi giây. Chỉ bỏ ảnh, không bao
    giờ bỏ trạng thái robot hay vật cản.
  unity_shared_subscriptions (false): mọi topic Unity nghe dùng chung một node, thay cho mỗi topic một node của bản gốc.
"""
import json
import math
import socket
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
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.qos import QoSProfile
    from rclpy.serialization import deserialize_message
    from ros_tcp_endpoint import TcpServer
    from ros_tcp_endpoint.client import ClientThread
    from ros_tcp_endpoint.server import SysCommands
    from ros_tcp_endpoint.service import RosService
    from ros_tcp_endpoint.subscriber import RosSubscriber
    from ros_tcp_endpoint.tcp_sender import UnityTcpSender
except ImportError:
    TcpServer = SysCommands = RosService = RosSubscriber = UnityTcpSender = object

CALL_TIMEOUT_S = 10.0             # dài hơn hạn chờ của Unity (3 s): câu trả lời muộn vẫn được chuyển, Unity tự bỏ
IMAGE_TYPES = ("Image", "CompressedImage")
IMAGE_BACKLOG, BACKLOG = 20, 2000        # số gói đang chờ gửi: quá mức đầu thì bỏ ảnh, quá mức sau (Unity treo hẳn) thì bỏ mọi tin
PREVIEWS = frozenset({
    "/targets/debug", "/targets/debug/compressed", "/obstacles/debug", "/obstacles/debug/compressed",
    "/camera/color/image_raw", "/camera/color/image_raw/compressed", "/camera/color_enhanced/image_raw",
    "/camera/color_enhanced/image_raw/compressed", "/camera/depth/image_raw", "/camera/depth_filtered/image_raw",
    "/camera/depth_fast/image_raw", "/vision/unity/color/compressed"})


class PreviewLimit:
    """Mỗi kênh ảnh trong PREVIEWS nhiều nhất hz ảnh mỗi giây; hz = 0: không giới hạn."""

    def __init__(self, hz=0.0):
        if not math.isfinite(hz) or hz < 0.0:
            raise ValueError("vision_preview_hz phải là số không âm")
        self.period = 1.0 / hz if hz else 0.0
        self.lock, self.due, self.counts = threading.Lock(), {}, {}

    def ok(self, topic, image):
        key = "/" + topic.lstrip("/")
        if not self.period or not image or key not in PREVIEWS:
            return True
        with self.lock:                                           # hai luồng của executor
            now, n = time.monotonic(), self.counts.setdefault(key, [0, 0])
            send = now >= self.due.get(key, 0.0)
            n[0 if send else 1] += 1
            if send:
                self.due[key] = now + self.period
            return send

    def take_counts(self):
        with self.lock:
            c, self.counts = self.counts, {}
        return c


class SafeService(RosService):
    def send(self, data):
        if not self.cli.service_is_ready():
            self.get_logger().warning(f"bỏ qua lời gọi {self.service_topic}: dịch vụ chưa chạy", throttle_duration_sec=30.0)
            return None
        done = threading.Event()
        fut = self.cli.call_async(deserialize_message(data, type(self.req)))
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(CALL_TIMEOUT_S):
            self.cli.remove_pending_request(fut)
            self.get_logger().warning(f"{self.service_topic} không trả lời trong {CALL_TIMEOUT_S:.0f} s", throttle_duration_sec=30.0)
            return None
        try:
            return fut.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f"{self.service_topic} báo lỗi: {type(e).__name__}: {e}")
            return None


class SafeSubscriber(RosSubscriber):
    """Nhận byte gốc (raw) và chuyển thẳng cho Unity."""

    def create_subscription(self, msg_type, topic, callback, qos, **kw):
        return super().create_subscription(msg_type, topic, callback, qos, raw=True, **kw)

    def send(self, data):
        self.tcp_server.forward(self.topic, data, self.msg.__name__ in IMAGE_TYPES)


class SharedSubscription:
    """Như SafeSubscriber, nhưng đăng ký trên node của chính server. Giữ nguyên QoS và thứ tự tin trong từng topic của bản gốc."""

    def __init__(self, topic, msg_type, server):
        self.server, self.active, image = server, True, msg_type.__name__ in IMAGE_TYPES
        self.sub = server.create_subscription(
            msg_type, topic, lambda data: self.active and server.forward(topic, data, image),      # tin còn nằm chờ sau khi đã thôi nghe: bỏ
            QoSProfile(depth=10), callback_group=MutuallyExclusiveCallbackGroup(), raw=True)

    def unregister(self):
        self.active = False
        self.server.destroy_subscription(self.sub)


class SafeSender(UnityTcpSender):
    dropped = 0

    def send_raw(self, topic, data, image=False):
        q = self.queue                                            # luồng khác có thể đặt lại None ngay sau khi kiểm
        if q is None:
            return
        if q.qsize() > (IMAGE_BACKLOG if image else BACKLOG):
            self.dropped += 1
            return
        name = topic.encode("utf-8")
        q.put(b"".join((len(name).to_bytes(4, "little"), name, len(data).to_bytes(4, "little"), data)))


class SafeCommands(SysCommands):
    def __init__(self, tcp_server):
        super().__init__(tcp_server)
        self._types = {}

    def _register(self, table, topic, name, ext, make):
        """Cùng topic, cùng kiểu: dùng tiếp node đang có. Khác kiểu: thay node."""
        if topic in table and self._types.get((id(table), topic)) == (name, ext):
            return
        cls = self.resolve_message_name(name, ext) if topic and name else None
        if cls is None:
            self.tcp_server.logwarn(f"không đăng ký được '{topic}': không có kiểu '{name}'")
            return
        self._remove(table, topic)
        node = make(cls)
        table[topic] = node
        self._types[(id(table), topic)] = (name, ext)
        if self.tcp_server.executor is not None and not isinstance(node, SharedSubscription):
            self.tcp_server.executor.add_node(node)
        self.tcp_server.loginfo(f"đăng ký {topic} ({name})")

    def subscribe(self, topic, message_name):
        kind = SharedSubscription if getattr(self.tcp_server, "shared", False) else SafeSubscriber
        self._register(self.tcp_server.subscribers_table, topic, message_name, "msg", lambda c: kind(topic, c, self.tcp_server))

    def ros_service(self, topic, message_name):
        self._register(self.tcp_server.ros_services_table, topic, message_name, "srv", lambda c: SafeService(topic, c))

    def publish(self, topic, message_name, queue_size=10, latch=False):
        from ros_tcp_endpoint.publisher import RosPublisher
        self._register(self.tcp_server.publishers_table, topic, message_name, "msg",
                       lambda c: RosPublisher(topic, c, queue_size=queue_size, latch=latch))

    def unity_service(self, topic, message_name):
        from ros_tcp_endpoint.unity_service import UnityService
        self._register(self.tcp_server.unity_services_table, topic, message_name, "srv", lambda c: UnityService(str(topic), c, self.tcp_server))

    def _remove(self, table, topic):
        node = table.pop(topic, None)
        self._types.pop((id(table), topic), None)
        if node is None:
            return
        if self.tcp_server.executor is not None and not isinstance(node, SharedSubscription):
            self.tcp_server.executor.remove_node(node)           # rút khỏi executor trước, hủy sau
        node.unregister()
        self.tcp_server.loginfo(f"thôi dùng {topic}")

    def remove_subscriber(self, topic):
        self._remove(self.tcp_server.subscribers_table, topic)

    def remove_publisher(self, topic):
        self._remove(self.tcp_server.publishers_table, topic)

    def remove_ros_service(self, topic):
        self._remove(self.tcp_server.ros_services_table, topic)

    def remove_unity_service(self, topic):
        self._remove(self.tcp_server.unity_services_table, topic)


class SafeTcpServer(TcpServer):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.shared = bool(self.declare_parameter("unity_shared_subscriptions", False).value)
        self.preview = PreviewLimit(float(self.declare_parameter("vision_preview_hz", 0.0).value))
        self.syscommands = SafeCommands(self)
        self.unity_tcp_sender = SafeSender(self)
        self.sock = None
        if self.preview.period:
            self.create_timer(10.0, self.report_preview)

    def report_preview(self):
        c = self.preview.take_counts()
        if c:
            self.loginfo("ảnh xem trước 10 s qua [gửi, bỏ]: " + ", ".join(f"{k} {v}" for k, v in sorted(c.items())))

    def forward(self, topic, data, image):
        """Byte gốc của một tin ROS -> Unity. Ảnh vượt giới hạn thì bỏ trước khi chép."""
        if self.preview.ok(topic, image):
            self.unity_tcp_sender.send_raw(topic, bytes(data), image)

    def open(self):
        """Mở cổng ngay ở luồng chính: cổng đang bị chiếm thì báo rõ rồi thoát, không chạy tiếp mà không ai nối vào được."""
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.tcp_ip, self.tcp_port))
        self.sock.listen(self.connections)
        self.loginfo(f"chờ Unity ở {self.tcp_ip}:{self.tcp_port}")

    def listen_loop(self):
        while True:
            try:
                conn, (ip, port) = self.sock.accept()
            except OSError as e:
                if self.sock.fileno() < 0:
                    return
                self.logerr(f"lỗi khi nhận kết nối: {e}")
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            t = ClientThread(conn, self, ip, port)
            t.daemon = True                                       # tắt node không phải chờ Unity ngắt trước
            t.start()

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
                if not isinstance(node, SharedSubscription):      # đăng ký chung nằm ngay trên node server
                    executor.add_node(node)
        self.spin_forever(executor.spin)


def main(args=None):
    if TcpServer is object:
        sys.exit("chưa có gói ros_tcp_endpoint trong workspace (nhánh main-ros2 của Unity-Technologies/ROS-TCP-Endpoint)")
    rclpy.init(args=args)
    server = SafeTcpServer("UnityEndpoint")
    try:
        server.open()
    except OSError as e:
        rclpy.try_shutdown()
        sys.exit(f"không mở được cổng {server.tcp_port}: {e}. Đã có một unity_endpoint hoặc ros_tcp_endpoint khác đang chạy?")
    server.start()
    try:
        server.setup_executor()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.sock.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
