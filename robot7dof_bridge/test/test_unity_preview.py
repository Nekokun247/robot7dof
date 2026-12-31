"""Giới hạn ảnh gửi Unity và đăng ký dùng chung: thử với ros_tcp_endpoint thật, một client TCP giả làm Unity và tin ROS thật."""
import json
import socket
import struct
import threading
import time

import pytest

from robot7dof_bridge.unity_endpoint import PreviewLimit

IMG, STATE = "/targets/debug/compressed", "/joint_states"


def test_chi_gioi_han_anh_xem_truoc(monkeypatch):
    t = [1.0]
    monkeypatch.setattr("robot7dof_bridge.unity_endpoint.time.monotonic", lambda: t[0])
    p = PreviewLimit(5.0)
    assert [p.ok(IMG, True) for _ in range(3)] == [True, False, False]
    assert [p.ok("camera/color/image_raw", True) for _ in range(2)] == [True, False]        # thiếu dấu / vẫn là cùng kênh, tính riêng từng kênh
    assert all(p.ok(x, False) for x in (STATE, IMG) for _ in range(3))                       # không phải ảnh: không bao giờ bỏ
    assert all(p.ok("/anh_khac", True) for _ in range(3))
    assert p.take_counts()[IMG] == [1, 2] and p.take_counts() == {}
    t[0] = 1.21
    assert p.ok(IMG, True)


def test_mac_dinh_khong_gioi_han_va_so_sai():
    assert all(PreviewLimit().ok(IMG, True) for _ in range(50))
    for hz in (-1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            PreviewLimit(hz)


def _cmd(name, **k):
    n, d = name.encode(), json.dumps(k).encode() + b"\0"
    return struct.pack("<I", len(n)) + n + struct.pack("<I", len(d)) + d


class Unity:
    """Client TCP nói đúng giao thức của ROS-TCP-Connector."""

    def __init__(self, port):
        self.s = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.got, self.on = [], True
        threading.Thread(target=self._run, daemon=True).start()

    def _read(self, n):
        b = b""
        while len(b) < n:
            c = self.s.recv(n - len(b))
            if not c:
                raise OSError
            b += c
        return b

    def _run(self):
        try:
            while self.on:
                name = self._read(struct.unpack("<I", self._read(4))[0]).decode()
                self.got.append((name, self._read(struct.unpack("<I", self._read(4))[0])))
        except OSError:
            pass

    def sub(self, topic, kind):
        self.s.sendall(_cmd("__subscribe", topic=topic, message_name=kind))

    def unsub(self, topic):
        self.s.sendall(_cmd("__remove_subscriber", topic=topic))

    def count(self, topic):
        return sum(t == topic for t, _ in self.got)

    def close(self):
        self.on = False
        self.s.close()


@pytest.fixture(params=[False, True], ids=["rieng", "chung"])
def endpoint(request):
    pytest.importorskip("ros_tcp_endpoint")
    import rclpy
    from robot7dof_bridge.unity_endpoint import SafeTcpServer
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    rclpy.try_shutdown()                                          # bài thử khác có thể để ngữ cảnh mở
    rclpy.init(args=["--ros-args", "-p", f"ROS_TCP_PORT:={port}", "-p", "ROS_IP:=127.0.0.1", "-p", "vision_preview_hz:=5.0",
                     "-p", f"unity_shared_subscriptions:={str(request.param).lower()}"])
    srv = SafeTcpServer("thu_endpoint")
    srv.open()
    srv.start()
    th = threading.Thread(target=lambda: _quiet(srv.setup_executor), daemon=True)
    th.start()
    yield srv, port, request.param
    srv.sock.close()
    for topic in list(srv.subscribers_table):                     # hủy hẳn, không thì ca sau còn thấy đăng ký của ca này
        srv.syscommands.remove_subscriber(topic)
    rclpy.try_shutdown()
    th.join(timeout=5)
    srv.destroy_node()


def _quiet(fn):
    try:
        fn()
    except Exception:  # noqa: BLE001      tắt giữa chừng
        pass


def _until(fn, s=8.0):
    end = time.time() + s
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.02)
    return False


def test_qua_tcp_that(endpoint):
    """Ảnh 30 Hz bị giới hạn còn khoảng 5 Hz, trạng thái không mất tin nào, byte tới Unity giải mã đúng, thôi nghe / nghe lại / nối lại đều chạy."""
    import rclpy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage, JointState
    srv, port, shared = endpoint
    node = rclpy.create_node("thu_phat")
    pi, ps = node.create_publisher(CompressedImage, IMG, 10), node.create_publisher(JointState, STATE, 10)
    u = Unity(port)
    u.sub(IMG, "sensor_msgs/CompressedImage")
    u.sub(STATE, "sensor_msgs/JointState")
    assert _until(lambda: pi.get_subscription_count() == 1 and ps.get_subscription_count() == 1)
    assert len(srv.subscribers_table) == 2 and all((type(n).__name__ == "SharedSubscription") == shared for n in srv.subscribers_table.values())

    def play(n, img=True):
        for i in range(n):
            if img:
                pi.publish(CompressedImage(format="jpeg", data=bytes([i % 256]) * 20000))
            m = JointState(name=["j1"], position=[float(i)])
            ps.publish(m)
            time.sleep(1 / 30)
    play(60)
    assert _until(lambda: u.count(STATE) == 60)
    assert 8 <= u.count(IMG) <= 12
    pos = [deserialize_message(d, JointState).position[0] for t, d in u.got if t == STATE]
    assert pos == [float(i) for i in range(60)]
    assert all(len(deserialize_message(d, CompressedImage).data) == 20000 for t, d in u.got if t == IMG)

    u.unsub(IMG)
    assert _until(lambda: pi.get_subscription_count() == 0)
    n = u.count(IMG)
    play(10)
    assert _until(lambda: u.count(STATE) == 70) and u.count(IMG) == n
    u.sub(IMG, "sensor_msgs/CompressedImage")
    assert _until(lambda: pi.get_subscription_count() == 1)
    u.close()                                                     # Unity nối lại: đăng ký lại không được tạo thêm node
    v = Unity(port)
    v.sub(IMG, "sensor_msgs/CompressedImage")
    v.sub(STATE, "sensor_msgs/JointState")
    time.sleep(0.8)
    assert pi.get_subscription_count() == 1 and ps.get_subscription_count() == 1
    play(15)
    assert _until(lambda: v.count(STATE) >= 15) and v.count(IMG) >= 1
    v.close()
    node.destroy_node()
