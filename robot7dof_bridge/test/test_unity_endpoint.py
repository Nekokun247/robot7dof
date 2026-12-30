"""unity_endpoint: đổi kênh ảnh, nối lại, lệnh lạ không được cắt kết nối hay làm sập tiến trình."""
import json

import pytest

pytest.importorskip("ros_tcp_endpoint")
from rclpy._rclpy_pybind11 import InvalidHandle

from robot7dof_bridge.unity_endpoint import SafeCommands, SafeTcpServer


class Node:
    def __init__(self, log):
        self.log = log

    def unregister(self):
        self.log.append("huy")


class Exec:
    def __init__(self, log):
        self.log = log

    def add_node(self, n):
        self.log.append("them")

    def remove_node(self, n):
        self.log.append("rut")


class Server:
    handle_syscommand = SafeTcpServer.handle_syscommand
    spin_forever = SafeTcpServer.spin_forever

    def __init__(self):
        self.log, self.warn = [], []
        self.subscribers_table, self.publishers_table, self.ros_services_table, self.unity_services_table = {}, {}, {}, {}
        self.executor = Exec(self.log)
        self.syscommands = SafeCommands(self)

    def loginfo(self, t): pass
    def logwarn(self, t): self.warn.append(t)
    logerr = send_unity_error = logwarn

    def unregister_node(self, n):
        self.log.append("huy_kieu_cu")

    def cmd(self, name, **k):
        self.handle_syscommand("__" + name, json.dumps(k).encode() + b"\0")


@pytest.fixture
def srv(monkeypatch):
    s = Server()
    monkeypatch.setattr("robot7dof_bridge.unity_endpoint.SafeSubscriber", lambda *a: Node(s.log))
    return s


def test_dang_ky_lai_giu_node_cu(srv):
    srv.cmd("subscribe", topic="/a", message_name="std_msgs/String")
    n = srv.subscribers_table["/a"]
    srv.cmd("subscribe", topic="/a", message_name="std_msgs/String")
    assert srv.subscribers_table["/a"] is n and srv.log == ["them"]


def test_doi_kieu_thi_dang_ky_moi(srv):
    srv.cmd("subscribe", topic="/a", message_name="std_msgs/String")
    n = srv.subscribers_table["/a"]
    srv.cmd("subscribe", topic="/a", message_name="std_msgs/Bool")
    assert srv.subscribers_table["/a"] is not n and srv.log == ["them", "rut", "huy", "them"]


def test_thoi_nghe_rut_truoc_huy_sau(srv):
    srv.cmd("subscribe", topic="/a", message_name="std_msgs/String")
    srv.cmd("remove_subscriber", topic="/a")
    srv.cmd("remove_subscriber", topic="/a")
    assert srv.log == ["them", "rut", "huy"] and not srv.subscribers_table and not srv.warn


def test_lenh_la_va_sai_tham_so_chi_canh_bao(srv):
    srv.cmd("khong_co")
    srv.cmd("subscribe", sai=1)
    srv.cmd("subscribe", topic="/a", message_name="")
    assert len(srv.warn) == 3 and not srv.subscribers_table


def test_invalid_handle_chay_tiep(srv):
    n = []

    def spin():
        n.append(1)
        if len(n) < 3:
            raise InvalidHandle("x")
    srv.spin_forever(spin, ok=lambda: len(n) < 3)
    assert len(n) == 3


class Cli:
    def __init__(self, fut):
        self.fut, self.bo = fut, 0

    def service_is_ready(self): return True
    def call_async(self, m): return self.fut
    def remove_pending_request(self, f): self.bo += 1


def service(monkeypatch, fut, timeout):
    from robot7dof_bridge import unity_endpoint as ue
    monkeypatch.setattr(ue, "CALL_TIMEOUT_S", timeout)
    monkeypatch.setattr(ue, "deserialize_message", lambda d, t: d)
    s = ue.SafeService.__new__(ue.SafeService)
    s.cli, s.req, s.service_topic = Cli(fut), object(), "/s"
    s.get_logger = lambda: type("L", (), {"warning": staticmethod(lambda *a, **k: None)})()
    return s


def test_dich_vu_cham_khong_an_cpu(monkeypatch):
    import threading
    import time

    from rclpy.task import Future
    f = Future()
    threading.Timer(0.5, lambda: f.set_result("xong")).start()
    c0 = time.thread_time()
    assert service(monkeypatch, f, 5.0).send(b"") == "xong"
    assert time.thread_time() - c0 < 0.05


def test_dich_vu_khong_tra_loi_thi_bo(monkeypatch):
    from rclpy.task import Future
    s = service(monkeypatch, Future(), 0.05)
    assert s.send(b"") is None and s.cli.bo == 1


def test_u_hang_thi_bo_anh_truoc():
    from queue import Queue

    from robot7dof_bridge import unity_endpoint as ue
    s = ue.SafeSender(None)
    s.send_raw("/a", b"x")                                       # chưa có Unity: bỏ qua
    s.queue = Queue()
    for _ in range(ue.IMAGE_BACKLOG + 5):
        s.send_raw("/anh", b"x", image=True)
    s.send_raw("/joint_states", b"abc")
    assert s.queue.qsize() == ue.IMAGE_BACKLOG + 2 and s.dropped == 4
    for _ in range(ue.IMAGE_BACKLOG + 1):
        s.queue.get()
    assert s.queue.get() == b"\x0d\0\0\0/joint_states\x03\0\0\0abc"
