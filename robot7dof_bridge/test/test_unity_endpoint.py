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
    monkeypatch.setattr("ros_tcp_endpoint.server.RosSubscriber", lambda *a: Node(s.log))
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
    assert srv.subscribers_table["/a"] is not n


def test_thoi_nghe_rut_truoc_huy_sau(srv):
    srv.cmd("subscribe", topic="/a", message_name="std_msgs/String")
    srv.cmd("remove_subscriber", topic="/a")
    srv.cmd("remove_subscriber", topic="/a")
    assert srv.log == ["them", "rut", "huy"] and not srv.subscribers_table and not srv.warn


def test_lenh_la_va_sai_tham_so_chi_canh_bao(srv):
    srv.cmd("khong_co")
    srv.cmd("subscribe", sai=1)
    srv.cmd("subscribe", topic="/a", message_name="")
    assert len(srv.warn) == 4 and not srv.subscribers_table


def test_invalid_handle_chay_tiep(srv):
    n = []

    def spin():
        n.append(1)
        if len(n) < 3:
            raise InvalidHandle("x")
    srv.spin_forever(spin, ok=lambda: len(n) < 3)
    assert len(n) == 3
