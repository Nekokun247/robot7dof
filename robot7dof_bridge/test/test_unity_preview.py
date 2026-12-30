"""Exercise the outbound ROS-TCP callback without a ROS graph or TCP client."""
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
import pytest


def test_preview_only(monkeypatch):
    sent = []
    shared = False
    hz = 5.
    clock = SimpleNamespace(monotonic=lambda: 1.)

    class FakeServer:
        def create_timer(self, interval, fn):
            assert interval == 10.
            return fn

        def get_logger(self):
            return SimpleNamespace(info=lambda msg: None)

        def declare_parameter(self, name, default):
            if name == "unity_shared_subscriptions":
                return SimpleNamespace(value=shared)
            assert name == "vision_preview_hz" and default == 0.
            return SimpleNamespace(value=hz)

        def send_unity_message(self, topic, message):
            sent.append(topic)

    class Commands:
        def __init__(self, server):
            self.tcp_server = server

    class Image:
        pass

    class Jpeg:
        pass

    for module, attrs in {
        "rclpy": dict(ok=lambda: True),
        "rclpy.callback_groups": dict(MutuallyExclusiveCallbackGroup=object),
        "rclpy.executors": dict(ExternalShutdownException=Exception, MultiThreadedExecutor=object),
        "ros_tcp_endpoint": dict(TcpServer=FakeServer),
        "ros_tcp_endpoint.server": dict(SysCommands=Commands),
        "sensor_msgs.msg": dict(Image=Image, CompressedImage=Jpeg),
    }.items():
        monkeypatch.setitem(sys.modules, module, SimpleNamespace(**attrs))
    ns = runpy.run_path(str(Path(__file__).parents[1]/"robot7dof_bridge"/"unity_endpoint.py"))
    server = ns["SafeTcpServer"]
    monkeypatch.setitem(server.send_unity_message.__globals__, "time", clock)
    endpoint = server()
    topic = "/targets/debug/compressed"
    for _ in range(3):
        endpoint.send_unity_message(topic, Jpeg())
        endpoint.send_unity_message("camera/color/image_raw", Image())
        endpoint.send_unity_message("/joint_states", object())
        endpoint.send_unity_message("/estop", object())
        endpoint.send_unity_message("/other", Image())
        endpoint.send_unity_message(topic, object())
    assert sent.count(topic) == 4 and sent.count("camera/color/image_raw") == 1
    assert all(sent.count(k) == 3 for k in ("/joint_states", "/estop", "/other"))
    assert endpoint.preview_counts[topic] == [1, 2]
    endpoint.preview_timer()
    assert not endpoint.preview_counts
    clock.monotonic = lambda: 1.21
    endpoint.send_unity_message(topic, Jpeg())
    assert sent.count(topic) == 5
    hz = 0.
    legacy = server()
    for _ in range(2):
        legacy.send_unity_message(topic, Jpeg())
    assert sent.count(topic) == 7
    for hz in (-1., float("nan"), float("inf")):
        with pytest.raises(ValueError):
            server()

    shared, hz = True, 5.
    endpoint = server()
    created, removed = [], []
    endpoint.create_subscription = lambda cls, topic, fn, depth, callback_group: (
        created.append((topic, fn, depth, callback_group)) or fn)
    endpoint.destroy_subscription = removed.append
    endpoint.loginfo = lambda msg: None
    cmd = endpoint.syscommands
    cmd.resolve_message_name = lambda name: Jpeg
    cmd.subscribe(topic, "A")
    cmd.subscribe(topic, "A")
    assert len(created) == 1 and created[0][2] == 10
    cmd.subscribe(topic, "B")
    assert removed == [created[0][1]]
    created[0][1](object())
    assert sent.count(topic) == 7
    created[1][1](object())
    assert sent.count(topic) == 8
    cmd.remove_subscriber(topic)
    cmd.remove_subscriber(topic)
    created[1][1](object())
    assert sent.count(topic) == 8 and len(removed) == 2
    cmd.subscribe(topic, "A")
    created[2][1](Jpeg())
    assert sent.count(topic) == 9
