"""Chạy bridge_node.py thật với ROS GIẢ và robot ảo: bắt lỗi gõ sai tên, sai kiểu, sai dấu thời gian mà không cần cài ROS.
Không thay cho việc chạy trên robot: QoS, luồng của executor và MoveIt không có ở đây."""
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "robot7dof_bridge")]


class Stamp(types.SimpleNamespace):
    pass


class Msg:
    """Thông điệp ROS giả: thuộc tính nào chưa có thì tự sinh."""

    def __init__(self, **k):
        self.__dict__.update(k)

    def __getattr__(self, n):
        if n.startswith("__"):
            raise AttributeError(n)
        v = Msg()
        self.__dict__[n] = v
        return v


class Duration:
    def __init__(self, seconds=0.0):
        self.ns = round(seconds * 1e9)


class Time:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, d):
        return Time(self.nanoseconds - d.ns)

    def to_msg(self):
        return Stamp(sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)


class Pub:
    def __init__(self):
        self.out = []

    def publish(self, m):
        self.out.append(m)


CLOCK_SHIFT_NS = 7 * 10**9                       # đồng hồ ROS cố ý lệch 7 s so với giờ máy
PARAMS = {"sim": True}


class Node:
    def __init__(self, _name):
        self.par, self.srv, self.logs = {}, {}, []

    def declare_parameter(self, n, v, _d=None):
        self.par[n] = PARAMS.get(n, v)

    def get_parameter(self, n):
        return types.SimpleNamespace(value=self.par[n])

    def get_logger(self):
        f = lambda lv: (lambda m: self.logs.append((lv, m)))                # noqa: E731
        return types.SimpleNamespace(info=f("info"), warn=f("warn"), error=f("error"), fatal=f("fatal"))

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: Time(time.time_ns() + CLOCK_SHIFT_NS))

    def create_publisher(self, *_a, **_k):
        return Pub()

    def create_timer(self, *_a, **_k):
        pass

    create_subscription = create_timer

    def create_service(self, _t, name, cb, **_k):
        self.srv[name] = cb


@pytest.fixture(scope="module")
def mod():
    try:
        import rclpy                             # noqa: F401
        pytest.skip("có ROS thật: dùng ROS thật để thử")
    except ImportError:
        pass
    names = {}

    def m(name, **k):
        names[name] = types.ModuleType(name)
        names[name].__dict__.update(k)
    anyc = type("AnyC", (), {"__init__": lambda self, *a, **k: None})
    m("rclpy")
    m("rclpy.action", ActionServer=anyc, CancelResponse=Msg(ACCEPT=1), GoalResponse=Msg(ACCEPT=1, REJECT=0))
    m("rclpy.callback_groups", MutuallyExclusiveCallbackGroup=anyc, ReentrantCallbackGroup=anyc)
    m("rclpy.duration", Duration=Duration)
    m("rclpy.executors", MultiThreadedExecutor=anyc)
    m("rclpy.node", Node=Node)
    m("rcl_interfaces")
    m("rcl_interfaces.msg", ParameterDescriptor=anyc)
    fjt = type("FJT", (), {"Result": type("R", (Msg,), dict(SUCCESSFUL=0, INVALID_GOAL=-1, GOAL_TOLERANCE_VIOLATED=-5,
                                                            PATH_TOLERANCE_VIOLATED=-4)), "Feedback": Msg})
    for a, k in (("control_msgs", dict(FollowJointTrajectory=fjt)), ("sensor_msgs", dict(JointState=Msg)),
                 ("std_msgs", dict(Bool=Msg, String=Msg, UInt16=Msg)), ("std_srvs", dict(Trigger=Msg))):
        m(a)
        m(a + (".action" if a == "control_msgs" else ".srv" if a == "std_srvs" else ".msg"), **k)
    sys.modules.update(names)
    try:
        from robot7dof_bridge import bridge_node
        yield bridge_node
    finally:
        for n in names:
            sys.modules.pop(n, None)
        sys.modules.pop("robot7dof_bridge.bridge_node", None)


def sec(st):
    return st.sec + st.nanosec * 1e-9 - CLOCK_SHIFT_NS * 1e-9


@pytest.fixture
def node(mod):
    n = mod.RobotBridgeNode()
    n.br.wait_state()
    yield n
    n.br.on_log = lambda *_: None
    n.br.link.close()


def goal(q0, q1, T=1.0):
    pt = lambda t, q: Msg(positions=list(q), velocities=[0.0] * 7, accelerations=[0.0] * 7,       # noqa: E731
                          time_from_start=Msg(sec=int(t), nanosec=int((t % 1) * 1e9)))
    g = Msg(trajectory=Msg(joint_names=[f"joint{i}" for i in range(1, 8)], points=[pt(0.0, q0), pt(T, q1)]))
    h = Msg(request=g, is_cancel_requested=False, state="")
    h.succeed = lambda: setattr(h, "state", "ok")
    h.abort = lambda: setattr(h, "state", "abort")
    h.publish_feedback = lambda f: None
    return h


def test_idle_stamp_is_now_and_strictly_increasing(node):
    for _ in range(20):
        node._publish()
    t = [sec(m.header.stamp) for m in node.pub.out]
    assert len(t) == 20 and all(b > a for a, b in zip(t, t[1:])) and abs(t[-1] - time.time()) < 0.1


def test_moving_uses_measurement_time(node, monkeypatch):
    """Robot chạy: đúng vị trí đã ghép và đúng lúc ĐO; không bao giờ lùi thời gian khi chuyển qua lại."""
    node._publish()
    s = node.br.state()
    monkeypatch.setattr(node.br, "busy", lambda: True)
    time.sleep(0.06)
    now = time.time()
    s2 = type(s)(**{**s.__dict__, "stamp": now, "meas_stamp": now - 0.03, "meas_deg": [1.0, 2, 3, 4, 5, 6, 7]})
    monkeypatch.setattr(node.br, "state", lambda: s2)
    node._publish()
    m = node.pub.out[-1]
    assert abs(sec(m.header.stamp) - (now - 0.03)) < 0.002 and abs(m.position[0] - np.radians(1.0)) < 1e-9
    s2.meas_stamp = now - 0.05                                          # gói sau lại cũ hơn: không được phát lùi
    node._publish()
    assert sec(node.pub.out[-1].header.stamp) > sec(m.header.stamp)
    s2.meas_stamp = now - 5.0                                           # số đọc quá cũ: quay về cách cũ
    node._publish()
    assert abs(sec(node.pub.out[-1].header.stamp) - time.time()) < 0.05


def test_execute_whole_trajectory(node):
    q0 = np.radians(node.br.state().position_deg)
    h = goal(q0, q0 + np.radians([8, 5, 5, -5, 5, 5, 0]))
    assert node._goal(h.request) == 1
    node._execute(h)
    assert h.state == "ok", node.logs
    d = node.pub_des.out
    t = [sec(m.header.stamp) for m in d]
    assert len(d) > 10 and all(b > a for a, b in zip(t, t[1:])) and abs(d[-1].position[0] - (q0[0] + np.radians(8))) < 0.01
    assert not [m for lv, m in node.logs if lv == "error"]
    dq = np.diff([m.position[0] for m in d]) / np.diff(t)               # điểm và dấu thời gian phải ăn khớp: không có bước nhảy giả
    assert np.degrees(np.abs(dq)).max() < 45


def test_blackbox_and_ready_services(node):
    r = node.srv["robot/blackbox"](None, Msg())
    assert r.success is False and "v0.30" in r.message                  # robot ảo không có hộp đen: nói rõ, không ném lỗi
    assert node.srv["robot/ready"](None, Msg()).success is True
    node.br.on_log("thử", True)
    assert ("error", "thử") in node.logs


def test_online_acc_is_read_again_for_each_session(node, monkeypatch):
    val = [120.0]
    monkeypatch.setattr(node, "get_parameter", lambda n: type("P", (), {"value": val[0]})())
    for v, want in ((60.0, 60.0), (0.0, 0.0), (5.0, 40.0), (9999.0, 540.0)):
        val[0] = v
        node._read_online_acc()
        assert node.on_f1_acc_abs == want


def _call(node, name):
    return node.srv[name](None, Msg())


def test_estop_topic_stops_and_holds_once(node):
    """E-STOP từ Unity: topic, gửi lặp lại. Dừng thật giữa đường, tin lặp không đổi gì, false không phải là mở khoá."""
    q0 = np.radians(node.br.state().position_deg)
    h = goal(q0, q0 + np.radians([20, 0, 0, 0, 0, 0, 0]), 4.0)
    assert node._goal(h.request) == 1
    import threading
    th = threading.Thread(target=node._execute, args=(h,))
    th.start()
    time.sleep(1.0)
    node._estop_topic(Msg(data=True))
    held = node.br.hold
    for v in (True, True, False):
        node._estop_topic(Msg(data=v))
    th.join(3.0)
    assert h.state == "abort" and held.startswith("ĐÃ NHẬN LỆNH STOP") and node.br.hold == held
    node.br.resume()


def test_user_stop_holds_until_resume(node):
    """24/12, robot: STOP giữa đường, pick_place gửi quỹ đạo mới và robot chạy tiếp."""
    q0 = np.radians(node.br.state().position_deg)
    h = goal(q0, q0 + np.radians([20, 0, 0, 0, 0, 0, 0]), 4.0)
    assert node._goal(h.request) == 1
    import threading
    th = threading.Thread(target=node._execute, args=(h,))
    th.start()
    time.sleep(1.5)
    r = _call(node, "robot/stop")
    th.join(3.0)
    assert r.success and h.state == "abort" and not node.br.busy()
    q = node.br.state().position_deg[0]
    assert node._goal(h.request) == 0                                    # goal mới: từ chối, và từ chối NGAY
    t = time.time()
    r = _call(node, "robot/ready")
    assert r.success is False and r.message.startswith("ĐÃ NHẬN LỆNH STOP") and time.time() - t < 0.2
    g = Msg(trajectory=Msg(joint_names=[node.finger], points=[Msg(positions=[0.02])]))
    assert node._goal_gripper(g) == 0
    grip = node.br.state().gripper_us
    node._grip_topic(Msg(data=2300))
    m = Msg(name=node.names, position=list(np.radians(node.br.state().position_deg)), effort=[])
    m.header.frame_id = "7"
    node._servo_cmd(m)
    import json
    out = json.loads(node.pub_servo.out[-1].data)
    assert out["ok"] is False and out["err"].startswith("ĐÃ NHẬN LỆNH STOP") and not node.br.online_active()
    h2 = goal(q0, q0)                                                    # goal đã nhận TRƯỚC khi STOP, chạy sau STOP
    node._execute(h2)
    assert h2.state == "abort"
    time.sleep(0.5)
    assert abs(node.br.state().position_deg[0] - q) < 0.3 and abs(node.br.state().gripper_us - grip) < 40
    node._publish_info()
    d = json.loads(node.pub_info.out[-1].data)
    assert d["held"] is True and d["ready"] is False
    assert _call(node, "robot/resume").message == "đã bỏ giữ sau STOP"
    assert _call(node, "robot/ready").success is True and node._goal(h.request) == 1
    assert _call(node, "robot/resume").message == "robot không bị giữ"


def test_halt_does_not_hold_and_home_releases(node):
    assert _call(node, "robot/halt").success and _call(node, "robot/ready").success
    _call(node, "robot/stop")
    assert not _call(node, "robot/ready").success
    assert _call(node, "robot/home").success and not node.br.hold
    _call(node, "robot/stop")                                            # STOP giữa lúc homing vẫn dừng và giữ
    assert node.br.hold


def test_stop_racing_with_new_trajectory(node, monkeypatch):
    """STOP rơi đúng giữa lúc bridge kiểm cờ và lúc luồng gửi quỹ đạo khởi động."""
    real = node.br.execute

    def late(*a, **k):
        r = real(*a, **k)
        node.br.hold = "ĐÃ NHẬN LỆNH STOP"
        return r
    monkeypatch.setattr(node.br, "execute", late)
    q0 = np.radians(node.br.state().position_deg)
    h = goal(q0, q0 + np.radians([20, 0, 0, 0, 0, 0, 0]), 4.0)
    t = time.time()
    node._execute(h)
    assert h.state == "abort" and time.time() - t < 1.5
