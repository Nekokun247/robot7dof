"""v0.32.1: STOP phải kết thúc chương trình, không được coi là lỗi quỹ đạo rồi thử lại (robot 24/12: pick_place chạy tiếp sau STOP).
Chạy mã thật của pick_place._run, MovePose.execute / go_joints / robot_problem với ROS giả."""
import importlib.machinery
import subprocess
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "robot7dof_bridge")]
ROS = ("rclpy", "geometry_msgs", "moveit_msgs", "nav_msgs", "sensor_msgs", "std_msgs", "std_srvs", "shape_msgs", "tf2_ros", "trajectory_msgs",
       "builtin_interfaces", "visualization_msgs", "robot7dof_scene_tools")
OK, FAILED = 1, -4


class FakeRos:
    def find_spec(self, name, path=None, target=None):
        return importlib.machinery.ModuleSpec(name, self, is_package=True) if name.split(".")[0] in ROS else None

    def create_module(self, spec):
        m, mm = types.ModuleType(spec.name), MagicMock()
        m.__path__ = []
        if spec.name == "rclpy.node":
            m.Node = type("Node", (), {})
        if spec.name == "moveit_msgs.msg":
            m.MoveItErrorCodes = types.SimpleNamespace(SUCCESS=OK, CONTROL_FAILED=FAILED, PLANNING_FAILED=-1, INVALID_MOTION_PLAN=-2, FAILURE=99999,
                                                       MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE=-3, TIMED_OUT=-6)

        def get(n):
            if n.startswith("__"):
                raise AttributeError(n)
            return getattr(mm, n)
        m.__getattr__ = get
        return m

    def exec_module(self, m):
        pass


@pytest.fixture(scope="module")
def mods():
    try:
        import rclpy                             # noqa: F401
        pytest.skip("có ROS thật")
    except ImportError:
        pass
    before, f = set(sys.modules), FakeRos()
    sys.meta_path.insert(0, f)
    try:
        from robot7dof_bridge import move_pose, pick_place
        yield move_pose, pick_place
    finally:
        sys.meta_path.remove(f)
        for n in set(sys.modules) - before:
            if n.split(".")[0] in ROS or n.startswith("robot7dof_bridge."):
                sys.modules.pop(n, None)


class Robot:
    """Bridge + MoveIt giả: đếm chuyển động; ở chuyển động thứ stop_at thì người dùng STOP (hoặc quỹ đạo tự lỗi một lần)."""

    def __init__(self, stop_at=0, fail_at=0):
        self.n, self.stop_at, self.fail_at, self.held, self.refused = 0, stop_at, fail_at, "", 0

    def move(self):
        if self.held:
            self.refused += 1
            return FAILED
        self.n += 1
        if self.n == self.stop_at:
            self.held = "ĐÃ NHẬN LỆNH STOP lúc 04:23:51: ..."
            return FAILED
        return FAILED if self.n == self.fail_at else OK


def fut(v):
    return types.SimpleNamespace(done=lambda: True, result=lambda: v, add_done_callback=lambda _c: None)


def rig(mods, robot):
    move_pose, pick_place = mods
    mp = object.__new__(move_pose.MovePose)
    mp.motion_cb = None
    mp.online = None
    mp.paused = False
    mp.path_pub = types.SimpleNamespace(get_subscription_count=lambda: 0)      # không có Unity: không phát đường dự tính
    mp._execute = lambda *_a, **_k: mp._explain_control_failed(robot.move())
    mp.ready_cli = types.SimpleNamespace(wait_for_service=lambda timeout_sec: True, call_async=lambda _r: fut(
        types.SimpleNamespace(success=not robot.held, message=robot.held or "sẵn sàng")))
    res = lambda: fut(types.SimpleNamespace(result=types.SimpleNamespace(error_code=types.SimpleNamespace(val=robot.move()))))   # noqa: E731
    mp.move = types.SimpleNamespace(wait_for_server=lambda timeout_sec: True,
                                    send_goal_async=lambda _g: fut(types.SimpleNamespace(accepted=True, get_result_async=res)))
    mp.arm_q = lambda: np.zeros(7)
    mp.joint_values = lambda: {}
    mp.check_states = lambda _qs, _ex=(): types.SimpleNamespace(valid=[True], contact=[""])

    def grip(_g):                                            # bridge từ chối khi đang bị giữ, trả lỗi khi STOP lúc kẹp đang chạy
        if robot.held:
            robot.move()
            return fut(types.SimpleNamespace(accepted=False))
        c = robot.move()
        r = types.SimpleNamespace(error_code=0 if c == 1 else -4, error_string="")
        return fut(types.SimpleNamespace(accepted=True, get_result_async=lambda: fut(types.SimpleNamespace(result=r))))
    mp.grip_cli = types.SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=grip)
    mp.wait_reached = lambda *_a, **_k: None
    mp.scene_changed = lambda: None
    mp.settle_to = lambda _q: (False, 0, 0)
    mp.pose = lambda _f: (np.zeros(3), np.eye(3))
    mp.rec = None
    mp._quiet_override = None

    pp = object.__new__(pick_place.PickPlace)
    sc = MagicMock()
    pp.__init__(mp, sc, {}, False)
    prim = types.SimpleNamespace(type=pick_place.SolidPrimitive.BOX, dimensions=[0.03, 0.03, 0.05])
    sc.world_objects.return_value = {"cube": types.SimpleNamespace(primitives=[prim])}
    pp.top_candidates = lambda *_a: ([("a", np.eye(3), np.zeros(3), np.zeros(3), 30.0)], "từ trên")
    pp.target_ghost_obstacles = lambda *_a, **_k: ()
    pp._refresh_excl_with_ghosts = lambda: ()
    pp.prefetch = lambda *_a, **_k: None
    pp.place_candidates = lambda *_a, **_k: ([], "x")
    pp.attach_held = lambda *_a: None
    pp.glob = "ompl"

    def access(*_a, **_k):
        pp.check(mp.execute(MagicMock(), 1.0), "đi xa")
        return np.eye(3), np.zeros(3), np.array([0, 0, -80.0]), 30.0
    pp.access = access
    pp.straight = lambda *_a, **_k: pp.check(mp.execute(MagicMock(), 1.0), "đi thẳng")
    return pick_place, pp


@pytest.fixture(autouse=True)
def pose(mods, monkeypatch):
    monkeypatch.setattr(mods[1], "obj_pose_mm", lambda _co: (np.array([470.0, 400.0, 25.0]), 0.0))
    monkeypatch.setattr(mods[1], "fmt", lambda *_a: "")


RUN = ("cube", (400.0, 90.0, 0.0), "top", None, None)


def test_full_cycle_and_every_stop_point(mods, capsys):
    r = Robot()
    pick_place, pp = rig(mods, r)
    pp._run(*RUN, go_home=True)
    total = r.n
    assert total >= 10                                       # gripper x3, đi xa x3, đi thẳng x4
    for k in range(1, total + 1):
        r = Robot(stop_at=k)
        _, pp = rig(mods, r)
        with pytest.raises(pick_place.Stopped, match="STOP"):
            pp._run(*RUN, go_home=True)
        assert (r.n, r.refused) == (k, 0), f"STOP ở chuyển động {k}: chương trình còn ra lệnh thêm"


def test_ordinary_failure_still_retries(mods, capsys):
    r = Robot(fail_at=3)                                     # hạ thẳng xuống vật lỗi một lần, KHÔNG phải STOP
    _, pp = rig(mods, r)
    pp._run(*RUN, go_home=True)
    assert "chọn lại tư thế kẹp" in capsys.readouterr().out


def test_halt_falls_back_to_old_bridge(mods):
    move_pose, _ = mods
    mp, calls = object.__new__(move_pose.MovePose), []
    cli = lambda name, there: types.SimpleNamespace(wait_for_service=lambda timeout_sec: there, call_async=lambda _r: (calls.append(name), fut(None))[1])   # noqa: E731
    mp.halt_cli, mp.stop_cli = cli("halt", True), cli("stop", True)
    assert mp.halt() and calls == ["halt"]
    mp.halt_cli = cli("halt", False)
    assert mp.halt() and calls == ["halt", "stop"]


def test_pick_loop_ends_on_stop(tmp_path, capfd):
    from robot7dof_bridge import pick_loop
    child = "import sys, pathlib; p = pathlib.Path(sys.argv[1]); n = len(p.read_text()) if p.exists() else 0; p.write_text('x' * (n + 1)); sys.exit(3 if n == 1 else 0)"
    rc = pick_loop.main(["-n", "9", "--max-fail", "5", "--pause", "0", "--log-dir", str(tmp_path / "l")], [sys.executable, "-c", child, str(tmp_path / "n")])
    assert rc == 130 and (tmp_path / "n").read_text() == "xx" and "STOP ở lượt 2" in capfd.readouterr().out


def test_pause_finds_only_the_bridge_and_always_resumes(tmp_path):
    from robot7dof_bridge import pause_test
    exe = tmp_path / "lib" / "robot7dof_bridge" / "bridge"
    exe.parent.mkdir(parents=True)
    exe.write_text("import time\ntime.sleep(20)\n")
    p = subprocess.Popen([sys.executable, str(exe), "--ros-args"])
    other = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(20)", "x", "y", str(exe)])      # chỉ nhắc tới đường dẫn
    try:
        import time
        time.sleep(0.3)
        assert pause_test.bridge_pids() == [p.pid]
        assert 90 < pause_test.pause(p.pid, 100) < 400
        assert Path(f"/proc/{p.pid}/stat").read_text().rsplit(")", 1)[1].split()[0] in "SR"
    finally:
        p.kill()
        other.kill()
