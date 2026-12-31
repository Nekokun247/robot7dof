"""Vật cản còn qua lại: đứng yên chờ rồi lập lại, không bỏ chu trình. Kẹp: khối bóng của vật gắp không chặn ngón, vật khác thì chặn.

Chạy: python3 -m pytest -q test/test_block_wait.py   (cần thư viện ROS 2, không cần MoveIt)"""
import types

import numpy as np
import pytest

pytest.importorskip("moveit_msgs")
from moveit_msgs.msg import MoveItErrorCodes as E  # noqa: E402

from robot7dof_bridge import far_move, move_pose  # noqa: E402

OK, BLOCK = E.SUCCESS, E.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE


class Clock:
    def __init__(self):
        self.t = 0.0

    def time(self):
        return self.t

    def perf_counter(self):
        return self.t

    def sleep(self, s):
        self.t += s


class Arm(far_move.FarMove):
    """codes: kết quả từng lần chạy; busy_until: cảnh còn đổi tới lúc nào; plan_from: từ lúc nào mới lập được đường."""

    def __init__(self, clk, codes, busy_until=0.0, plan_from=0.0, stop_at=None):
        self.clk, self.codes, self.busy_until, self.plan_from, self.stop_at = clk, list(codes), busy_until, plan_from, stop_at
        self.runs, self._prepared = [], None
        self.cbf_params = types.SimpleNamespace(d_safe=0.01, d_act=0.06)

    def arm_q(self):
        return np.zeros(7)

    def _far_params(self, *_a, **_k):
        return self.cbf_params, lambda _q: []

    def check_states(self, qs, _ex=()):
        return types.SimpleNamespace(valid=[True], contact=[""])

    def _assumed(self):
        return None

    def _plan_cbf_once(self, *_a, **_k):
        ok = self.clk.t >= self.plan_from
        return types.SimpleNamespace(ok=ok, qs=[np.zeros(7), np.ones(7)], info={}, fraction=1.0)

    def path_risk(self, *_a, **_k):
        return None, False, ""

    def exec_joint_path(self, *_a, **_k):
        self.runs.append(self.clk.t)
        return self.codes.pop(0) if self.codes else OK

    def wait_reached(self, *_a, **_k):
        pass

    def robot_problem(self):
        if self.stop_at is not None and self.clk.t >= self.stop_at:
            raise move_pose.Stopped("STOP")

    def guard_here(self, _exclude=None):
        return False

    def _scene_version(self):
        return int(min(self.clk.t, self.busy_until) / 0.1)


@pytest.fixture
def clk(monkeypatch):
    c = Clock()
    monkeypatch.setattr(far_move, "time", c)
    return c


def go(arm):
    return arm.go_joints_cbf(np.ones(7), 0.5, "cbf+plan", log=lambda _s: None)


def test_first_replans_do_not_wait(clk):
    arm = Arm(clk, [BLOCK] * far_move.MAX_REPLANS)
    assert go(arm)[0] == OK and clk.t == 0.0


def test_waits_until_the_scene_is_quiet_then_goes_on(clk):
    arm = Arm(clk, [BLOCK] * (far_move.MAX_REPLANS + 1), busy_until=4.0)
    code, st = go(arm)
    assert code == OK and 4.9 <= arm.runs[-1] <= 5.3 and st["waited_s"] == pytest.approx(5.0, abs=0.3)


def test_gives_up_after_the_budget(clk):
    arm = Arm(clk, [BLOCK] * 100, busy_until=1e9)
    code, _ = go(arm)
    assert code == BLOCK and clk.t == pytest.approx(far_move.BLOCK_WAIT_S, abs=0.3)


def test_budget_is_shared_between_waits(clk):
    """Cảnh yên rồi lại bị chắn ngay, lặp mãi: vẫn phải dừng trong tổng hạn mức."""
    code, _ = go(Arm(clk, [BLOCK] * 1000))
    assert code == BLOCK and clk.t <= far_move.BLOCK_WAIT_S + 0.5


def test_no_path_left_because_of_a_new_obstacle_waits_for_it_to_leave(clk):
    arm = Arm(clk, [BLOCK], busy_until=6.0, plan_from=5.0)
    clk.t = 5.0                                             # lần đầu lập được
    arm.plan_from = 5.0
    real = arm.exec_joint_path

    def first_run(*a, **k):
        arm.plan_from = 6.0                                 # vật mới bịt kín cho tới giây 6
        return real(*a, **k)
    arm.exec_joint_path = first_run
    assert go(arm)[0] == OK and arm.runs[-1] >= 6.0


def test_no_path_from_the_start_fails_at_once(clk):
    code, _ = go(Arm(clk, [], plan_from=1e9))
    assert code == E.PLANNING_FAILED and clk.t == 0.0


def test_waiting_time_is_reported_until_the_next_motion(clk):
    """Màn hình vận hành phải nói được vì sao robot đứng yên. Các lần chờ nối nhau (lập lại không thành) tính là một."""
    arm = Arm(clk, [BLOCK] * (far_move.MAX_REPLANS + 1), busy_until=4.0)
    seen, real = [], arm.robot_problem
    arm.robot_problem = lambda: (seen.append(arm.blocked()["wait"] if arm.blocked()["wait_leave"] else 99), real())
    run = arm.exec_joint_path

    def motion(*a, **k):
        arm.wait_since = None                               # như _pause_gate ở đầu mỗi chuyển động
        return run(*a, **k)
    arm.exec_joint_path = motion
    assert arm.blocked()["wait"] == -1.0
    assert go(arm)[0] == OK and arm.blocked()["wait"] == -1.0
    assert seen == sorted(seen) and seen[0] < 1.0 and seen[-1] >= 4.0
    arm._wait_scene(2.0, need_change=True, log=lambda _s: None)
    clk.t += 1.0                                            # đang tính tư thế khác
    arm._wait_scene(2.0, need_change=True, log=lambda _s: None)
    assert arm.blocked()["wait"] == pytest.approx(5.0, abs=0.3)


def test_every_motion_ends_the_wait():
    from robot7dof_bridge import motion_exec
    o = types.SimpleNamespace(wait_since=1.0, paused=False)
    motion_exec.MotionExec._pause_gate(o)
    assert o.wait_since is None


def test_time_counts_from_the_stop_not_from_the_wait(monkeypatch):
    """Robot ảo 27/12: tường chắn đường -> dừng, tìm đường khác mất 12 s mà không qua _wait_scene."""
    from robot7dof_bridge import motion_exec as me
    c = Clock()
    monkeypatch.setattr(me, "time", c)
    monkeypatch.setattr(far_move, "time", c)

    class M(me.MotionExec, far_move.FarMove):
        paused, motion_cb, res = False, None, [BLOCK, BLOCK, OK]

        def __init__(self):
            pass

        def _show_path(self, *_a):
            pass

        def _execute(self, *_a):
            c.t += 1.0
            return self.res.pop(0)
    m, goal = M(), types.SimpleNamespace(trajectory=types.SimpleNamespace(joint_trajectory=None))
    m._unless_stopped = lambda code: code
    assert m.execute(goal, 1.0) == BLOCK and m.blocked() == dict(wait=0.0, wait_leave=False, wait_cam=False)
    c.t += 12.0
    assert m.blocked()["wait"] == 12.0
    assert m.execute(goal, 1.0) == BLOCK and m.blocked()["wait"] == 0.0       # đã đi được một đoạn rồi mới dừng lại
    assert m.execute(goal, 1.0) == OK and m.blocked()["wait"] == -1.0


def test_camera_loss_is_not_reported_as_an_obstacle(monkeypatch):
    """Mất camera giữa đường cũng trả về "lập lại", nhưng màn hình phải nói đúng lý do."""
    from robot7dof_bridge import motion_exec as me
    from robot7dof_bridge.pick_safety import VisionGate
    c = Clock()
    monkeypatch.setattr(me, "time", c)
    monkeypatch.setattr(far_move, "time", c)

    class M(me.MotionExec, far_move.FarMove):
        paused, motion_cb, _stop_and_wait = False, None, lambda *_a: None
        res = ["cam", BLOCK, OK]

        def _show_path(self, *_a):
            pass

        def _execute(self, *_a):
            r = self.res.pop(0)
            if r != "cam":
                return r
            w = types.SimpleNamespace(t_blind=c.time() - 9.0, path=types.SimpleNamespace(fraction=0.5))
            return self._watch_vision(None, None, w)
    m, goal = M.__new__(M), types.SimpleNamespace(trajectory=types.SimpleNamespace(joint_trajectory=None))
    m._unless_stopped = lambda code: code
    m.vision_gate = VisionGate()
    m.vision_gate.state = lambda: (False, "thử")
    assert m.execute(goal, 1.0) == BLOCK
    c.t += 3.0
    m.wait_leave = True                                                   # đoạn thẳng gọi _wait_scene cả khi lý do là camera
    assert m.blocked() == dict(wait=3.0, wait_leave=False, wait_cam=True)
    m.wait_leave = False
    m.vision_gate.wait_since = c.time() + 2.0                             # chờ camera trước bước kế: đếm tiếp, không về 0
    c.t += 4.0
    assert m.blocked() == dict(wait=7.0, wait_leave=False, wait_cam=True)
    m.vision_gate.wait_since = None
    assert m.execute(goal, 1.0) == BLOCK and m.blocked() == dict(wait=0.0, wait_leave=False, wait_cam=False)
    assert m.execute(goal, 1.0) == OK and m.blocked()["wait"] == -1.0


def test_vision_gate_marks_only_while_waiting():
    from robot7dof_bridge.pick_safety import Fail, VisionGate
    g, seen = VisionGate(), []
    g.wait_s = 0.2
    g.state = lambda: (seen.append(g.wait_since), (False, "thử"))[1]
    with pytest.raises(Fail):
        g.require("bước")
    assert seen[0] is None and seen[-1] is not None and g.wait_since is None


def test_stop_while_waiting(clk):
    arm = Arm(clk, [BLOCK] * 9, busy_until=1e9, stop_at=3.0)
    with pytest.raises(move_pose.Stopped):
        go(arm)
    assert clk.t < 4.0


# ---------------------------------------------------------------- kẹp
def fut(v):
    return types.SimpleNamespace(done=lambda: True, result=lambda: v)


def gripper_rig(blocker=None, code=0, accepted=True, problem=None):
    """blocker = (id, độ mở mm mà ngón bắt đầu chạm nó khi đóng)."""
    mp = object.__new__(move_pose.MovePose)
    sent, over = [], {}
    mp.joint_values = lambda: {"right_joint": 0.025, "left_joint": 0.025}
    mp.arm_q = lambda: np.zeros(7)

    class Assume:
        def __init__(self, joints):
            over.update(joints)

        def __enter__(self):
            pass

        def __exit__(self, *_a):
            pass
    mp.assume = lambda joints: Assume(joints)

    def check(_qs, exclude=()):
        hit = blocker is not None and blocker[0] not in exclude and 1000 * over["right_joint"] <= blocker[1]
        return types.SimpleNamespace(valid=[not hit], contact=[f"right_link chạm {blocker[0]}" if hit else ""])
    mp.check_states = check
    mp._pause_gate = lambda: None

    def problem_():
        if problem is not None:
            raise problem
    mp.robot_problem = problem_
    res = types.SimpleNamespace(result=types.SimpleNamespace(error_code=code, error_string="" if code == 0 else "kẹt"))
    mp.grip_cli = types.SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda g: (
        sent.append(g), fut(types.SimpleNamespace(accepted=accepted, get_result_async=lambda: fut(res))))[1])
    return mp, sent


def test_ghost_box_of_the_target_does_not_block_the_fingers():
    """Robot ảo 26/12: hỏng 2/2 lần khi camera dựng khối quanh chính vật gắp."""
    mp, sent = gripper_rig(("cam_obs_99", 20.0))
    assert mp.move_gripper(0.010, ("cube", "cam_obs_99")) == OK
    assert list(sent[0].trajectory.points[0].positions) == [0.010] and sent[0].trajectory.joint_names == ["right_joint"]


def test_another_object_still_blocks_the_fingers():
    mp, sent = gripper_rig(("cam_obs_7", 20.0))
    assert mp.move_gripper(0.010, ("cube", "cam_obs_99")) == E.GOAL_IN_COLLISION and not sent


def test_gripper_errors_are_reported(capsys):
    assert gripper_rig(code=-5)[0].move_gripper(0.010) == E.CONTROL_FAILED
    assert "kẹt" in capsys.readouterr().out
    assert gripper_rig(accepted=False)[0].move_gripper(0.010) == E.CONTROL_FAILED
    with pytest.raises(move_pose.Stopped):
        gripper_rig(accepted=False, problem=move_pose.Stopped("STOP"))[0].move_gripper(0.010)


# ---------------------------------------------------------------- chờ ở mức chu trình
def cycle_rig(fails, new=True, glob="cbf+plan", wait=2.0, monkey=None):
    pick_place = pytest.importorskip("robot7dof_bridge.pick_place")
    pp = object.__new__(pick_place.PickPlace)
    clk = Clock()
    monkey.setattr(pick_place, "time", clk)
    pp.glob, pp._obj_id, pp._ghost_ids, pp._world0 = glob, "cube", (), {}
    pp._newcomers = lambda: ["cam_obs_1"] if new else []
    n = [0]

    def wait_scene(budget, need_change=False):
        clk.t += min(wait, max(budget, 0.0))
        return wait if budget > wait else None

    def step():
        n[0] += 1
        if n[0] <= fails:
            raise pick_place.Fail("GOAL_IN_COLLISION")
        return "xong"
    pp.mp = types.SimpleNamespace(_wait_scene=wait_scene)
    return pick_place, pp, step, n, clk


def test_cycle_waits_for_a_newcomer(monkeypatch):
    """Robot ảo 26/12: tường chen vào lúc mang vật làm chu trình dừng hẳn dù tường rút đi sau 9 s."""
    _, pp, step, n, _ = cycle_rig(3, monkey=monkeypatch)
    assert pp._when_clear(step) == "xong" and n[0] == 4


@pytest.mark.parametrize("kw", [dict(new=False), dict(glob="ompl")])
def test_cycle_fails_at_once_without_newcomer_or_in_pure_moveit(monkeypatch, kw):
    pick_place, pp, step, n, _ = cycle_rig(9, monkey=monkeypatch, **kw)
    with pytest.raises(pick_place.Fail):
        pp._when_clear(step)
    assert n[0] == 1


def test_cycle_wait_is_bounded(monkeypatch):
    pick_place, pp, step, _, clk = cycle_rig(10 ** 6, monkey=monkeypatch)
    with pytest.raises(pick_place.Fail):
        pp._when_clear(step)
    assert clk.t <= pick_place.CLEAR_WAIT_S + 2.1


def test_newcomers_are_new_or_moved_objects(monkeypatch):
    pick_place, pp, *_ = cycle_rig(0, monkey=monkeypatch)
    del pp._newcomers
    monkeypatch.setattr(pick_place, "obj_pose_mm", lambda co: (co.c, 0.0))

    def box(x):
        return types.SimpleNamespace(c=(x, 0.0, 50.0), primitives=[types.SimpleNamespace(dimensions=[0.05, 0.05, 0.1])])
    pp._world0 = pp._world_sig({"wall": box(100.0), "post": box(200.0), "cube": box(0.0)})
    pp._ghost_ids = ("cam_obs_9",)
    pp.sc = types.SimpleNamespace(world_objects=lambda: {
        "wall": box(101.0), "post": box(260.0), "cube": box(300.0), "cam_obs_9": box(300.0), "cam_obs_2": box(400.0)})
    assert pp._newcomers() == ["cam_obs_2", "post"]
