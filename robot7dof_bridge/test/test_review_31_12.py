"""Các lỗi tìm ra ở lần rà soát 31/12/2026. Mỗi kiểm thử dựng lại đúng tình huống gây lỗi; mã trước ngày đó trượt."""
import os
import sys
import threading
import time
import types

import numpy as np
import pytest

from robot7dof_bridge import kin
from robot7dof_bridge.cbf_qp import CBFParams, barrier_rows, solve_qp
from robot7dof_bridge.dyn_obstacles import DynObstacle, ObstacleStore
from robot7dof_bridge.online_cbf import OnlineParams, OnlineTracker
from robot7dof_bridge.online_exec import McuLink, tight_pairs
from robot7dof_bridge.servo_guard import ServoGuard

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
Q_A = np.array([0.61, 0.67, -0.28, -0.36, 0.08, -0.53, 0.37])
Q_B = np.array([-0.39, 0.38, -0.09, 0.14, -0.10, -0.76, 0.50])


# ---------------------------------------------------------------- 1. tầng giám sát ghi đè lệnh khi còn điểm đang bay
def _person_steps_in(delay, T=4.0):
    """Tay đang chạy A -> B; người ở gần từ 0.8 s tới 2.0 s. delay: số nhịp 10 ms từ lúc máy tính gửi điểm tới lúc bridge xử lý."""
    store = ObstacleStore(0.5, True)
    tr = OnlineTracker([Q_A, Q_B], OnlineParams(), q0=Q_A)
    guard = ServoGuard(store=store, T_base_world=np.eye(4), dt=0.01)
    guard.reset(Q_A)
    link, wire, back, st, Q = McuLink(0.01, 0), [], [], None, []
    p = kin.fk(Q_A + 0.4 * (Q_B - Q_A))[:3, 3]
    for k in range(int(T / 0.01)):
        t = k * 0.01
        if k % 3 == 0:
            store.update([DynObstacle("1", p + [0.0, -0.45, -0.1], np.array([0.06, 0.06, 0.4]), 0.0, np.array([0.0, 0.05, 0.0]), 0.01, t, True,
                                      "entering")] if 0.8 < t < 2.0 else [], t)
        while back and back[0][0] <= k:
            st = back.pop(0)[1]
        hold, _, shift = link.on_state(st)
        if shift is not None:
            tr.resync(tr.q + shift, link.qd_sent)
        q, _ = tr.step(t, hold=hold)
        wire.append((k + delay, link.push(q), q))
        while wire and wire[0][0] <= k:
            _, seq, q = wire.pop(0)
            qo, inf = guard.filter(q, t)
            back.append((k + 1, dict(seq=str(seq), lead=8, mode=inf["mode"], override=inf["override"], q_sent=list(qo), qd_sent=list(guard.qd), ok=True)))
            Q.append(qo)
    V = np.degrees(np.diff(np.array(Q)[:, :6], axis=0)) / 0.01
    return V, np.degrees(np.array(Q)), link.n_override


@pytest.mark.parametrize("delay", [0, 1, 2, 4])
def test_override_is_applied_once_whatever_the_delay(delay):
    V, Q, n = _person_steps_in(delay)
    assert n > 50                                                   # tầng giám sát có bắt dừng
    assert np.abs(V).max() < 25.0                                   # trước: 126 °/s từ độ trễ 2 nhịp
    assert np.abs(np.diff(V, axis=0)).max() / 0.01 < 250.0          # trước: 3175 °/s² (1 nhịp), 25 200 °/s² (2 nhịp)
    assert V[:, 0].max() < 1.0                                      # J1 đi theo chiều âm, không được giật lùi
    assert Q[-1, 0] > np.degrees(Q_B[0]) - 0.5                       # không vọt quá đích


# ---------------------------------------------------------------- 2. QP suy biến
@pytest.mark.parametrize("seed", [93, 488, 548, 646, 654, 1, 2, 3])
def test_qp_at_the_boundary_with_every_row_active(seed):
    """b = 0: đứng đúng ở biên với nhiều vật. Năm hạt đầu: trước đây hết 100 vòng lặp mà trả về x = 0 dù có nghiệm khác 0 (robot tưởng kẹt)."""
    rng = np.random.default_rng(seed)
    J, W = rng.normal(size=(6, 7)), np.diag([1, 1, 1, 0.01, 0.01, 0.01])
    H, f = J.T @ W @ J + 1e-5 * np.eye(7), -J.T @ W @ rng.normal(size=6) * 0.3
    A = np.vstack([rng.normal(size=(9, 7)) * 0.3, np.eye(7), -np.eye(7)])
    b = np.concatenate([np.zeros(9), -np.full(14, 0.4)])
    x, lam, it, act = solve_qp(H, f, A, b)
    assert it < 60 and np.min(A @ x - b) > -1e-8
    # điều kiện KKT: đủ để là nghiệm tối ưu của bài toán lồi
    assert np.min(lam) > -1e-8 and np.max(np.abs(H @ x + f - A.T @ lam)) < 1e-7
    assert np.max(np.abs(lam * (A @ x - b))) < 1e-7


# ---------------------------------------------------------------- 3. bản sao cảnh
def test_swapping_the_sides_of_a_box_is_a_scene_change():
    pytest.importorskip("coal")
    from dyn_bench import setup
    from moveit_msgs.msg import PlanningScene

    from robot7dof_bridge.scene import make_object
    sg, d = setup(), []
    for size in ([300, 40, 200], [40, 300, 200]):
        s = PlanningScene()
        s.world.collision_objects = [make_object("hop", "box", size, [420, 250, 100], 0.0)]
        sg.load_scene(s)
        d.append((sg.version, min(r[0] for r in sg.distances(np.zeros(7), 1.0, False))))
    fresh = setup()
    fresh.load_scene(s)
    assert d[1][0] == d[0][0] + 1
    assert d[1][1] == pytest.approx(min(r[0] for r in fresh.distances(np.zeros(7), 1.0, False)), abs=1e-6)


def test_failed_scene_read_is_asked_again():
    geom = pytest.importorskip("robot7dof_bridge.geom")
    pytest.importorskip("moveit_msgs")

    def wait(_fut, timeout):
        raise TimeoutError("x")
    m = object.__new__(geom.SceneMirror)
    m._rlock, m.lock, m.dirty, m.t_load, m.t_msg, m.timeout = threading.Lock(), threading.RLock(), True, time.time(), time.time(), 1.0
    m.node = types.SimpleNamespace(wait=wait, ps_cli=types.SimpleNamespace(call_async=lambda r: None))
    with pytest.raises(TimeoutError):
        m.refresh()
    assert m.dirty and m.stale()


# ---------------------------------------------------------------- 4. tầng canh hỏng thì phải dừng robot
def _runner(mods, fail):
    x = object.__new__(mods.MotionExec)
    calls = []
    x._mirror, x.vision_gate, x.online, x.scene_evt = None, None, None, threading.Event()
    x.scene_evt_t, x.arm_q = time.time(), lambda: np.zeros(7)
    x.halt, x.wait_reached = lambda: calls.append("halt") or True, lambda *a, **k: None
    x.wait = lambda fut, timeout=0: None
    x._ask_sig = lambda: types.SimpleNamespace(done=lambda: bool(calls))       # MoveIt không trả lời tới khi robot đã dừng

    def risk(*_a, **_k):
        raise fail
    x.check_states = risk
    path = mods.PathProgress(np.linspace(np.zeros(7), np.ones(7), 20))
    w = mods._Watch("thử", (), path, np.linspace(0, 5, 20), {}, None, False)
    fut = types.SimpleNamespace(done=lambda: bool(calls))
    gh = types.SimpleNamespace(cancel_goal_async=lambda: calls.append("cancel"))
    return x, w, gh, fut, calls


@pytest.mark.parametrize("fail", [TimeoutError("hết giờ"), RuntimeError("mất dịch vụ")])
def test_watch_that_cannot_check_stops_the_robot(fail):
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    x, w, gh, fut, calls = _runner(mods, fail)
    x._detect_change = lambda w: setattr(w, "t_change", time.time())           # cảnh vừa đổi, phải kiểm đường
    assert x._watch(gh, fut, w, 5.0) == mods.REPLAN and calls[0] == "halt"


def test_programming_error_stops_the_robot_then_surfaces():
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    x, w, gh, fut, calls = _runner(mods, ValueError("lỗi mã"))
    x._detect_change = lambda w: setattr(w, "t_change", time.time())
    with pytest.raises(ValueError):
        x._watch(gh, fut, w, 5.0)
    assert calls == ["halt"]


def test_silent_moveit_stops_the_robot_in_about_a_second(monkeypatch):
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    monkeypatch.setattr(mods, "WATCH_TIMEOUT_S", 0.3)
    x, w, gh, fut, calls = _runner(mods, None)
    t = time.time()
    assert x._watch(gh, fut, w, 5.0) == mods.REPLAN and calls[0] == "halt"
    assert time.time() - t < 0.8


def test_object_whose_id_keeps_changing_does_not_hang_the_robot(monkeypatch):
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    monkeypatch.setattr(mods, "JUST_SEEN_MAX_S", 0.2)
    x = object.__new__(mods.MotionExec)
    x.online = types.SimpleNamespace(use_scale=True, scale_stop_ms=100, just_seen=lambda: True, has_moving=lambda: False)
    x._stop_ms, x._traj_scale = lambda w: 100, lambda r, ramp=None: None
    t = time.time()
    assert not x._moving_or_wait(None) and time.time() - t < 0.5


# ---------------------------------------------------------------- 5. đích sát một vật: chỉ nới biên của riêng cặp đó
def test_only_the_tight_pair_gets_a_smaller_margin():
    q = np.radians([0, 30, 0, -60, 0, -30, 0])
    F = kin.fk_frames(q)
    p = kin.fk(q)[:3, 3]
    prox = [kin.Proximity(0.012, 7, p, np.array([1.0, 0, 0]), -1, p - [0.012, 0, 0], "tay", n) for n in ("sát", "khác")]
    c = CBFParams(tight={"tay–sát": 0.004})
    _, _, h = barrier_rows(q, F, prox, c)
    assert h == pytest.approx([0.008, 0.002])
    rows = [(0.006, "tay", "", 7, "sát"), (0.05, "tay", "", 7, "khác")]
    assert tight_pairs([q, q], lambda x: rows, 0.01) == {"tay–sát": pytest.approx(0.004)}


def test_path_closer_than_its_margin_is_rejected():
    far = pytest.importorskip("robot7dof_bridge.far_move")
    pair = lambda d, name: types.SimpleNamespace(d=d, name=name)                              # noqa: E731
    near = {0: [pair(0.05, "a")], 1: [pair(0.05, "a")], 2: [pair(0.02, "a")]}
    fn = lambda q: near[int(q[0])]                                                            # noqa: E731
    qs, prm = [np.full(7, float(k)) for k in range(3)], CBFParams()
    short = lambda d: far.FarMove._too_close(None, qs, d, prm, fn)                            # noqa: E731
    assert short(None) is None and short(0.0095) is None                                      # trong sai số 1 mm
    near[1] = [pair(0.006, "a")]
    assert short(0.006) == (0.006, "a")
    near[2] = [pair(0.006, "a")]                                                              # chính đích đã sát vật a
    assert short(0.006) is None
    near[1] = [pair(0.006, "b")]                                                              # vật KHÁC cũng sát 6 mm: bản 31/12 sáng cho qua
    assert short(0.006) == (0.006, "b")


def _exec_near(mods, near, centers):
    x = object.__new__(mods.MotionExec)
    x.cbf_params, x._near_objects, x._centers = CBFParams(), lambda _q, _e: near, lambda: centers
    return x


def test_new_object_needs_full_margin_even_if_the_path_was_tight_elsewhere():
    """Đường vốn sát 4 mm với hộp a. Vật mới b cách đường 5 mm: phải dừng. Hộp a bị dời tới chỗ khác thì cũng phải đủ biên."""
    mods, P = pytest.importorskip("robot7dof_bridge.motion_exec"), np.array
    qs, near, at = np.zeros((3, 7)), [(0.004, "a", "tay–a")], dict(a=P([0.4, 0.2, 0.1]))
    x = _exec_near(mods, near, at)
    floors = x.path_floors(qs, ())
    assert x.path_tight(qs, (), floors) is None
    near.append((0.005, "b", "tay–b"))
    at["b"] = P([0.3, 0.2, 0.1])
    assert x.path_tight(qs, (), floors) == (0.005, "tay–b")
    near.pop()
    at["a"] = at["a"] + P([0.010, 0, 0])                                          # nhiễu camera
    assert x.path_tight(qs, (), floors) is None
    at["a"] = at["a"] + P([0.030, 0, 0])
    assert x.path_tight(qs, (), floors) == (0.004, "tay–a")


def test_goal_accepted_late_is_cancelled(monkeypatch):
    """MoveIt treo đúng lúc nhận lệnh: khi sống lại nó nhận quỹ đạo CŨ, robot không được tự chạy."""
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    x, calls, cb = object.__new__(mods.MotionExec), [], []
    x.halt = lambda: calls.append("halt")

    def wait(_f, timeout):
        raise TimeoutError
    x.wait = wait
    gh = types.SimpleNamespace(accepted=True, cancel_goal_async=lambda: calls.append("cancel"))
    f = types.SimpleNamespace(add_done_callback=cb.append, result=lambda: gh)
    x.exe = types.SimpleNamespace(send_goal_async=lambda _g: f)
    with pytest.raises(TimeoutError):
        x._send_goal(None)
    assert calls == ["halt"]
    cb[0](f)
    time.sleep(0.2)
    assert calls == ["halt", "cancel", "halt"]


def test_waiting_for_a_silent_move_group_still_watches_moving_objects():
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    x, n = object.__new__(mods.MotionExec), []
    x.halt, x.wait_reached, x.guard_here = lambda: True, lambda *a, **k: None, lambda: n.append(1) or False
    x._stop_and_wait(types.SimpleNamespace(cancel_goal_async=lambda: None), types.SimpleNamespace(done=lambda: len(n) >= 5))
    assert len(n) >= 5                                            # lượt 3: còn canh thêm trong lúc robot lắng hẳn


def test_standing_robot_gets_out_of_the_way_unless_told_to_stand():
    mods = pytest.importorskip("robot7dof_bridge.motion_exec")
    x, runs, code = object.__new__(mods.MotionExec), [], [mods.REPLAN]
    x.arm_q, x.robot_problem = lambda: np.zeros(7), lambda: runs.append("hỏi bridge")
    x.online = types.SimpleNamespace(threat_here=lambda _q: True, run=lambda *a, **k: runs.append(k["guard"]) or code[0])
    assert x.guard_here() and runs == [True]
    x.paused = True                                                     # HMI bấm tạm dừng
    assert not x.guard_here() and len(runs) == 1
    x.paused, code[0] = False, mods.REPLAN + 1                          # bridge không nhận điểm: hỏi lý do (sau STOP thì ném Stopped), không thử lại dồn dập
    assert x.guard_here() and runs[1:] == [True, "hỏi bridge"]
    assert not x.guard_here() and len(runs) == 3


def test_online_copy_of_the_scene_knows_moveit_is_silent():
    w = pytest.importorskip("robot7dof_bridge.online_worker")
    from robot7dof_bridge.geom import SceneMirror
    rt, m = object.__new__(w._Runtime), object.__new__(SceneMirror)
    rt._fut, rt.n_load, rt.mir, asked = None, 0, m, []
    m.dirty, m.lock, m.t_load, m.t_msg = True, threading.RLock(), time.time(), time.time()
    rt.ps_cli = types.SimpleNamespace(call_async=lambda _r: asked.append(1) or types.SimpleNamespace(done=lambda: False))
    rt._poll_scene()
    assert asked and not m.lost()
    m.t_ask -= 1.5
    assert m.lost()                                                    # control_loop: như mất camera, đứng yên


# ---------------------------------------------------------------- 6. dữ liệu hỏng, camera treo, điểm đặt vô lý
GOOD = dict(id=1, center_world_mm=[400, 150, 100], size_mm=[60, 60, 200], yaw_world_deg=0.0, vel_world_mps=[0, 0.2, 0], vel_std_mps=0.01,
            is_moving=True, motion="moving")


@pytest.mark.parametrize("m", [dict(stamp=1.1), dict(stamp=1.1, obstacles=None), dict(stamp=1.1, obstacles="x")])
def test_message_without_a_list_is_not_an_empty_table(m):
    s = ObstacleStore(0.5, True)
    s.feed(dict(stamp=1.0, obstacles=[GOOD]), 1.0)
    assert s.feed(m, 1.1) and len(s.snapshot()[0]) == 1
    assert s.feed(dict(stamp=1.2, obstacles=[]), 1.2) == "" and not s.snapshot()[0]            # bảng trống thật thì xoá


@pytest.mark.parametrize("broken", [dict(center_world_mm=[float("nan"), 1, 1]), dict(center_world_mm=None), dict(size_mm=[-1, 60, 200]),
                                    dict(yaw_world_deg=float("nan")), dict(vel_std_mps="x"), dict(vel_world_mps=[0.1])])
def test_broken_obstacle_is_not_an_empty_table(broken):
    s = ObstacleStore(0.5, True)
    assert s.feed(dict(stamp=1.0, obstacles=[GOOD]), 1.0) == ""
    for k in range(1, 8):
        assert s.feed(dict(stamp=1.0 + 0.1 * k, obstacles=[dict(GOOD, **broken)]), 1.0 + 0.1 * k)
        assert len(s.snapshot()[0]) == 1                            # vẫn giữ vật đang biết
        assert s.blind(1.0 + 0.1 * k) == (k > 5)                    # hỏng liên tục 0.5 s: coi như mất camera
    assert s.feed([1], 2.0) and s.feed(dict(obstacles=[3]), 2.0)


def test_same_frame_sent_again_and_again_is_a_dead_camera():
    s = ObstacleStore(0.5, True)
    for k in range(10):
        s.feed(dict(stamp=5.0, obstacles=[]), 5.0 + 0.1 * k)
    assert s.blind(5.9)
    s.feed(dict(stamp=6.0, obstacles=[]), 6.0)
    assert not s.blind(6.1)
    for k in range(10):                                             # tin không có stamp: không kết luận được, coi là mới
        s.feed(dict(obstacles=[]), 7.0 + 0.1 * k)
    assert not s.blind(7.95)


def test_guard_brakes_instead_of_chasing_a_lost_setpoint():
    g = ServoGuard(store=ObstacleStore(0.5, True), T_base_world=np.eye(4), dt=0.01)
    for bad in (np.full(7, np.nan), Q_B):
        g.reset(Q_A, np.full(7, 0.5))
        for k in range(100):
            q, info = g.filter(bad, 0.01 * k)
        assert info["lost"] and info["override"] and np.all(np.isfinite(q))
        assert np.degrees(np.max(np.abs(q - Q_A))) < 5.0 and np.allclose(g.qd, 0.0)      # hãm êm rồi đứng yên
    q, info = g.filter(g.q + 1e-4, 2.0)                              # điểm đúng thì đi tiếp được ngay
    assert not info.get("lost")


def test_flat_obstacle_is_kept():
    s = ObstacleStore(0.5, True)
    assert s.feed(dict(stamp=1.0, obstacles=[dict(GOOD, size_mm=[60, 60, 0.0])]), 1.0) == "" and len(s.snapshot()[0]) == 1
