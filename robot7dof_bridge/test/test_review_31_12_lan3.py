"""Lỗi tìm ra ở lượt rà soát thứ 3 (31/12/2026): vài điều kiện trùng nhau, hoặc đúng lúc chuyển trạng thái. Mã trước lượt này trượt mọi kiểm thử ở đây."""
import os
import sys
import threading
import time
import types

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
geom = pytest.importorskip("robot7dof_bridge.geom")
mx = pytest.importorskip("robot7dof_bridge.motion_exec")
ow = pytest.importorskip("robot7dof_bridge.online_worker")


# ---------------------------------------------------------------- 1. hai luồng cùng đọc một bản sao cảnh
def _mirror(answer, timeout=5.0):
    """SceneMirror mà MoveIt trả lời khi sự kiện answer được đặt."""
    m = object.__new__(geom.SceneMirror)
    m._rlock, m.lock, m.dirty, m.t_load, m.t_msg, m.n_load, m.timeout = threading.Lock(), threading.RLock(), True, time.time(), time.time(), 0, timeout

    def wait(_fut, timeout):
        if not answer.wait(timeout):
            raise TimeoutError("x")
        return types.SimpleNamespace(scene="cảnh mới")
    m.node = types.SimpleNamespace(wait=wait, ps_cli=types.SimpleNamespace(call_async=lambda r: None))
    m.geom = types.SimpleNamespace(scene="cảnh cũ", load_scene=lambda s: setattr(m.geom, "scene", s))
    return m


def test_second_reader_waits_for_the_new_scene():
    """Luồng nền vừa hỏi cảnh (có hộp mới), luồng chính kiểm đường ngay lúc đó: không được kiểm trên cảnh cũ."""
    answer = threading.Event()
    m = _mirror(answer)
    th = threading.Thread(target=m.refresh, daemon=True)
    th.start()
    time.sleep(0.05)
    assert m.stale()
    threading.Timer(0.1, answer.set).start()
    m.refresh()
    assert m.geom.scene == "cảnh mới"
    th.join(1.0)
    assert not m.stale()


def test_second_reader_does_not_wait_for_ever():
    """Người hỏi trước đang đợi một move_group treo với hạn dài; tầng canh lúc robot chạy chỉ được đứng chờ hạn của mình."""
    m = _mirror(threading.Event(), timeout=1.5)
    threading.Thread(target=lambda: pytest.raises(TimeoutError, m.refresh), daemon=True).start()
    time.sleep(0.05)
    m.timeout, t = 0.2, time.time()
    with pytest.raises(TimeoutError):
        m.refresh()
    assert time.time() - t < 0.5


# ---------------------------------------------------------------- 2. tầng canh
def _watching(dynamic=False, **kw):
    x = object.__new__(mx.MotionExec)
    x._mirror, x.vision_gate, x.scene_evt, x.scene_evt_t, x.arm_q = None, None, threading.Event(), 0.0, lambda: np.zeros(7)
    x.calls, x.scales = [], []
    x.halt = lambda: x.calls.append("halt") or True
    x.wait_reached = lambda *a, **k: None
    x._traj_scale = lambda r, ramp_ms=None: x.scales.append(r)
    x._ask_sig = lambda: types.SimpleNamespace(done=lambda: False)
    x.online = None
    for k, v in kw.items():
        setattr(x, k, v)
    w = mx._Watch("thử", (), mx.PathProgress(np.linspace(np.zeros(7), np.ones(7), 20)), np.linspace(0, 5, 20), {}, None, dynamic)
    n = [0]

    def done():
        n[0] += 1
        return n[0] > 40
    return x, w, types.SimpleNamespace(cancel_goal_async=lambda: x.calls.append("cancel")), types.SimpleNamespace(done=done)


def test_failure_after_the_handover_is_not_taken_for_a_late_answer():
    """Hết giờ ở phần né (quỹ đạo đã bỏ): trước đây bị coi là MoveIt trả lời trễ, vòng canh đi tiếp và báo đoạn này đã chạy xong."""
    x, w, gh, fut = _watching()

    def scene(gh, fut, w):
        w.handed = True
        raise TimeoutError("phần né hỏng")
    x._watch_scene = scene
    with pytest.raises(TimeoutError, match="phần né hỏng"):
        x._watch(gh, fut, w, 5.0)
    assert x.calls == ["halt"]


def test_change_between_the_check_and_the_start_is_checked_at_once():
    x, w, gh, fut = _watching()
    x.scene_evt.set()
    x.scene_evt_t = w.t_check + 0.01                                # tin tới lúc đang gửi quỹ đạo
    seen = []
    x._watch_scene = lambda gh, fut, w: seen.append(time.time() - w.t_change < mx.RECHECK_S)
    x._watch(gh, fut, w, 5.0)
    assert seen[0]


def test_late_answer_does_not_lift_the_slow_zone():
    """MoveIt trả lời lại lúc vật động còn ở gần: tốc độ do vùng chậm quyết định, không nhảy về 100 %."""
    x, w, _gh, _fut = _watching(dynamic=True, online=types.SimpleNamespace(use_scale=True))
    w.t_mute, w.scale = time.time(), 0.0
    x._resume_mute(w)
    assert w.t_mute is None and x.scales == [] and w.scale == 0.0


# ---------------------------------------------------------------- 3. tiến trình 100 Hz
def _runtime(answer):
    """_Runtime mà MoveIt chỉ trả lời khi `answer` được đặt."""
    rt = object.__new__(ow._Runtime)
    rt.asked, rt.loaded = [], []
    rt.mir = _mirror(answer)
    rt.mir.t_ask, rt._fut, rt._t_fut, rt.t_req, rt.n_load, rt.conn = None, None, 0.0, 0.0, 0, None
    rt.ps_cli = types.SimpleNamespace(call_async=lambda r: rt.asked.append(time.time()) or types.SimpleNamespace(
        done=answer.is_set, result=lambda: types.SimpleNamespace(scene="cảnh mới")))
    rt.wait = rt.mir.node.wait
    return rt


def test_job_starts_although_moveit_hangs():
    """MoveIt treo đúng lúc vật động tới: vòng né phải chạy ngay (giữ chỗ, vẫn né), không chờ cảnh 3 s + 3 s rồi báo hỏng."""
    answer = threading.Event()
    rt, t = _runtime(answer), time.time()
    rt.prepare()
    assert time.time() - t < 0.05                                    # không chờ
    rt.ready_for(dict(guard=False, t_det=t))
    assert time.time() - t < 0.6
    assert rt.mir.lost()                                             # control_loop: không tiến dọc đường khi chưa có cảnh
    answer.set()
    rt._poll_scene()
    assert not rt.mir.lost() and rt.mir.geom.scene == "cảnh mới"


def test_scene_older_than_the_job_is_not_used():
    answer = threading.Event()
    answer.set()
    rt = _runtime(answer)
    rt.prepare()
    rt._poll_scene()
    n = len(rt.asked)
    rt.ready_for(dict(guard=False, t_det=rt.asked[-1] - 0.01))       # hỏi sau lúc phát hiện vật cản: còn dùng được
    assert len(rt.asked) == n
    rt.ready_for(dict(guard=False, t_det=None))                      # việc thường: cha có thể vừa gắn / tháo vật
    assert len(rt.asked) == n + 1


def test_hung_worker_is_given_up(monkeypatch):
    monkeypatch.setattr(ow, "BEAT_LOST", 3)
    killed, h = [], object.__new__(ow.WorkerHandle)
    h._lock, h.ready, h.log = threading.Lock(), True, lambda s: None
    h.conn = types.SimpleNamespace(send=lambda x: None, poll=lambda t: time.sleep(0.01), recv=lambda: None)
    h.proc = types.SimpleNamespace(kill=lambda: killed.append(1))
    out = []
    th = threading.Thread(target=lambda: out.append(h.run(dict(q0=np.zeros(7)))), daemon=True)
    th.start()
    th.join(3.0)
    assert out and out[0][1] == "tiến trình điều khiển riêng treo" and killed and not h.ready


# ---------------------------------------------------------------- 4. robot đứng yên
def test_standing_robot_is_watched_while_the_program_computes():
    """Tìm tư thế gắp mất 0.7 s tới hơn 10 s, robot đứng yên: vật động lao vào thì phải né. Trước đây chỉ canh lúc lập đường và lúc chờ."""
    fm = pytest.importorskip("robot7dof_bridge.far_move")
    x, seen = object.__new__(type("X", (fm.FarMove,), {})), []
    x.online = object()
    x.guard_here = lambda ex=None: seen.append(ex) or len(seen) == 2
    moved = []
    val, m = x.guarded(lambda: time.sleep(0.2) or "tư thế", ("vat",), lambda: moved.append(1))
    assert val == "tư thế" and m and moved == [1] and len(seen) > 3 and seen[0] == ("vat",)
    with pytest.raises(ValueError):
        x.guarded(lambda: int("x"))
    x.online = None                                                 # không có chế độ trực tuyến: chạy thẳng như cũ
    assert x.guarded(lambda: 5) == (5, False)


def test_pose_search_runs_guarded():
    """PickAccess.access: cả lúc chờ kết quả lập trước lẫn lúc tìm từng tư thế đều đi qua guarded()."""
    pa = pytest.importorskip("robot7dof_bridge.pick_access")
    from moveit_msgs.msg import MoveItErrorCodes
    pp, calls = object.__new__(pa.PickAccess), []
    pp.vision, pp.excl, pp._ghost_ids, pp.glob = types.SimpleNamespace(require=lambda w: None), ("vat", "vat:base_link"), (), "cbf+plan"
    pp._global_excl = lambda e, g: tuple(i for i in e if ":" in i)
    pp.mp = types.SimpleNamespace(guarded=lambda fn, ex=None: calls.append(ex) or (fn(), False), arm_q=lambda: np.zeros(7), mark=lambda v=None: 0)
    pp._note_plans = lambda *a: None
    opt = (1, "thử", np.eye(3), [0, 0, 80], [0, 0, 0], 28.0, np.zeros(7), [], None, None, None, (None, None), "")
    pp.access_options = lambda *a, **k: iter([opt])
    pp.go_retry = lambda q, v: MoveItErrorCodes.SUCCESS
    assert pp.access([], 0.5, "vật")[3] == 28.0
    pre = types.SimpleNamespace(take=lambda p: None)
    pp.access([], 0.5, "vật", pre=pre)
    assert calls == [("vat:base_link",)] * 3                        # vật sắp gắp vẫn là vật cản khi né tại chỗ


def test_waiting_for_the_robot_to_settle_is_watched():
    """Vừa dừng vì cảnh đổi: canh vật động ngay khi khớp hết quay, không chờ lắng 0.2-0.3 s rồi mới canh."""
    x, _w, gh, fut = _watching()
    quiet, seen = [], []
    x.wait_reached = lambda q, timeout=0, quiet_=None, **k: quiet.append(k.get("quiet"))
    x.guard_here = lambda ex=None: seen.append(time.time())
    fut.done, t = lambda: True, time.time()
    x._stop_and_wait(gh, fut)
    assert quiet == [mx.HANDOFF_QUIET_S] and len(seen) >= 5 and time.time() - t >= mx.REACH_QUIET_S


def _alive(read):
    fm = pytest.importorskip("robot7dof_bridge.far_move")
    x, log = object.__new__(type("X", (fm.FarMove,), {})), []
    x.online, x._mirror = object(), types.SimpleNamespace(stale=lambda: True, refresh=read)
    x.guard_here, x.wait_moveit = lambda ex=None: log.append("canh"), lambda: log.append("chờ MoveIt")
    return x, log


def test_reading_the_scene_before_a_move_is_watched():
    """Robot đứng yên, MoveIt trả lời chậm hoặc treo: trong lúc đợi cảnh vẫn canh vật động. Trước đây luồng chính đứng đợi 5 s rồi mới biết là nó treo."""
    x, log = _alive(lambda: time.sleep(0.15))
    assert x.scene_alive() is False and log.count("canh") >= 3 and "chờ MoveIt" not in log

    def hung():
        time.sleep(0.1)
        raise TimeoutError("treo")
    x, log = _alive(hung)
    assert x.scene_alive() is True and log[0] == "canh" and log[-1] == "chờ MoveIt"
    x._mirror.stale = lambda: False
    log.clear()
    assert x.scene_alive() is False and log == []                   # cảnh còn mới: không tốn gì


def test_path_is_not_run_from_the_old_place_after_an_evasion():
    """Vừa né trong lúc đợi cảnh: robot không còn ở đầu đường, phải lập lại chứ không chạy đường cũ."""
    x = object.__new__(mx.MotionExec)
    x.scene_alive, x._wait0, x.vision_gate, x.online = lambda: True, None, None, None
    goal = types.SimpleNamespace(trajectory=types.SimpleNamespace(joint_trajectory=types.SimpleNamespace(points=[], joint_names=[])))
    assert x._execute(goal, 1.0, dict(qs=[], exclude=())) == mx.REPLAN


@pytest.mark.parametrize("q0, q1, holding, watched", [(0.005, 0.025, False, True), (0.025, 0.014, False, False), (0.014, 0.020, True, False)])
def test_arm_may_evade_only_while_an_empty_hand_opens(q0, q1, holding, watched):
    """Mở kẹp tay không: cánh tay né được. Đóng kẹp, hoặc mở để nhả vật: phải đứng yên."""
    mv = pytest.importorskip("robot7dof_bridge.move_pose")
    from control_msgs.action import FollowJointTrajectory
    x, calls = object.__new__(mv.MovePose), []
    res = types.SimpleNamespace(result=types.SimpleNamespace(error_code=FollowJointTrajectory.Result.SUCCESSFUL, error_string=""))
    x.joint_values, x.arm_q, x._pause_gate, x.geom_mode = lambda: {mv.FINGER: q0}, lambda: np.zeros(7), lambda: None, "inproc"
    x._mirror = types.SimpleNamespace(geom=types.SimpleNamespace(attached=[1] if holding else []))
    import contextlib
    x.assume, x.check_states = lambda **k: contextlib.nullcontext(), lambda qs, ex: types.SimpleNamespace(valid=[True])
    gh = types.SimpleNamespace(accepted=True, get_result_async=lambda: res)
    x.grip_cli = types.SimpleNamespace(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda g: gh)
    x.wait, x.guarded = lambda fut, timeout=30.0: fut, lambda fn, ex=None: calls.append(1) or (fn(), False)
    assert x.move_gripper(q1) == mv.MoveItErrorCodes.SUCCESS and bool(calls) == watched


# ---------------------------------------------------------------- 5. chọn hướng né
def test_fast_object_does_not_slip_through_between_two_check_times():
    """Vật 0.3 m/s đi 15-18 cm giữa hai mốc cũ (0.9 / 1.4 / 2.0 s), hơn bề dày tay + vật: "cách 90 mm" mà thật ra đi xuyên qua tay."""
    from robot7dof_bridge import escape as E
    pl, q = E.EscapePlanner(np.full(7, 0.6), np.full(7, 2.0)), np.array([0.2, 0.6, 0.9, -0.5, 0.0, 0.4, 0.0])
    p, v = np.mean(E.batch_spheres(q, pl.chain)[-3:], axis=0), np.array([0.0, 0.3, 0.0])
    Q, fine = np.repeat(q[None, None], len(E.HORIZON), 1), np.arange(0.0, 2.61, 0.02)

    def box(times, t_hit):
        c = p + np.outer(np.asarray(times) - t_hit, v)
        return [(c, np.tile([0.025, 0.025, 0.05], (len(c), 1)), np.eye(3))]
    for t_hit in (0.7, 1.15, 1.7, 2.3):                             # chạm ở giữa hai mốc
        c, h, R = box(fine, t_hit)[0]
        true = float(pl._at(pl._spheres(np.repeat(q[None, None], len(fine), 1)), c, h, R).min())
        got = pl.distance(Q, box(E.HORIZON, t_hit))[0]
        assert true < 0.0 and got < 0.02 and got - true < 0.035


def test_refining_only_the_leaders_gives_the_same_choice(monkeypatch):
    """Điểm giữa hai mốc chỉ tính cho các mẫu đứng đầu: kết quả phải đúng như tính cho mọi mẫu."""
    from robot7dof_bridge import escape as E
    from robot7dof_bridge import kin
    rng, n = np.random.default_rng(3), 0
    for _ in range(60):
        q = rng.uniform(0.5 * kin.Q_MIN, 0.5 * kin.Q_MAX)
        p, v = kin.fk_frames(q)[int(rng.choice((4, 6, 8)))][:3, 3], np.array([0.0, rng.choice([-1, 1]) * rng.uniform(0.1, 0.3), 0.0])
        c = p - v * rng.uniform(0.6, 2.0) + np.outer(E.HORIZON, v)
        b, out = [(c, np.tile([0.03, 0.03, 0.15], (len(c), 1)), np.eye(3))], []
        for k in (12, 1000):
            monkeypatch.setattr(E, "REFINE_N", k)
            pl = E.EscapePlanner(np.radians([31, 31, 38, 46, 0, 0, 0.0]), np.full(7, 2.0), a_soft=np.full(7, 1.0), t_jerk=0.12)
            out.append(pl.step(q, np.zeros(7), b))
        n += out[0] is not None
        assert (out[0] is None) == (out[1] is None)
        if out[0] is not None:                                      # hướng có thể khác khi hai mẫu bằng điểm; khoảng cách dự đoán thì không được kém hơn
            d = [pl.distance(E.rollout(q, np.zeros(7), r[1], r[2], pl.times), b)[0] for r in out]
            assert d[0] > d[1] - 0.01
    assert n > 20


def test_broken_score_does_not_hang_the_controller():
    """Điểm số NaN (đầu vào hỏng) không được làm vòng 100 Hz lặp mãi."""
    from robot7dof_bridge import escape as E
    pl, q = E.EscapePlanner(np.array([0.5, 0.5, 0.5, 0.5, 0.0, 0.0, 0.0]), np.full(7, 2.0)), np.zeros(7)          # trần 0 -> 0/0 ở mẫu "chạy về đích"
    p = np.mean(pl._spheres(np.zeros((1, 1, 7)))[:, 0, 0], axis=1)
    c = p + np.outer(E.HORIZON - 1.0, [0.0, 0.2, 0.0])
    out = []
    with np.errstate(all="ignore"):
        th = threading.Thread(target=lambda: out.append(pl.step(q, np.zeros(7), [(c, np.tile([0.03, 0.03, 0.2], (len(c), 1)), np.eye(3))], goal=np.zeros(7))), daemon=True)
        th.start()
        th.join(5.0)
    assert out


def test_slow_object_that_is_already_close_gets_a_quick_stop():
    from robot7dof_bridge.dyn_obstacles import DynObstacle
    from robot7dof_bridge.online_exec import stop_ramp_ms
    ob = [DynObstacle("1", np.zeros(3), np.ones(3), 0.0, np.array([0.0, 0.1, 0.0]), 0.0, 0.0, True, "moving")]
    assert stop_ramp_ms(16.0, ob, 100, 0.25) == 200 and stop_ramp_ms(16.0, ob, 100, 0.08) == 100


# ---------------------------------------------------------------- 6. mất camera
def test_camera_lost_for_good_is_reported_soon():
    """Đứng yên mà camera đã mất: chờ vật cản đi là vô ích (cảnh không thể đổi). Trước đây chờ hết 45 s."""
    from test_block_wait import Clock

    from robot7dof_bridge import far_move
    old, c = far_move.time, Clock()
    far_move.time = c
    try:
        x, log = object.__new__(type("X", (far_move.FarMove,), {})), []
        x.vision_gate = types.SimpleNamespace(state=lambda: (c.t < 2.0, "luồng cũ"), wait_s=3.0, wait_since=None)
        x.guard_here, x.robot_problem, x._scene_version = lambda ex=None: False, lambda: None, lambda: 1
        assert x._wait_scene(45.0, need_change=True, log=log.append) is None
        assert 4.5 < c.t < 6.0 and "mất camera" in log[-1]
    finally:
        far_move.time = old


# ---------------------------------------------------------------- 6b. vật cản đi khỏi trong lúc đang tính
def test_obstacle_that_left_while_planning_is_not_waited_for():
    """Lập đường hỏng vì vật cản, vật đi khỏi trước khi việc lập kết thúc: cảnh đã đổi rồi, phải thử lại chứ không chờ thêm một thay đổi nữa."""
    from test_block_wait import OK, Arm, Clock

    from robot7dof_bridge import far_move
    old, c = far_move.time, Clock()
    far_move.time = c
    try:
        arm = Arm(c, [], busy_until=0.0)
        gone = 5.0                                                  # vật đi khỏi ở giây 5, lúc lần lập thứ hai (4 - 8 s) còn đang chạy
        arm._scene_version = lambda: int(c.t >= gone)
        started = []

        def plan(*_a, **_k):
            started.append(c.t)
            c.sleep(4.0)
            return types.SimpleNamespace(ok=started[-1] >= gone, qs=[np.zeros(7), np.ones(7)], info={}, fraction=1.0)
        arm._plan_cbf_once = plan
        code, st = arm._go_joints_cbf(np.ones(7), 0.5, "cbf+plan", (), None, 3, lambda _s: None)
        # hai lần lập trên cảnh cũ đều hỏng; trước đây báo hỏng luôn ở đây
        assert code == OK and len(started) == 3 and c.t < 20.0
    finally:
        far_move.time = old


def test_failed_pose_search_waits_for_a_scene_other_than_the_one_it_started_with():
    """Tìm tư thế thả mất 6 s, vật cản rời chỗ thả ở giây 2: hỏng xong thì chỉ cần cảnh yên 1 s. Trước đây chờ hết 45 s."""
    from test_block_wait import Clock

    from robot7dof_bridge import far_move, pick_access
    old, c, log = far_move.time, Clock(), []
    far_move.time = c
    try:
        mp = object.__new__(type("X", (far_move.FarMove,), {}))
        mp.vision_gate, mp.guard_here, mp.robot_problem = None, lambda ex=None: False, lambda: None
        mp._scene_version = lambda: int(c.t >= 2.0)
        pp = object.__new__(pick_access.PickAccess)
        pp.mp, pp.excl, pp._ghost_ids, pp.vision, pp._global_excl = mp, (), (), types.SimpleNamespace(require=lambda w: None), lambda e, g: ()

        def options(*_a, **_k):
            c.sleep(6.0)
            return iter(())
        pp.access_options = options
        with pytest.raises(pick_access.Fail):
            pp.access([], 0.5, "chỗ thả")
        t = c.t
        assert mp._wait_scene(45.0, need_change=True, log=log.append) is not None and c.t - t < 2.0
    finally:
        far_move.time = old


# ---------------------------------------------------------------- 7. cả hệ thống, vòng kín
@pytest.fixture(scope="module")
def env():
    from robot7dof_bridge import far_move, online_exec, pick_place, pick_safety
    mods = (far_move, geom, mx, online_exec, ow, pick_place, pick_safety)
    old, acm, path, ok = [(m, m.time) for m in mods], geom.ACM.__dict__["from_msg"], list(sys.path), online_exec.rclpy_ok
    import loop_sim
    yield loop_sim.setup()
    for m, t in old:
        m.time = t
    geom.ACM.from_msg, sys.path[:], online_exec.rclpy_ok = acm, path, ok


@pytest.mark.parametrize("t_on, phase, ms", [(-0.080, 0.0, 0.012), (-0.045, 0.035, 0.05), (-0.020, 0.0, 0.05)])
def test_box_put_on_the_path_just_before_the_start(env, t_on, phase, ms):
    """Hộp vào cảnh đúng lúc luồng nền đang hỏi cảnh và luồng chính đang kiểm đường lần cuối: trước đây robot chạy thẳng qua hộp."""
    import dyn_bench as db
    import loop_sim

    from robot7dof_bridge import kin
    p = (np.linalg.inv(env[2]) @ kin.fk_frames(db.Q_A + 0.75 * (db.Q_B - db.Q_A))[8])[:3, 3]
    line = db.Q_A + np.linspace(0, 1, 40)[:, None] * (db.Q_B - db.Q_A)
    box = loop_sim.Mover("hop", (0.05, 0.05, p[2] + 0.03), [(0.0, p[0], p[1])], t_on=0.5 + t_on + phase)
    r = loop_sim.run(env, dict(q0=db.Q_A, q1=db.Q_B, line=line, speed=0.3, lead_in=0.5 + phase, tail=0.2, movers=[box],
                               world=dict(cam_hz=200.0, ms_scene=ms)), seed=3)
    assert r["code"] == mx.REPLAN and r["hit"] is None


def test_moving_object_arrives_as_moveit_hangs(env):
    """MoveIt treo đúng lúc chuyển giao: vẫn né trong lúc nó treo rồi đi tiếp tới đích. Trước đây việc né báo hỏng sau 6 s đứng im."""
    import loop_sim
    import loop_suite
    mk = loop_suite.Maker(env[0], env[2], 1000 + loop_suite.GROUPS.index("treo_dong"))
    for _ in range(5):
        c = mk.case("treo_dong")
    r = loop_sim.run(env, c, seed=104)
    assert not loop_suite.judge(c, r) and not [x for x in r["reasons"] if "tiến trình" in x]


def test_dead_camera_during_a_threat_ends_with_a_clear_error(env):
    """mat_cam_dong: camera chết hẳn lúc đang né. Trước đây đứng 90 s rồi báo TIMED_OUT, hoặc chờ thêm 45 s vật cản "mới tới" rời đi."""
    import loop_sim
    import loop_suite
    mk = loop_suite.Maker(env[0], env[2], 1000 + loop_suite.GROUPS.index("mat_cam_dong"))
    for i in range(20):
        c = mk.case("mat_cam_dong")
        if c["want"] == "refuse":
            break
    r = loop_sim.run(env, c, seed=100 + i)
    assert not loop_suite.judge(c, r) and "thị giác" in r["log"][-1]


# ---------------------------------------------------------------- 9. tầng giám sát ghi đè chớp tắt khi còn điểm đang bay
def _flicker(delay, on, off, skip=1, T=3.0):
    """Tay chạy A -> B, người lấp ló ở gần: tầng giám sát hãm on giây rồi thôi off giây. delay: số nhịp 10 ms mỗi chiều. skip: bộ điều khiển chỉ đọc được một
    trong skip tin trạng thái. Trả về vận tốc (°/s) của các điểm xuống MCU, số lần ghi đè, độ lệch cuối giữa hai bên (°)."""
    from test_review_31_12 import Q_A, Q_B

    from robot7dof_bridge import kin
    from robot7dof_bridge.dyn_obstacles import DynObstacle, ObstacleStore
    from robot7dof_bridge.online_cbf import OnlineParams, OnlineTracker
    from robot7dof_bridge.online_exec import McuLink, slower
    from robot7dof_bridge.servo_guard import ServoGuard
    store = ObstacleStore(0.5, True)
    tr, guard, link = OnlineTracker([Q_A, Q_B], OnlineParams(), q0=Q_A), ServoGuard(store=store, T_base_world=np.eye(4), dt=0.01), McuLink(0.01, 0)
    guard.reset(Q_A)
    wire, back, st, Q = [], [], None, []
    p = kin.fk(Q_A + 0.4 * (Q_B - Q_A))[:3, 3] + [0.0, -0.45, -0.1]
    for k in range(int(T / 0.01)):
        t = k * 0.01
        if k % 3 == 0:
            near = 0.8 < t < 2.4 and t % (on + off) < on
            store.update([DynObstacle("1", p, np.array([0.06, 0.06, 0.4]), 0.0, np.array([0.0, 0.05, 0.0]), 0.01, t, True, "entering")] if near else [], t)
        while back and back[0][0] <= k:
            x = back.pop(0)[1]
            st = x if int(x["seq"]) % skip == 0 else st
        hold, _, shift = link.on_state(st)
        if shift is not None:
            tr.resync(tr.q + shift, tr.qd if link.qd_sent is None else slower(tr.qd, link.qd_sent))
        q, _ = tr.step(t, hold=hold)
        wire.append((k + delay, link.push(q), q, link.ack))
        while wire and wire[0][0] <= k:
            _, seq, q, ack = wire.pop(0)
            qo, inf = guard.filter(q, t, seq, ack)
            back.append((k + 1 + delay, dict(seq=str(seq), lead=8, mode=inf["mode"], override=inf["override"], ok=True, q_sent=[round(float(v), 6) for v in qo],
                                             qd_sent=list(guard.qd) if inf["override"] else None)))
            Q.append(qo)
    return np.degrees(np.diff(np.array(Q)[:, :6], axis=0)) / 0.01, link.n_override, float(np.degrees(np.abs(tr.q - tr.qd * 0.01 * (delay + 1) - guard.q)[:6].max()))


@pytest.mark.parametrize("skip", [1, 3])
@pytest.mark.parametrize("on,off", [(0.12, 0.09), (0.06, 0.06), (0.3, 0.2)])
@pytest.mark.parametrize("delay", [1, 2, 4, 8])
def test_points_in_flight_follow_the_override(delay, on, off, skip):
    """Trước đây các điểm đang bay đi qua nguyên vẹn: tay nhảy về đường cũ rồi nhảy lại, tới 73 °/s và 7276 °/s² (đường chạy chỉ cần 16 °/s)."""
    V, n, gap = _flicker(delay, on, off, skip)
    assert n > 10 and np.abs(V).max() < 20.0
    assert np.abs(np.diff(V, axis=0)).max() / 0.01 < 155.0                       # RELEASE_ACC x 120 °/s²
    assert gap < 0.5                                                              # hai bên vẫn thống nhất robot đang ở đâu


def test_state_that_hides_an_earlier_override_still_reports_the_shift():
    """Tin báo ghi đè bị tin sau đè mất trước khi đọc: độ lệch vẫn phải được bù, và vận tốc của bộ điều khiển giữ nguyên."""
    from robot7dof_bridge.online_exec import McuLink
    ln = McuLink(0.01, 0)
    a, b, c = (ln.push(np.full(7, x)) for x in (0.10, 0.11, 0.12))
    assert ln.ack == a - 1
    _, err, shift = ln.on_state(dict(seq=str(b), lead=3, mode="reduced", override=False, ok=True, q_sent=[0.09] * 7))
    assert err is None and np.allclose(shift, -0.02) and ln.qd_sent is None and ln.ack == b and np.allclose(ln.sent[c], 0.10)


def test_refused_point_is_not_a_shift():
    from robot7dof_bridge.online_exec import McuLink
    ln = McuLink(0.01, 0)
    a = ln.push(np.full(7, 0.1))
    assert ln.on_state(dict(seq=str(a), mode="stop", override=False, ok=False, err="STOP", q_sent=[0.3] * 7)) == (True, "STOP", None)


def test_guard_without_ack_is_unchanged():
    """Bên gửi không báo ack: như cũ, đi tới đúng điểm được gửi."""
    from robot7dof_bridge.servo_guard import ServoGuard
    g = ServoGuard(dt=0.01)
    g.reset(np.zeros(7))
    g.filter(np.full(7, 1e-3), 0.0)
    q, _ = g.filter(np.full(7, 5e-3), 0.01)
    assert np.allclose(q, 5e-3) and not g._shift


def test_ack_travels_in_the_ros_message():
    from robot7dof_bridge import online_exec
    out = []
    for cls, attr in ((online_exec.OnlineExec, "_publish"), (ow._Runtime, "publish")):
        x = object.__new__(cls)
        x.node = types.SimpleNamespace(get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: online_exec.JointState().header.stamp)))
        x.pub = types.SimpleNamespace(publish=out.append)
        getattr(x, attr)(np.zeros(7), 123456789, 123456780)
    assert [(m.header.frame_id, list(m.effort)) for m in out] == [("123456789", [123456780.0])] * 2


def test_resync_keeps_what_has_been_braked():
    """Vận tốc trong tin ghi đè là của điểm gửi từ mấy nhịp trước: không được làm bộ điều khiển nhanh trở lại hay quay về chiều cũ."""
    from robot7dof_bridge.online_exec import slower
    assert np.allclose(slower([24.6, 5.0, 30.0, -8.0], [30.2, -20.0, 12.0, -3.0]), [24.6, 5.0, 12.0, -3.0])


@pytest.mark.parametrize("gap", [0.12, 0.2, 0.3])
@pytest.mark.parametrize("axis,sign", [(0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1)])
def test_fast_arm_can_still_stop_at_the_static_margin(axis, sign, gap):
    """Mọi khớp cùng lao về phía một mặt phẳng tĩnh ở trần vận tốc, như lúc né. Trước đây ràng buộc chỉ bật ở 60 mm và đòi chậm ngay còn 0.1 m/s: khớp hãm
    không kịp, đầu công cụ lấn qua mặt phẳng tới 62 mm. static_fn chỉ trả về cặp gần hơn tầm xét của bộ điều khiển (REACH_MAX)."""
    from test_review_31_12 import Q_A, Q_B

    from robot7dof_bridge import kin, online_cbf
    p, n = online_cbf.OnlineParams(), np.zeros(3)
    n[axis] = sign
    for q0 in (Q_A, 0.5 * (Q_A + Q_B), Q_B):
        q, qd, d_min, w = q0.copy(), np.zeros(7), 9.0, kin.fk(q0)[:3, 3] - gap * n
        for _ in range(300):
            F = kin.fk_frames(q)
            x, a = F[-1][:3, 3], n @ kin.jacobian(F)[:3]
            d = float(n @ (x - w))
            d_min = min(d_min, d)
            prox = [kin.Proximity(d, 7, x, n, 0, x - d * n, "tool_link", "ban")] if d < online_cbf.REACH_MAX else []
            qd, _ = online_cbf.online_qp(q, qd, -np.sign(a) * p.cbf.qd_scale * p.cbf.qd_max * (np.abs(a) > 0.02), prox, [], p, F=F)
            q = q + 0.01 * qd
        assert d_min > p.cbf.d_safe - 5e-4


def test_reach_grows_with_speed():
    """Tầm xét vật tĩnh: d_act khi đứng yên và chạy đường thường, dài ra khi đang né nhanh."""
    from test_review_31_12 import Q_A, Q_B

    from robot7dof_bridge.online_cbf import REACH_MAX, OnlineParams, OnlineTracker
    p = OnlineParams()
    tr = OnlineTracker([Q_A, Q_B], p, q0=Q_A)
    assert tr.reach == p.cbf.d_act
    assert max((tr.step(0.01 * k), tr.reach)[1] for k in range(150)) < p.cbf.d_act + 0.01
    tr.resync(tr.q, p.cbf.qd_scale * p.cbf.qd_max * [0, 1, 1, 0, 0, 0, 0])
    tr.step(1.5)
    assert p.cbf.d_act + 0.03 < tr.reach <= REACH_MAX


def test_self_collision_while_evading_on_a_slow_link(env):
    """may_cham:1 của seed 9: đường tin trễ 25-40 ms, đang né 0.3 m/s. Trước đây 3/60 lượt gripper đập vào khâu 1 (sâu nhất 21 mm); sau khi sửa 0/80."""
    import loop_sim
    import loop_suite
    for k in (1, 40, 54):
        mk = loop_suite.Maker(env[0], env[2], 9000 + loop_suite.GROUPS.index("may_cham"))
        c = [mk.case("may_cham") for _ in range(2)][-1]
        r = loop_sim.run(env, c, seed=901 + 1000 * k)
        assert r["d_stat"][0] > 0.0, r["d_stat"]
