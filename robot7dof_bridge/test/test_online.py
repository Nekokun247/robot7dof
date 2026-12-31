"""Kiểm thử giai đoạn 3: công thức SSM (ISO 10218-2:2025), tầng giám sát, CBF-QP trực tuyến với vật cản động.
Chạy không cần ROS / coal (vật cản động đo bằng mô hình cầu của safety.robot_spheres)."""
import math
import os
import time
import types

import numpy as np
import pytest

from robot7dof_bridge import kin
from robot7dof_bridge import safety as sf
from robot7dof_bridge.dyn_obstacles import DynObstacle, ObstacleStore, parse_obstacles_json, sphere_proximities
from robot7dof_bridge.online_cbf import OnlineParams, OnlineTracker, online_qp, simulate

Q_A = np.radians([-40, 30, 0, -60, 0, 30, 0])
Q_B = np.radians([40, 30, 0, -60, 0, 30, 0])
I4 = np.eye(4)


# ------------------------------------------------------------------ SSM
def test_max_approach_speed_is_root_of_protective_distance():
    cfg = sf.SSMConfig()
    for d, vh in [(0.10, 0.0), (0.20, 0.3), (0.5, 2.0), (0.08, 0.1)]:
        v = sf.max_approach_speed(d, vh, cfg)
        if v > 0:
            assert sf.protective_distance(vh, v, cfg) == pytest.approx(d, abs=1e-9)
            assert sf.protective_distance(vh, v * 1.01, cfg) > d
        else:
            assert sf.protective_distance(vh, 0.0, cfg) >= d


def test_human_profile_forces_stop_in_small_workcell():
    """K = 2000 mm/s (ISO 13855): bàn tay cách 0.3 m đã nằm trong vùng bảo vệ ⇒ không được tiến lại."""
    cfg = sf.SSMConfig()
    vh = sf.approach_speed([1, 0, 0], [0, 0, 0], 0.0, cfg.human)
    assert vh == pytest.approx(2.0)
    assert sf.max_approach_speed(0.30, vh, cfg) == 0.0
    assert sf.max_approach_speed(0.60, vh, cfg) > 0.0


def test_intrusion_distance_iso13855():
    assert sf.intrusion_c_iso13855(14) == 0.0
    assert sf.intrusion_c_iso13855(40) == pytest.approx(0.208)
    assert sf.intrusion_c_iso13855(60) == pytest.approx(0.850)


def test_monitor_stop_and_auto_resume_with_hysteresis():
    cfg = sf.SSMConfig(resume_s=0.3)
    m = sf.SSMMonitor(cfg)
    assert m.step([], 0.0)[0] == sf.FULL
    mode, sc, v = m.step([(0.30, 0.2, 0.0)], 0.1)
    assert mode == sf.REDUCED and 0 < sc < 1
    assert m.step([(0.04, 0.3, 0.0)], 0.2)[0] == sf.STOP
    # vừa đủ xa nhưng chưa qua phần trễ khoảng cách: vẫn dừng
    d_edge = sf.protective_distance(0.3, cfg.v_stop, cfg) + 0.002
    assert m.step([(d_edge, 0.3, 0.0)], 0.3)[0] == sf.STOP
    # đủ xa: phải liên tục resume_s giây mới chạy lại
    assert m.step([(0.4, 0.3, 0.0)], 0.4)[0] == sf.STOP
    assert m.step([(0.4, 0.3, 0.0)], 0.6)[0] == sf.STOP
    assert m.step([(0.4, 0.3, 0.0)], 0.75)[0] == sf.REDUCED
    assert m.n_stop == 1


def test_box_distance_matches_brute_force():
    rng = np.random.default_rng(3)
    c, half = np.array([0.3, -0.1, 0.2]), np.array([0.05, 0.02, 0.08])
    a = 0.6
    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    P = c + rng.uniform(-0.2, 0.2, (200, 3))
    d, n = sf.box_distance(P, c, half, R)
    for p, di, ni in zip(P, d, n):
        loc = R.T @ (p - c)
        cl = np.clip(loc, -half, half)
        if np.all(np.abs(loc) <= half):
            assert di <= 0
        else:
            assert di == pytest.approx(np.linalg.norm(loc - cl), abs=1e-12)
            assert np.allclose(R @ (loc - cl) / np.linalg.norm(loc - cl), ni)


def test_parse_obstacles_json_bad_items_and_future_stamp():
    data = {"stamp": 100.0, "obstacles": [
        {"id": 1, "center_world_mm": [300, 200, 50], "size_mm": [40, 40, 100], "yaw_world_deg": 30,
         "vel_world_mps": [0.2, 0, 0], "vel_std_mps": 0.02, "is_moving": True, "motion": "moving"},
        {"id": 2, "center_world_mm": [100, 100, 50], "size_mm": [40, 40, 100], "is_moving": False},
        {"id": 3, "center_world_mm": [1, 2], "size_mm": [1, 1, 1]}]}
    obs = parse_obstacles_json(data, t_recv=100.02)
    assert [(o.oid, o.moving) for o in obs] == [("1", True), ("2", False)]          # vật 3 thiếu tọa độ: bỏ
    assert obs[0].center_at(100.5) == pytest.approx([0.4, 0.2, 0.05])
    obs = parse_obstacles_json({**data, "stamp": 200.0}, t_recv=100.0)
    assert obs[0].stamp == 100.0                            # stamp ở tương lai -> lấy lúc nhận


# ------------------------------------------------------------------ CBF-QP trực tuyến
def _dyn_fn(obs_list, t_stop=math.inf):
    """Vật cản chuyển động thẳng đều (dừng sau t_stop); mỗi lần đo là một tin mới (stamp = t) như camera thật."""
    def at(t):
        out = []
        for o in obs_list:
            tt = min(t, t_stop)
            mv = t < t_stop
            out.append(DynObstacle(o.oid, o.center + o.vel * tt, o.size, o.yaw, o.vel if mv else np.zeros(3),
                                   o.vel_std, t, mv, o.motion))
        return out

    def fn(q, t):
        return sphere_proximities(kin.fk_frames(q), at(t), t, I4, max_distance=0.4)
    fn.at = at
    return fn


def test_online_qp_retreats_from_approaching_obstacle():
    """Vật cản lao vào khuỷu: ràng buộc phụ thuộc thời gian bắt robot lùi (nᵀJ q̇ ≥ nᵀv_O − α h > 0).
    Một chu kỳ từ đứng yên: bỏ giới hạn gia tốc để xét riêng ràng buộc (giới hạn gia tốc được thử ở bài khác)."""
    p = OnlineParams(a_max=np.full(7, 1e3), a_brake=np.full(7, 1e3))
    q = Q_A.copy()
    F = kin.fk_frames(q)
    elbow = F[4][:3, 3]
    ob = DynObstacle("x", elbow + np.array([0.0, 0.0, 0.20]), np.array([0.04, 0.04, 0.04]), 0.0,
                     np.array([0.0, 0.0, -0.25]), 0.0, 0.0, True, "moving")
    pd = sphere_proximities(F, [ob], 0.0, I4)
    x = min(pd, key=lambda r: r.d)
    qd, info = online_qp(q, np.zeros(7), np.zeros(7), [], pd, p, F=F)
    a = x.n @ kin.jacobian(F, upto=x.k, point=x.p)[:3]
    v_n = float(x.n @ x.v_o)
    h = x.d - p.cbf.d_safe - p.z_d - v_n * (p.t_react + v_n / (2 * p.a_esc))
    need = -p.cbf.alpha_eff * h + v_n
    assert need > 0
    assert a @ qd >= need - 1e-6 - info["slack"]
    assert info["slack"] < 1e-4


def test_online_qp_respects_accel_limit():
    p = OnlineParams()
    q = Q_A.copy()
    qd_prev = np.zeros(7)
    v_ref = np.full(7, 0.5)
    for _ in range(20):
        qd, _ = online_qp(q, qd_prev, v_ref, [], [], p)
        assert np.all(np.abs(qd - qd_prev) <= p.a_max * p.dt + 1e-9)
        qd_prev = qd
        q = q + p.dt * qd


def test_tracker_reaches_goal_without_obstacles():
    p = OnlineParams()
    tr = OnlineTracker([Q_A, Q_B], p)
    Qc, _, infos = simulate(tr, t_max=10.0)
    assert tr.state == "done"
    assert np.max(np.abs(Qc[-1] - Q_B)) < p.tol
    v = np.diff(Qc, axis=0) / p.dt
    a = np.diff(v, axis=0) / p.dt
    assert np.all(np.abs(v) <= p.cbf.qd_max * p.cbf.qd_scale + 1e-6)
    assert np.all(np.abs(a) <= p.a_brake + 1e-6)


def _min_dist(Qc, fn, dt):
    dm = math.inf
    for i, q in enumerate(Qc):
        pr = sphere_proximities(kin.fk_frames(q), fn.at(i * dt), i * dt, I4, max_distance=1.0)
        if pr:
            dm = min(dm, min(x.d for x in pr))
    return dm


def test_tracker_avoids_obstacle_crossing_the_path():
    """Khối 6 cm đi ngang qua vùng quét của cánh tay ở 0.15–0.3 m/s: robot giảm tốc / né, vẫn tới đích, không chạm."""
    p = OnlineParams()
    tr0 = OnlineTracker([Q_A, Q_B], p)
    Q0, _, _ = simulate(tr0, t_max=10.0)
    mid = kin.fk_frames(Q0[len(Q0) // 2])[7][:3, 3]
    for vx in (0.15, 0.3):
        fn = _dyn_fn([DynObstacle("c", mid + np.array([-0.35, 0.0, 0.0]), np.full(3, 0.06), 0.0,
                                  np.array([vx, 0.0, 0.0]), 0.01, 0.0, True, "moving")])
        tr = OnlineTracker([Q_A, Q_B], p, dyn_fn=fn)
        Qc, _, infos = simulate(tr, t_max=20.0)
        assert tr.state in ("done", "blocked"), infos[-1]       # blocked: đã né xa đường, bộ điều khiển thật chờ vật đi hẳn rồi lập lại đường
        assert vx > 0.2 or (tr.state == "done" and np.max(np.abs(Qc[-1] - Q_B)) < p.tol)
        assert _min_dist(Qc, fn, p.dt) >= p.cbf.d_safe, vx
        assert tr.state == "blocked" or len(Qc) > len(Q0)       # robot đã phải nhường đường


def _side(p, side, q=np.radians([20, 40, 0, -70, 0, 30, 0]), speed=0.2):
    el = kin.fk_frames(q)[4][:3, 3]
    v = -np.array(side) / np.linalg.norm(side) * speed
    fn = _dyn_fn([DynObstacle("h", el + np.array(side), np.full(3, 0.05), 0.0, v, 0.01, 0.0, True, "moving")],
                 t_stop=0.24 / speed)
    tr = OnlineTracker([q, q], p, dyn_fn=fn)
    tcp0 = kin.fk(q)[:3, 3]
    dmin, dev = math.inf, 0.0
    for k in range(300):
        qq, _ = tr.step(k * p.dt)
        dev = max(dev, float(np.linalg.norm(kin.fk(qq)[:3, 3] - tcp0)))
        dmin = min(dmin, min(x.d for x in fn(qq, k * p.dt)))
    return dmin, dev


def test_tracker_dodges_obstacle_coming_at_elbow_using_redundancy():
    """Khối lao vào khuỷu 0.2 m/s rồi dừng sát chỗ khuỷu đứng: robot đang giữ ở đích phải né. Trọng số giữ đầu công
    cụ (w_tcp) làm QP né bằng chuyển động trong không gian rỗng: đầu công cụ lệch ít hơn so với w_tcp = 0."""
    for side in ([0, 0.3, 0], [0, 0, 0.3]):
        d5, dev5 = _side(OnlineParams(), side)
        d0, dev0 = _side(OnlineParams(w_tcp=0.0), side)
        assert d5 >= OnlineParams().cbf.d_safe, (side, d5)
        assert dev5 < dev0 + 0.01, (side, dev5, dev0)       # 28/12: có giới hạn độ giật thì hai cách gần bằng nhau khi vật vào ngang


# ------------------------------------------------------------------ tầng giám sát độc lập (bridge)
def _guard(motion="moving", vel=(-0.2, 0.0, 0.0), d_off=0.12):
    from robot7dof_bridge.dyn_obstacles import ObstacleStore
    from robot7dof_bridge.servo_guard import ServoGuard
    st = ObstacleStore()
    g = ServoGuard(sf.SSMConfig(), st, np.eye(4), dt=0.01)
    q = Q_B.copy()
    el = kin.fk_frames(q)[4][:3, 3]
    ob = DynObstacle("1", el + np.array([d_off, 0, 0]), np.full(3, 0.05), 0.0, np.array(vel, float), 0.01, 0.0,
                     True, motion)
    st.update([ob], 0.0)
    g.reset(q)
    return g, q, el


def test_guard_brakes_for_human_and_lets_robot_retreat_from_object():
    # người (đi vào từ mép ảnh): mọi lệnh bị thay bằng giảm tốc rồi đứng yên (dừng loại 2)
    g, q, el = _guard("entering")
    q_cmd = q + np.radians([0, -2, 0, 0, 0, 0, 0])
    q_out, info = g.filter(q_cmd, 0.0)
    assert info["mode"] == sf.STOP and info["override"] and np.allclose(q_out, q)
    # vật thường đã vào vùng bảo vệ: lệnh làm robot tách xa được cho qua, lệnh lại gần bị chặn
    g, q, el = _guard("moving", d_off=0.09)
    best = None
    for j in range(7):
        for s in (+1, -1):
            dq = np.zeros(7)
            dq[j] = s * math.radians(0.5)
            d_new = min(it[0] for it in g._items(q + dq, 0.0)[0])
            if best is None or d_new > best[0]:
                best = (d_new, dq)
    g.reset(q)
    _, info = g.filter(q + best[1], 0.0)
    assert info["mode"] == sf.STOP and not info["override"]
    g.reset(q)
    q_out, info = g.filter(q - best[1], 0.0)
    assert info["override"] and np.allclose(q_out, q)


def test_guard_scales_step_in_reduced_mode():
    g, q, el = _guard("moving", vel=(-0.05, 0.0, 0.0), d_off=0.25)
    worst = None
    for j in range(7):
        for s in (+1, -1):
            dq = np.zeros(7)
            dq[j] = s * math.radians(1.0)
            d_new = min(it[0] for it in g._items(q + dq, 0.0)[0])
            if worst is None or d_new < worst[0]:
                worst = (d_new, dq)
    q_out, info = g.filter(q + worst[1], 0.0)
    assert info["mode"] == sf.REDUCED
    if info["v_dir"] > info["v_allow"]:
        assert info["override"]
        assert np.linalg.norm(q_out - q) < np.linalg.norm(worst[1])


# ------------------------------------------------------------------ MCU (robot ảo): watchdog liên lạc + SLS (v0.21)
def _sim():
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "robot7dof_bridge"))
    from sim_link import SimLink
    return SimLink()


def _begin(L, dt_ms, prefill=2):
    return L.stream_setup([90.0] * 6, [500.0] * 6)[0] == "OK" and L.traj_begin(dt_ms, prefill)[0] == "OK"


def test_sim_mcu_link_watchdog_halts_trajectory():
    import time
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        assert _begin(L, 10)
        assert L.safety_cfg(100, 100, 1)[0] == "OK"
        pts = [(q0 + [0.3 * k, 0, 0, 0, 0, 0, 0], 0) for k in range(1, 40)]
        for i in range(0, 39, 3):
            L.traj_points(i, pts[i:i + 3])
        time.sleep(0.25)                              # PC im lặng > 100 ms: MCU bỏ các điểm còn chờ và dừng
        st, s = L.traj_status()
        sc = L.safety_cfg()[1]
        assert sc["halts"] == 1 and sc["reason"] == 1
        assert s["state"] == 4 and s["played"] < 39
    finally:
        L.close()


def test_sim_mcu_safety_limited_speed():
    import time
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        assert _begin(L, 10)
        assert L.safety_cfg(0, 10, 1)[0] == "OK"      # 10 % vmax
        step = 0.9 * L.vmax[0] * 0.01                 # lệnh J1 chạy 90 % vmax
        pts = [(q0 + [step * k, 0, 0, 0, 0, 0, 0], 0) for k in range(1, 31)]
        for i in range(0, 30, 3):
            L.traj_points(i, pts[i:i + 3])
        L.traj_end()
        time.sleep(0.6)
        moved = L.target[0] - q0[0]
        assert moved <= 30 * (0.1 * L.vmax[0] * 0.01 + 0.01) + step + 1e-6, moved   # tụt sau quỹ đạo
        assert moved < 0.2 * 30 * step                 # chỉ đi ~10–20 % quãng lệnh
        assert L.safety_cfg()[1]["sls_ticks"] > 0
    finally:
        L.close()


def test_sphere_model_covers_collision_meshes():
    """Mô hình cầu của tầng giám sát (safety.SPHERE_CHAIN) phải BẢO THỦ so với mesh va chạm: khoảng cách theo mô hình
    cầu ≤ khoảng cách mesh + 3 mm (đo bằng coal, 300 tư thế / vị trí hộp ngẫu nhiên)."""
    pytest.importorskip("coal")
    pytest.importorskip("xacro")
    import os
    import sys
    sys.path.insert(0, os.path.dirname(__file__))
    from eval_dynamic import robot_model
    from robot7dof_bridge import geom
    from robot7dof_bridge.dyn_obstacles import dyn_proximities
    try:
        rm = robot_model()
    except Exception as e:                                         # noqa: BLE001
        pytest.skip(f"không dựng được mô hình robot ({e})")
    sg = geom.SceneGeom(rm)
    Tw = rm.link_poses(np.zeros(7))["base_link"]
    Tb = np.linalg.inv(Tw)
    rng = np.random.default_rng(7)
    worst = -1.0
    for _ in range(300):
        q = rng.uniform(kin.Q_MIN, kin.Q_MAX)
        c = Tw[:3, :3] @ rng.uniform([-0.3, -0.4, 0.0], [0.6, 0.4, 0.6]) + Tw[:3, 3]
        ob = DynObstacle("o", c, np.full(3, 0.03), 0.0, np.zeros(3), 0.0, 0.0, False, "static")
        pm = [x for x in dyn_proximities(sg, q, [ob], 0.0, Tb, max_distance=0.6)
              if x.k >= 1 and x.body not in ("left_link", "right_link")]
        ps = sphere_proximities(kin.fk_frames(q), [ob], 0.0, Tb, max_distance=0.6)
        if pm and ps:
            worst = max(worst, min(x.d for x in ps) - min(x.d for x in pm))
    assert worst <= 0.003, worst


def test_static_constraints_win_over_dynamic_ones():
    """Vật cản động ép khuỷu xuống, ngay dưới khuỷu là vật cản tĩnh: QP không được đổi việc né vật cản động lấy việc
    lấn vật cản tĩnh (biến chùng tĩnh ≈ 0, phần không thỏa dồn vào biến chùng động)."""
    p = OnlineParams(a_max=np.full(7, 1e3), a_brake=np.full(7, 1e3))
    q = Q_A.copy()
    F = kin.fk_frames(q)
    pe = F[4][:3, 3]
    stat = [kin.Proximity(p.cbf.d_safe + 0.002, 4, pe.copy(), np.array([0.0, 0.0, 1.0]), -1, pe - [0, 0, 0.012],
                          "link4", "ban")]
    from robot7dof_bridge.dyn_obstacles import DynProximity
    dyn = [DynProximity(0.03, 4, pe.copy(), np.array([0.0, 0.0, -1.0]), -1, pe + [0, 0, 0.03], "link4", "dyn_1",
                        v_o=np.array([0.0, 0.0, -0.3]), v_std=0.0, motion="moving", oid="1", moving=True)]
    qd, info = online_qp(q, np.zeros(7), np.zeros(7), stat, dyn, p, F=F)
    a_s = stat[0].n @ kin.jacobian(F, upto=4, point=pe)[:3]
    assert info["slack_static"] < 1e-6
    assert info["slack"] > 0.05
    assert a_s @ qd >= -p.cbf.alpha_eff * 0.002 - 1e-6


def test_guard_never_sends_step_above_mcu_limit():
    """Lệnh nhảy xa (vd. điểm đến đảo thứ tự) bị co về ≤ 1.4 × vmax × dt: MCU không bao giờ từ chối 'nhảy quá xa'."""
    from robot7dof_bridge.servo_guard import ServoGuard
    from robot7dof_bridge.trajectory import DEFAULT_VMAX
    g = ServoGuard(sf.SSMConfig(), dt=0.01)
    g.reset(Q_A)
    q_out, _ = g.filter(Q_A + np.radians(2.0), 0.0)
    assert np.all(np.abs(q_out - Q_A) <= np.radians(DEFAULT_VMAX) * 0.01 * 1.4 + 1e-12)


# ------------------------------------------------------------------ v0.22: TRAJ_TRIM (chế độ lai, chuyển giao không dừng)
def test_sim_mcu_trim_keeps_session_open_and_continues():
    """TRAJ_TRIM giữ đúng keep điểm, phiên vẫn mở; điểm gửi tiếp từ next_index mới, nối với điểm cuối còn giữ."""
    import time
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        step = np.r_[0.5, 0, 0, 0, 0, 0, 0]
        assert _begin(L, 20)
        pts = [(q0 + step * k, 0) for k in range(1, 46)]
        for i in range(0, 45, 3):
            assert L.traj_points(i, pts[i:i + 3])[0] == "OK"
        time.sleep(0.15)
        st, d = L.traj_trim(5)
        assert st == "OK" and d["kept"] == 5
        assert d["next_index"] == d["played"] + 5 or d["next_index"] == d["played"] + 4   # MCU có thể vừa phát 1 điểm
        k_last = d["next_index"]                                   # điểm thứ k_last (1-based) là điểm cuối giữ lại
        assert np.allclose(d["q_last"], q0 + step * k_last)
        assert np.allclose(np.subtract(d["q_last"], d["q_prev"]), step)
        # gửi tiếp hướng khác (khớp 2), nối từ q_last: phải được nhận (không bị coi là nhảy cóc)
        step2 = np.r_[0, 0.4, 0, 0, 0, 0, 0]
        more = [(np.asarray(d["q_last"]) + step2 * k, 0) for k in range(1, 7)]
        assert L.traj_points(d["next_index"], more[:3])[0] == "OK"
        assert L.traj_points(d["next_index"] + 3, more[3:])[0] == "OK"
        L.traj_end()
        time.sleep(0.5)
        s = L.traj_status()[1]
        assert s["state"] == 4
        assert s["played"] == d["next_index"] + 6
        assert np.allclose(L.target[:2], more[-1][0][:2], atol=0.05)
        assert abs(L.target[0] - (q0[0] + 0.5 * k_last)) < 0.05      # khớp 1 dừng ở điểm cuối giữ lại, không tới cuối
    finally:
        L.close()


def test_online_runner_adopts_trimmed_session_without_new_begin():
    """OnlineRunner(adopt=...) tiếp quản phiên sau TRAJ_TRIM: không TRAJ_BEGIN (MCU không bị huỷ/khởi động lại)."""
    import os
    import sys
    import time
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "robot7dof_bridge"))
    from traj_runner import OnlineRunner
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        step = np.r_[0.4, 0, 0, 0, 0, 0, 0]
        assert _begin(L, 20)
        pts = [(q0 + step * k, 0) for k in range(1, 31)]
        for i in range(0, 30, 3):
            L.traj_points(i, pts[i:i + 3])
        time.sleep(0.1)
        st, d = L.traj_trim(6)
        assert st == "OK"
        begins = []
        orig = L.traj_begin
        L.traj_begin = lambda *a, **k: (begins.append(a), orig(*a, **k))[1]
        r = OnlineRunner(L, L.vmax[:7], np.full(7, 500.0), 10, 2, 0.15, adopt=dict(d, dt_ms=20))
        r.start()
        q = np.asarray(d["q_last"], float)
        for _ in range(10):
            q = q + step
            assert r.push(q)
            time.sleep(0.02)
        r.join(3.0)
        assert not begins
        assert r.status()["err"] == ""
        assert r.dt_ms == 20
        assert abs(L.target[0] - q[0]) < 0.05
        assert L.tj_under == 0 or L.tj_under <= 2
    finally:
        L.close()


def test_sim_mcu_scale_stops_on_path_and_resumes():
    """v0.23 TRAJ_SCALE: 1000 ‰ phát như cũ; về 0 theo dốc thì robot dừng TRÊN đường (điểm ra nằm trên đoạn giữa hai điểm
    đệm, played và bộ đệm đứng yên); về lại 1000 ‰ thì chạy tiếp tới đúng điểm cuối."""
    import time
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        step = np.r_[0.3, 0.15, 0, 0, 0, 0, 0]
        assert _begin(L, 10)
        pts = [(q0 + step * k, 0) for k in range(1, 61)]
        for i in range(0, 60, 3):
            assert L.traj_points(i, pts[i:i + 3])[0] == "OK"
        time.sleep(0.1)
        st, d = L.traj_scale(0, 200)
        assert st == "OK" and d["target"] == 0
        time.sleep(0.4)                                          # dốc 200 ms -> đã dừng
        st, d1 = L.traj_scale()
        assert d1["rate"] == 0
        p1, s1 = L.tj_sent.copy(), L.traj_status()[1]
        time.sleep(0.2)
        p2, s2 = L.tj_sent.copy(), L.traj_status()[1]
        assert np.allclose(p1, p2) and s1["played"] == s2["played"] and s1["fill"] == s2["fill"]
        k = (p1[0] - q0[0]) / step[0]                            # chỉ số nguồn thực: điểm ra nằm đúng trên đường
        assert np.allclose(p1, q0 + step * k, atol=1e-6) and 1 < k < 59
        # quãng dừng ~ nửa dốc (r giảm tuyến tính 1 -> 0 trong 20 nhịp): tiến thêm ~10 điểm sau lệnh, không phải 0 hay 40
        assert L.traj_scale(1000, 100)[0] == "OK"
        L.traj_end()
        time.sleep(0.8)
        s = L.traj_status()[1]
        assert s["state"] == 4 and s["played"] == 60
        assert np.allclose(L.tj_sent, pts[-1][0])
    finally:
        L.close()


def test_sim_mcu_scale_zero_with_end_finishes_session():
    """END + hệ số 0 (chuyển giao kiểu dừng êm sau khi đã ra lệnh dừng trên đường): MCU kết thúc phiên, không treo."""
    import time
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        assert _begin(L, 10)
        pts = [(q0 + np.r_[0.2, 0, 0, 0, 0, 0, 0] * k, 0) for k in range(1, 61)]
        for i in range(0, 60, 3):
            L.traj_points(i, pts[i:i + 3])
        time.sleep(0.05)
        L.traj_scale(0, 300)
        st, d = L.traj_trim(5, end=True)
        assert st == "OK"
        time.sleep(0.6)
        s = L.traj_status()[1]
        assert s["state"] == 4 and s["played"] < 60
    finally:
        L.close()


def test_online_session_boundary_gap_does_not_drop_points():
    """Hai đoạn trực tuyến nối nhau với khe nghỉ SÁT idle_s (bridge tự đóng phiên khi rảnh idle_s): mọi điểm đẩy vào
    phải tới MCU, không lần đẩy nào thất bại (trước 17/12: điểm rơi vào phiên đang đóng bị mất -> robot dừng thiếu
    đích / MCU từ chối ERR_PARAM). Đếm số điểm MCU thật sự nhận qua mọi phiên."""
    import os
    import sys
    import time
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "robot7dof_bridge"))
    from robot_bridge import RobotBridge
    br = RobotBridge(sim=True)
    L = br.link
    got = [0]
    orig = L.traj_points

    def counting(first_index, points, timeout=0.5):
        before = L.tj_next
        r = orig(first_index, points, timeout)
        got[0] += max(0, L.tj_next - before)
        return r
    L.traj_points = counting
    try:
        q = np.r_[L.q[:6], 0.0].astype(float)
        idle = 0.06
        n_push = n_fail = 0
        rng = np.random.default_rng(3)
        for seg in range(40):
            for k in range(4):
                q = q + np.r_[0.02, 0, 0, 0, 0, 0, 0] * (1 if seg % 2 == 0 else -1)
                ok, _ = br.servo_push(q, dt_ms=10, prefill=1, idle_s=idle)
                n_push += 1
                n_fail += not ok
                time.sleep(0.01)
            time.sleep(idle + rng.uniform(-0.015, 0.015))       # khe nghỉ quét quanh idle_s
        time.sleep(0.5)
        assert n_fail == 0
        assert got[0] == n_push, (got[0], n_push)
    finally:
        L.close()


def test_sim_mcu_continues_after_underrun():
    """v0.30.1: bộ đệm hụt điểm rồi có điểm lại thì mọi điểm sau đó vẫn phải được phát (v0.23..v0.30.0: robot đứng yên tới
    hết phiên mà vẫn báo DONE). Robot ảo trước đây chép đúng lỗi này của firmware."""
    import time
    L = _sim()
    try:
        q0 = np.r_[L.q[:6], 0.0]
        assert _begin(L, 10)
        for b in range(4):                                # 4 đợt 10 điểm, nghỉ dài hơn thời gian phát -> hụt sau mỗi đợt
            for i in range(10 * b, 10 * b + 10, 2):
                assert L.traj_points(i, [(q0 + [0.2 * (k + 1), 0, 0, 0, 0, 0, 0], 0) for k in (i, i + 1)])[0] == "OK"
            time.sleep(0.25)
        L.traj_end()
        time.sleep(0.3)
        s = L.traj_status()[1]
        assert s["underruns"] >= 3 and s["state"] == 4 and s["played"] == 40
        assert abs(L.target[0] - (q0[0] + 8.0)) < 0.01
    finally:
        L.close()


def test_not_following_reports_robot_that_did_not_move():
    ast_src = open(os.path.join(os.path.dirname(__file__), "..", "robot7dof_bridge", "online_exec.py"), encoding="utf-8").read()
    ns = {"np": np}
    exec(ast_src[ast_src.index("NOT_FOLLOWING_DEG"):ast_src.index("def empty_rec")], ns)      # không cần ROS
    f, q = ns["not_following"], np.radians([10, 20, 30, 40, 50, 60, 70.0])
    assert f(q, q) is None and f(q, q + np.radians([2.5, 0, 0, 0, 0, 0, 9])) is None
    assert "J3" in f(q, q - np.radians([0, 0, 25, 0, 0, 0, 0]))


def test_path_speed_is_smooth_and_reaches_the_end():
    """24/12: khởi hành và về đích dạng chữ S. Gia tốc không nhảy bậc, đi hết đường, không vượt v_path."""
    from online_cbf import path_speed
    p = OnlineParams(v_path=0.2)
    for L in (0.02, 0.1, 0.5, 1.2):
        s, t, v = 0.0, 0.0, [0.0]
        while s < L and t < 60:
            v.append(p.v_path * path_speed(t + p.dt, L - s, p))
            s += v[-1] * p.dt
            t += p.dt
        a = np.diff(np.r_[v, 0.0]) / p.dt
        assert t < L / p.v_path + 2.5 and max(v) <= p.v_path + 1e-9
        if L >= 0.5:                                          # đủ dài để chạy đều
            assert np.abs(a).max() < 1.6 * p.v_path / p.ramp_s
            assert np.abs(np.diff(a[1:-1])).max() < 0.4 * p.v_path / p.ramp_s     # hình thang cũ: 1.0; phần còn lại là sàn 1 % ở cuối


def test_direction_changes_gradually_along_a_dense_path():
    """Đường 80 điểm cong đều: vận tốc khớp không đi bậc thang; đường gấp khúc thưa: chỉ bo trong w_blend."""
    u = np.linspace(0, 1, 80)[:, None]
    P = np.hstack([0.4 * u, 0.3 * u ** 2, np.zeros((80, 5))])
    tr = OnlineTracker(P, OnlineParams(v_path=0.2))
    t = np.array([tr._ref(s)[1] for s in np.linspace(0, tr.L * 0.999, 2000)])
    assert np.abs(np.diff(t, axis=0)).max() < 2e-3
    Z = np.zeros((3, 7)); Z[1, 0] = 0.5; Z[2, 0], Z[2, 1] = 0.5, 0.5
    tr = OnlineTracker(Z, OnlineParams())
    assert np.allclose(tr._ref(0.4)[1], np.eye(7)[0]) and np.allclose(tr._ref(0.6)[1], np.eye(7)[1])
    assert np.allclose(tr._ref(0.5)[1], 0.5 * (np.eye(7)[0] + np.eye(7)[1]))


def _finger_pair(q):
    """Một cặp tự va chạm giả: ngón kẹp cách đế 27 mm (tư thế gắp thật), đẩy đầu công cụ lên."""
    p = kin.fk(q)[:3, 3]
    n = np.array([0.0, 0.0, 1.0])
    return [kin.Proximity(0.027, 7, p, n, 0, p - 0.027 * n, "left_link", "base_link")]


def test_secondary_task_is_off_without_moving_obstacle():
    """24/12: mục tiêu phụ luôn bật kéo robot khỏi đường khi ngón kẹp sát đế rồi tắt đột ngột -> giật mạnh ở nâng / hạ."""
    x = _finger_pair(Q_A)[0]
    assert x.is_self
    sec = kin.NullWeights(**{**kin.NULL_OFF, "joint_limit": 10.0, "manip": kin.MANIP_GAIN, "self_coll": 6.0})
    assert np.linalg.norm(0.05 * kin.null_gradient(Q_A, kin.fk_frames(Q_A), sec, [x])) > 0.02      # lực đẩy có thật
    P = Q_A + np.linspace(0, 1, 40)[:, None] * np.radians([0, -8, 2, -10, 1, 19, 0])
    out = []
    for s in (sec, None):
        tr = OnlineTracker(P, OnlineParams(v_path=0.2), secondary=s, static_fn=_finger_pair)
        Qc, _, _ = simulate(tr)
        out.append(Qc)
        a = np.degrees(np.diff(np.diff(np.vstack([P[:1], Qc]), axis=0), axis=0)) / 1e-4
        assert tr.state == "done" and tr.stats["dev_max"] < math.radians(0.3) and np.abs(a).max() < 40
    assert len(out[0]) == len(out[1]) and np.allclose(out[0], out[1])


def test_secondary_task_ramps_when_moving_obstacle_is_near():
    ob = DynObstacle("1", kin.fk_frames(Q_B)[4][:3, 3] + np.array([0.17, 0, 0]), np.full(3, 0.05), 0.0, np.zeros(3), 0.01, 0.0,
                     True, "moving")
    sec = kin.NullWeights(**{**kin.NULL_OFF, "joint_limit": 10.0, "manip": kin.MANIP_GAIN, "self_coll": 6.0})
    tr = OnlineTracker([Q_B, Q_B + 0.3], OnlineParams(v_path=0.2), secondary=sec,
                       dyn_fn=lambda q, t: sphere_proximities(kin.fk_frames(q), [ob], t, I4))
    w = []
    for k in range(80):
        tr.step(k * 0.01)
        w.append(tr.sec_w)
    assert max(w) > 0.5 and np.abs(np.diff(w)).max() <= 0.02 + 1e-9


def test_join_start_continues_from_last_command():
    from online_cbf import join_start
    qs = Q_A + np.linspace(0, 1, 30)[:, None] * 0.4
    cmd = Q_A + np.radians([0.03, -0.04, 0, 0.02, 0, 0, 1.9])
    q0, q2 = join_start(qs, Q_A, cmd)
    assert np.allclose(q0, cmd) and np.allclose(q2[0], cmd) and np.allclose(q2[-1], qs[-1])
    assert np.abs(np.diff(q2, axis=0) - np.diff(qs, axis=0)).max() < np.radians(0.1)
    q0, q2 = join_start(qs, Q_A, Q_A + np.radians(5.0))                        # robot đã bị dời: đi từ góc đọc về
    assert np.allclose(q0, Q_A) and np.allclose(q2, qs)
    assert np.allclose(join_start(qs, Q_A, None)[0], Q_A)


@pytest.mark.parametrize("j7", [-2.5, -0.6, 0.0, 1.5])
def test_preplanned_path_with_other_j7_starts_smoothly(j7):
    """24/12: đường nhấc lập trước với J7 lệch 0.6° -> robot xoay J7 trước rồi bật J2, J6 trong một nhịp (115 °/s²)."""
    from online_cbf import join_start
    t = np.linspace(0, 1, 80)[:, None]
    s = t ** 3 * (10 - 15 * t + 6 * t ** 2)                                    # min-jerk: các điểm đầu sát nhau
    plan = Q_A + np.radians([0.03, -0.02, 0.02, 0, 0.01, 0.02, j7]) + s * np.radians([0, -8, 0, -11, 0, 19, 0])
    qs = np.vstack([[Q_A], plan[1:]])
    q0, q2 = join_start(qs, Q_A, Q_A)
    tr = OnlineTracker(q2, OnlineParams(v_path=0.2), q0=q0)
    Qc, _, _ = simulate(tr)
    a = np.degrees(np.diff(np.diff(np.vstack([[q0], Qc]), axis=0), axis=0)) / 1e-4
    assert tr.state == "done" and np.abs(a).max() < 30 and np.allclose(Qc[-1], plan[-1], atol=1e-3)


def test_stop_ramp_is_independent_of_start_ramp():
    from online_cbf import path_speed
    a, b = OnlineParams(v_path=0.2), OnlineParams(v_path=0.2, ramp_stop_s=1.6)
    assert path_speed(0.3, 1.0, a) == path_speed(0.3, 1.0, b)                  # khởi hành như nhau
    assert path_speed(9.0, 0.09, a) > 0.99 and path_speed(9.0, 0.09, b) < 0.9  # hãm sớm hơn
    T = []
    for p in (a, b):
        tr = OnlineTracker(Q_A + np.linspace(0, 1, 40)[:, None] * np.radians([0, -8, 0, -11, 0, 19, 0]), p)
        Qc, _, _ = simulate(tr)
        assert tr.state == "done"
        T.append(len(Qc) * 0.01)
    assert 0.3 < T[1] - T[0] < 0.5


def _bridge_node(val):
    """Node giả có dịch vụ get_parameters của /robot_bridge; tham số không có thật trong bridge_node.py thì hỏng ngay."""
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot7dof_bridge")
    src = open(os.path.join(here, "bridge_node.py"), encoding="utf-8").read()

    def pv(name):
        assert f'dp("{name}"' in src, f"bridge không có tham số {name}"
        v = val.get(name)
        t = 0 if v is None else 1 if isinstance(v, bool) else 2 if isinstance(v, int) else 3
        return types.SimpleNamespace(type=t, bool_value=v if t == 1 else False, integer_value=v if t == 2 else 0, double_value=v if t == 3 else 0.0)
    cli = types.SimpleNamespace(wait_for_service=lambda **k: True, call_async=lambda rq: rq)
    return types.SimpleNamespace(create_client=lambda *a: cli, destroy_client=lambda c: None,
                                 wait=lambda rq, timeout: types.SimpleNamespace(values=[pv(n) for n in rq.names]))


@pytest.mark.parametrize("seam, ramp, want", [(False, 250, True), (False, 0, False), (True, 250, False)])
def test_online_exec_takes_limits_from_the_bridge(seam, ramp, want):
    """Chu kỳ, trần driver và cấu hình SSM chỉ khai báo ở bridge.yaml. Tới 25/12/2026 bộ điều khiển có bản sao riêng, và bản đó sai."""
    oe = pytest.importorskip("robot7dof_bridge.online_exec")
    me = types.SimpleNamespace(p=OnlineParams(), log=lambda _s: None, use_scale=False, scale_ramp_s=0.25, scale_stop_ms=100,
                               node=_bridge_node(dict(online_dt_ms=20, online_f1_vel_pct=65.0, online_f1_acc_dps2=60.0, scale_ramp_ms=ramp,
                                                      handoff_seamless_mode3=seam, scale_stop_ms=123, ssm_T_r=0.2, ssm_a_stop=0.4,
                                                      ssm_entering_is_human=False)))
    oe.OnlineExec._apply_bridge_params(me)
    assert (me.use_scale, me.scale_stop_ms, me.p.dt) == (want, 123, 0.02)
    assert me.p.cbf.qd_scale == pytest.approx(0.5)
    assert np.degrees(me.p.a_brake[0]) == pytest.approx(60.0) and np.degrees(me.p.a_max[0]) == pytest.approx(57.0)
    assert (me.p.ssm.T_r, me.p.ssm.a_stop, me.p.ssm.entering_is_human) == (0.2, 0.4, False)


def test_default_limits_match_the_driver():
    """Không đọc được bridge thì giá trị mặc định cũng không được vượt trần driver 120 °/s²."""
    p = OnlineParams()
    assert np.all(np.degrees(p.a_max) <= 120.0) and np.all(np.degrees(p.a_brake) <= 120.0 + 1e-9)


def _ob(oid="5", moving=True, stamp=0.0):
    return DynObstacle(oid, np.array([0.45, 0.25, 0.05]), np.array([0.06, 0.06, 0.1]), 0.0, np.array([0.1, 0, 0]) if moving else np.zeros(3),
                       0.0, stamp, moving, "moving" if moving else "static")


def test_store_keeps_obstacle_for_a_while_after_it_stops():
    """Vừa đứng lại: vẫn là vật cản động với vận tốc 0, chờ Planning Scene bỏ phần nới theo vận tốc. Vật chưa từng chuyển động: không giữ."""
    from robot7dof_bridge.dyn_obstacles import LINGER_S
    st = ObstacleStore(dynamic_only=True)
    st.update([_ob("5"), _ob("6", moving=False)], 10.0)
    assert [o.oid for o in st.snapshot()[0]] == ["5"]
    st.update([_ob("5", moving=False)], 10.0 + 0.5 * LINGER_S)
    assert [(o.oid, o.moving) for o in st.snapshot()[0]] == [("5", False)]
    st.update([_ob("5", moving=False)], 10.0 + 1.1 * LINGER_S)
    assert st.snapshot()[0] == []


@pytest.mark.parametrize("hz, age, want", [(30.0, 0.05, 0.183), (9.4, 0.10, 0.306)])
def test_reaction_time_follows_the_camera(hz, age, want):
    st = ObstacleStore()
    assert st.reaction_s() is None
    for i in range(200):
        st.update([_ob(stamp=i / hz - age)], i / hz)
    assert st.reaction_s() == pytest.approx(want, abs=0.005)


def test_lost_camera_never_speeds_the_robot_up():
    """Trước 25/12/2026: mất luồng > 0.5 s thì threat() = False, hệ số tốc độ trở về 1.0 đúng lúc không còn thấy gì."""
    oe = pytest.importorskip("robot7dof_bridge.online_exec")
    ex = object.__new__(oe.OnlineExec)
    ex.store, ex._T, t = ObstacleStore(stale_s=0.5, dynamic_only=True), np.eye(4), [0.1]
    ex.now = lambda: t[0]
    assert not ex.store.blind(0.1) and ex.slow_scale(None) == 1.0          # chưa từng có camera: chạy bình thường
    ob = _ob()
    ob.center[:] = kin.fk(Q_A)[:3, 3] + [0.0, 0.0, 0.10]
    ex.store.update([ob], 0.1)
    assert ex.threat([(0.0, Q_A)])
    t[0] = 5.0
    assert ex.store.blind(5.0) and ex.threat([(0.0, Q_A)]) and ex.slow_scale(None) == oe.SLOW_MIN


def test_camera_box_of_moving_obstacle_is_ignored_from_the_first_cycle(monkeypatch):
    """Trước 25/12/2026 danh sách bỏ qua lấy từ chu kỳ TRƯỚC: chu kỳ đầu mỗi phiên khối nới cam_obs_* bị tính là vật cản tĩnh."""
    oe = pytest.importorskip("robot7dof_bridge.online_exec")
    import contextlib
    ignored = []
    monkeypatch.setattr(oe, "dyn_proximities", lambda *a, **k: [])
    monkeypatch.setattr(oe, "SILENT_FAIL_S", 0.1)
    geom = types.SimpleNamespace(distances=lambda _q, _d, _s, ign: ignored.append(ign) or [])
    st = ObstacleStore(dynamic_only=True)
    st.update([_ob("5")], time.time())
    rt = types.SimpleNamespace(mir=types.SimpleNamespace(lock=contextlib.nullcontext(), geom=geom, _sync_fingers=lambda: None, lost=lambda: False), store=st, qlog=None,
                               qt=0.0, now=time.time, state=lambda: None, reset_state=lambda: None, publish=lambda *_a: None, idle=time.sleep)
    oe.control_loop(rt, [Q_A, Q_B], OnlineParams(), (), "thử", None, None, None, Q_A, np.eye(4), None, "cam_obs_")
    assert ignored and all("cam_obs_5" in ign for ign in ignored)


@pytest.mark.parametrize("j", [2, 3])
@pytest.mark.parametrize("v", [0.2, 0.4, 0.6])
def test_joint_brakes_smoothly_before_its_limit(j, v):
    """Lao tới giới hạn khớp: phải hãm trong khả năng của driver. Trước 25/12/2026 lệnh giật tới 2400 °/s² (robot ảo, ca charge: J3 2859)."""
    p = OnlineParams()
    q = np.zeros(7)
    q[3] = math.radians(-40)
    q[j] = kin.Q_MAX[j] - 0.25
    qd, v_ref, a = np.zeros(7), np.zeros(7), 0.0
    v_ref[j] = v
    for _ in range(300):
        new, _ = online_qp(q, qd, v_ref, [], [], p)
        q2 = np.clip(q + p.dt * new, kin.Q_MIN, kin.Q_MAX)
        a = max(a, float(np.max(np.abs((q2 - q) / p.dt - qd))) / p.dt)
        q, qd = q2, (q2 - q) / p.dt
    assert a <= p.a_max[j] * 1.001
    assert 0.0 <= kin.Q_MAX[j] - q[j] < math.radians(0.5)                # vẫn dùng được hết tầm khớp
