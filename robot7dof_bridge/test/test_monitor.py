"""Kiểm thử phần không cần move_group của tầng giám sát vật cản bán tĩnh và các sửa lỗi giai đoạn 5 (09/12/2026).
Chạy: python3 -m pytest -q test/test_monitor.py   (cần môi trường ROS 2 đã source vì import move_pose / moveit_msgs)."""
import math
import types

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")

from robot7dof_bridge import cbf_qp as c
from robot7dof_bridge import kin as k
from robot7dof_bridge.path_monitor import PathProgress, monitor_base, path_invalid
from robot7dof_bridge.pick_place import PickPlace
from robot7dof_bridge.scene import make_object

Q_HOME = np.radians([0, 30, 0, -60, 0, -30, 0])


def _path(n=11):
    return np.linspace(np.zeros(7), np.full(7, 0.5), n)


# ---------------------------------------------------------------- phần đường còn lại
def test_remaining_path_starts_at_current_and_skips_passed_points():
    qs = _path()
    w = PathProgress(qs)
    q_now = qs[4] + 0.01
    assert w.update(q_now, dt=0.4) == 4 and w.fraction == pytest.approx(0.4)
    rem = w.remaining(q_now)
    assert np.allclose(rem[0], q_now)                    # bắt đầu từ tư thế đang đứng
    assert np.allclose(rem[1:], qs[5:])                  # rồi các điểm chưa đi


def test_progress_never_goes_back_when_path_returns_near_start():
    """Đường đi ra rồi quay lại gần điểm đầu: không được nhảy về đầu, cũng không được nhảy tắt sang đoạn cuối khi mới xuất phát."""
    out = np.linspace(np.zeros(7), np.full(7, 1.0), 101)
    qs = np.vstack([out, out[-2::-1] + [0.002, 0, 0, 0, 0, 0, 0]])
    w = PathProgress(qs)
    assert w.update(qs[2], 0.03) == 2                    # điểm 198 cũng gần, nhưng robot không thể đã ở đó
    for i in range(3, 200, 2):
        assert 0 <= i - w.update(qs[i], 0.03) <= 2       # được chậm hơn robot chút ít (kiểm dư), không được vượt trước


def test_progress_follows_robot_not_the_clock():
    """Quỹ đạo phát chậm hoặc bị kéo dài. Trước 25/12/2026 mốc thời gian chạy trước robot: bỏ qua tới 50° đường ngay trước mặt."""
    qs = _path(101)
    w = PathProgress(qs)
    for _ in range(100):                                 # 10 s trôi qua mà robot chỉ đứng ở điểm 20
        w.update(qs[20], 0.1)
    assert 19 <= w.k <= 20 and len(w.remaining(qs[20])) >= 81


def test_progress_tolerates_noisy_j7_and_reports_the_end():
    qs = _path()
    w = PathProgress(qs)
    noise = np.array([0, 0, 0, 0, 0, 0, math.radians(1.0)])
    assert w.update(qs[-1] + noise, 5.0) == len(qs) - 1
    assert w.remaining(qs[-1]).shape == (1, 7)


# ---------------------------------------------------------------- quyết định dừng
def test_monitor_base_takes_smallest_known():
    assert monitor_base(0.010, None, 0.030) == pytest.approx(0.010)
    assert monitor_base(0.010, 0.006, None) == pytest.approx(0.006)      # đường đã được phép sát hơn d_s
    assert monitor_base(0.010, None, None) == pytest.approx(0.010)


@pytest.mark.parametrize("coll,d,base,bad", [
    (True, None, 0.010, True),            # va chạm phía trước: dừng
    (False, None, 0.010, False),          # không cặp nào gần (> 60 mm)
    (False, 0.0095, 0.010, False),        # trong dung sai 1 mm: không dừng oan
    (False, 0.0085, 0.010, True),         # sát hơn ngưỡng quá 1 mm: dừng
    (False, 0.004, 0.005, False),         # đường vốn được phép 5 mm
])
def test_path_invalid(coll, d, base, bad):
    assert path_invalid(coll, d, base) is bad


# ---------------------------------------------------------------- ngưỡng tới đích của track_line (lỗi S09)
def _goal(q, dp, rv=None):
    rv = np.zeros(3) if rv is None else rv
    T = k.fk(q)
    G = np.eye(4)
    G[:3, :3] = k.rot_exp(rv) @ T[:3, :3]
    G[:3, 3] = T[:3, 3] + dp
    return G


def test_track_line_accepts_small_steady_state_error():
    """Sai số xác lập dưới ngưỡng chấp nhận (0.5 mm / 0.3°) phải coi là tới đích. Trước 09/12/2026 ngưỡng duy nhất là
    0.2 mm / 0.1° nên sai số hướng ≈ 0.10° bị báo 'không hội tụ' và tư thế tool thẳng đứng bị loại oan."""
    q = Q_HOME
    Tg = _goal(q, np.array([0.03, 0.04, -0.03]), np.array([0.0, 0.0, 0.3]))
    r = c.track_line(q, Tg, None, "cbf", tol_p=1e-9, tol_o=1e-9)          # ngưỡng chặt không thể đạt
    assert r.ok, r.reason
    assert r.final_err[0] < 0.5 and r.final_err[1] < 0.3
    r2 = c.track_line(q, Tg, None, "cbf", tol_p=1e-9, tol_o=1e-9, accept_p=1e-9, accept_o=1e-9)
    assert not r2.ok and "không hội tụ" in r2.reason


# ---------------------------------------------------------------- hướng thả thẳng hàng vật cản (S09)
def _pp_with(objects, excl=()):
    world = {o.id: o for o in objects}
    return types.SimpleNamespace(sc=types.SimpleNamespace(world_objects=lambda: world), excl=excl)


def test_near_obstacles_finds_slot_walls_only():
    objs = [make_object("slot_l", "box", [120, 30, 110], [320, -95, 55]),
            make_object("slot_r", "box", [120, 30, 110], [320, -225, 55]),
            make_object("far", "box", [40, 40, 40], [100, 200, 20]),
            make_object("cube", "box", [30, 30, 50], [320, -160, 25])]
    near = PickPlace.near_obstacles(_pp_with(objs, excl=("cube",)), 320, -160, 60.0)
    assert set(near) == {"slot_l", "slot_r"}
    _, oyaw, osz = near["slot_l"]
    assert oyaw == pytest.approx(0.0, abs=1e-6) and osz == pytest.approx((120, 30, 110))


def test_near_obstacles_cylinder_axis_points_to_center():
    objs = [make_object("pole", "cylinder", [200, 15], [360, -160, 100])]
    near = PickPlace.near_obstacles(_pp_with(objs), 320, -160, 60.0)
    assert near["pole"][1] == pytest.approx(0.0, abs=1e-6)               # phương từ chỗ thả tới tâm trụ: +x


def test_polish_gradient_moves_link_away_in_null_space():
    """Nắn tư thế dư: gradient vật cản chiếu vào null-space làm khâu xa vật cản hơn mà tool đứng yên."""
    q = np.radians([10, 40, 0, -70, 0, 40, 0])
    T0 = k.fk(q)
    F = k.fk_frames(q)
    p4 = F[4][:3, 3]                                   # một điểm trên khâu 4 (khuỷu)
    obst = p4 + np.array([0.0, 0.02, 0.0])             # vật cản cách 20 mm theo +y

    def dist_fn(qq):
        Fq = k.fk_frames(qq)
        p = Fq[4][:3, 3]
        d = float(np.linalg.norm(p - obst))
        n = (p - obst) / d
        return [k.Proximity(d=d, k=4, p=p, n=n, body="link4", other="wall")]

    w = k.NullWeights(obstacle=15.0, d_infl=0.05, posture=0.0, joint_limit=0.0, self_coll=0.0)
    q1 = k.self_motion(q, w, dist_fn, steps=100)
    assert dist_fn(q1)[0].d > dist_fn(q)[0].d + 1e-3
    e = k.pose_error(T0, k.fk(q1))
    assert np.linalg.norm(e[:3]) < 2e-4 and math.degrees(np.linalg.norm(e[3:])) < 0.1
