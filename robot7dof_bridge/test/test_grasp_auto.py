"""--grasp auto: cánh tay đòn trọng tâm, danh sách hướng gắp trên + hông, chia lượt chấm điểm, đổi kiểu khi một kiểu hỏng.

Chạy: python3 -m pytest -q test/test_grasp_auto.py   (không cần MoveIt; cần thư viện ROS 2 để nạp pick_place)
"""
import math
import types

import numpy as np
import pytest

from robot7dof_bridge import kin

pick_place = None
C, SIZE = np.array([470.0, 400.0, 46.0]), (28.0, 28.0, 92.0)
TOP = np.diag([1.0, -1.0, -1.0])
SIDE = np.column_stack([[0, 0, -1.0], [0, 1.0, 0], [1.0, 0, 0]])          # tiến theo +x, trục đóng ngón = y


@pytest.fixture(autouse=True, scope="module")
def _load():
    """Nạp pick_place (rclpy, MoveIt, OMPL) lúc chạy, để thu thập bài thử nhẹ và máy không có ROS chỉ bỏ qua file này."""
    global pick_place
    pick_place = pytest.importorskip("robot7dof_bridge.pick_place")


def rpy_to_mat(*a):
    from robot7dof_bridge.move_pose import rpy_to_mat as f
    return f(*a)


def test_lever_top_only_dynamic():
    """Gắp từ trên, sâu 25: trọng tâm thẳng dưới ngón, trọng lực không xoay vật; chỉ còn phần hãm gấp 0.15·33.5."""
    assert kin.grasp_lever_mm(TOP, C + [0, 0, 21.0], C, SIZE, 0.0) == pytest.approx(0.15 * 33.5, abs=1e-6)


def test_lever_side():
    tip = C + [11.0, 0, 0]                                                # vượt mặt gần 25 mm: giữa đoạn kẹp cách tâm 1.5 mm
    assert kin.grasp_lever_mm(SIDE, tip, C, SIZE, 0.0) == pytest.approx(1.5 * 1.15, abs=1e-6)
    high = kin.grasp_lever_mm(SIDE, tip + [0, 0, 34.0], C, SIZE, 0.0)
    assert high == pytest.approx(1.5 + 0.15 * math.hypot(1.5, 34.0), abs=1e-6)
    short = kin.grasp_lever_mm(SIDE, C + [-9.0, 0, 0], C, SIZE, 0.0)      # chỉ ngậm 5 mm: trọng lực xoay vật
    assert short > 10 and kin.com_penalty(short) > kin.com_penalty(high)


def test_lever_same_when_world_rotates():
    a = 0.7
    Rz = rpy_to_mat(0, 0, a)
    l0 = kin.grasp_lever_mm(SIDE, C + [5.0, 0, 20.0], C, SIZE, 0.0)
    assert kin.grasp_lever_mm(Rz @ SIDE, C + Rz @ [5.0, 0, 20.0], C, SIZE, math.degrees(a)) == pytest.approx(l0, abs=1e-6)


def make_pp(**pick):
    pp = object.__new__(pick_place.PickPlace)
    pp.p = {**pick_place.DEF_PICK, **pick}
    pp.round, pp.line, pp.max_plan_fail, pp.excl = False, "cbf", 3, ()
    pp._base_xy_cache = (70.0, 250.0)
    return pp


def test_auto_candidates_mix_and_faces():
    pp = make_pp()
    cands, desc = pp.auto_candidates(C, SIZE, 20.0, 50.0)
    kinds = [pick_place.grasp_kind(c[1]) for c in cands]
    assert kinds[:4] == ["top", "side", "top", "side"] and kinds.count("top") == 36 and kinds.count("side") > 10
    axes = [rpy_to_mat(0, 0, math.radians(20))[:, i] for i in range(3)]
    side = [c for c in cands if pick_place.grasp_kind(c[1]) == "side"]
    assert max(kin.grasp_misalignment_deg(c[1], axes) for c in side) < 1e-3          # má ngón luôn áp phẳng mặt hộp
    assert side[0][3][2] == pytest.approx(46.0)                                       # kẹp ngang trọng tâm trước


def test_face_almost_square_to_base_is_kept():
    """Hộp ở (440, 330), yaw 0: mặt nhìn theo +y lệch 77.8° so với hướng đế -> vật, là mặt duy nhất gắp được dưới kệ (G01)."""
    cands, _ = make_pp().auto_candidates(np.array([440.0, 330.0, 46.0]), SIZE, 0.0, 50.0)
    dirs = {tuple(np.round(c[1][:2, 2] / np.linalg.norm(c[1][:2, 2])).astype(int)) for c in cands if pick_place.grasp_kind(c[1]) == "side"}
    assert dirs == {(1, 0), (0, 1)}


def test_wide_box_has_no_grasp_from_blocked_faces():
    cands, _ = make_pp().auto_candidates(C, (28.0, 70.0, 92.0), 0.0, 50.0)
    assert cands and all(c[4] <= 42.0 for c in cands)


class FakeMP:
    """solve_ik: chỉ các hướng allow(R) có nghiệm; mọi nghiệm điểm bằng nhau."""

    def __init__(self, allow):
        self.allow, self.asked = allow, []
        self.cbf_params = types.SimpleNamespace(d_safe=0.01)

    def solve_ik(self, _f, _p, R, **_k):
        k = pick_place.grasp_kind(R)
        self.asked.append(k)
        return [np.zeros(7)] if self.allow(R) else []

    def rank_solutions(self, sols, **_k):
        return [(sols[0], 0, 0.1, dict(margin_deg=30.0, shape_rad=0.1, self_mm=50.0, obst_mm=60.0))]

    def dist_fn(self, _e):
        return lambda _q: []

    def line_own(self, *_a, **_k):
        return types.SimpleNamespace(ok=True, fraction=1.0, reason="", qs=[np.zeros(7)] * 3, min_margin_deg=30.0,
                                     min_manip=kin.W_HOME, info={"d_min": 0.05})

    def path_risk(self, *_a, **_k):
        return 0.05, False, ""

    def robust_valid(self, *_a, **_k):
        return True, ""


def ref(place_ok=None, auto=True):
    return pick_place.GraspRef(((1, 0, 0), (0, 1, 0), (0, 0, 1)), tuple(C), SIZE, 0.0, auto=auto, place_ok=place_ok)


def options(pp, cnt, grasp):
    cands, _ = pp.auto_candidates(C, SIZE, 0.0, 50.0)
    return pp.access_options(cands, "vật", [0, 0, 80], cnt, excl=(), grasp=grasp)


def test_unreachable_kind_does_not_eat_the_budget():
    pp = make_pp()
    pp.mp = FakeMP(lambda R: pick_place.grasp_kind(R) == "side")
    first = next(options(pp, pick_place.new_count(), ref()))
    assert pick_place.grasp_kind(first[2]) == "side"
    n_top = len([c for c in ref().split_flat(pp.top_candidates(C, SIZE, 0.0)[0])[0]])      # chỉ các hướng kẹp phẳng vào vòng đầu
    assert pp.mp.asked.count("top") == min(pick_place.EVAL_CAP, n_top) and pp.mp.asked.count("side") == pick_place.EVAL_FIRST


def test_direction_missed_by_quick_ik_gets_a_second_chance():
    """IK gieo ngẫu nhiên có thể trượt ở vòng nhanh: hướng đó phải được xét lại."""
    pp, first = make_pp(), {}
    pp.mp = FakeMP(lambda R: first.setdefault(tuple(np.round(R, 3).ravel()), 0) or first.update({tuple(np.round(R, 3).ravel()): 1}))
    assert next(options(pp, pick_place.new_count(), ref()), None) is not None


def test_planning_failures_switch_kind():
    """Lập đường xa hỏng 3 lần ở một kiểu: sang kiểu kia, tối đa 3 lần nữa rồi thôi."""
    pp = make_pp()
    pp.mp, cnt, seen = FakeMP(lambda _R: True), pick_place.new_count(), []
    for opt in options(pp, cnt, ref()):
        k = pick_place.grasp_kind(opt[2])
        seen.append(k)
        cnt.by_kind[k] = cnt.by_kind.get(k, 0) + 1
    assert seen.count("top") == 3 and seen.count("side") == 3


def test_grasp_that_cannot_place_is_last():
    pp = make_pp()
    pp.mp = FakeMP(lambda _R: True)
    ok = lambda R, _tip: pick_place.grasp_kind(R) == "top"  # noqa: E731
    first = next(options(pp, pick_place.new_count(), ref(place_ok=ok)))
    assert pick_place.grasp_kind(first[2]) == "top"


def test_single_kind_keeps_old_behaviour():
    pp = make_pp()
    pp.mp, cnt = FakeMP(lambda _R: True), pick_place.new_count()
    cands, _ = pp.top_candidates(C, SIZE, 0.0)
    n = 0
    for _ in pp.access_options(cands, "vật", [0, 0, 80], cnt, excl=(), grasp=ref(auto=False)):
        n += 1
        cnt.by_kind[""] = n
    assert n == 3 and len(pp.mp.asked) == pick_place.EVAL_FIRST


def test_cli_rejects_unknown_grasp():
    a = pick_place.build_parser().parse_args(["--grasp", "auto"])
    assert a.grasp == "auto"
    with pytest.raises(SystemExit):
        pick_place.build_parser().parse_args(["--grasp", "duoi"])


def test_flat_grasps_come_before_skewed_ones():
    """S02 trên robot 25/12: chọn nghiêng 30° quanh x tool, trục đóng ngón lệch mặt vật 30° dù còn hướng kẹp phẳng."""
    pp = make_pp(max_tilt=30)
    cands, _ = pp.top_candidates(C, SIZE, 30.0)
    axes = tuple(rpy_to_mat(0, 0, math.radians(30.0)).T)
    ref = pick_place.GraspRef(axes, tuple(C), SIZE, 30.0)
    flat, skew = ref.split_flat(cands)
    assert len(flat) + len(skew) == len(cands) and flat and skew
    assert all("quanh x tool" not in c[0] and ref.skew_deg(c[1]) < 1e-3 for c in flat)
    assert all("quanh x tool" in c[0] and ref.skew_deg(c[1]) > 14 for c in skew)
    order = []

    def sols(cs, excl, grasp=None):
        order.append([c[0] for c in cs])
        return iter(())
    pp._cand_sols, pp.mp = sols, types.SimpleNamespace(dist_fn=lambda e: None)
    assert list(pp.access_options(cands, "vật", None, pick_place.new_count(), excl=(), grasp=ref)) == []
    assert order == [[c[0] for c in flat], [c[0] for c in skew]]


def test_skew_of_upright_cylinder_is_tilt_of_closing_axis():
    ref = pick_place.GraspRef(None, tuple(C), (28.0, 28.0, 92.0), 0.0)
    assert ref.skew_deg(TOP) == pytest.approx(0) and ref.skew_deg(TOP @ rpy_to_mat(0, 0.5, 0)) == pytest.approx(0)
    assert ref.skew_deg(TOP @ rpy_to_mat(math.radians(30), 0, 0)) == pytest.approx(30)
