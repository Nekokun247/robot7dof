"""IK tại vật gắp khi camera dựng khối cam_obs_* là bóng của chính vật: ngón kẹp được nằm trong khối đó, nhưng khối cao (tay người) vẫn chặn."""
import types

import numpy as np
import pytest

pick_place = pytest.importorskip("robot7dof_bridge.pick_place")
from robot7dof_bridge.move_pose import MovePose  # noqa: E402
from robot7dof_bridge.scene import make_object  # noqa: E402

SIZE, C = (28.0, 28.0, 92.0), np.array([446.0, 52.0, 46.0])


def pp_with(**boxes):
    pp = pick_place.PickPlace.__new__(pick_place.PickPlace)
    pp._ghost_anchor = (C, SIZE, 0.0)
    pp.sc = types.SimpleNamespace(world_objects=lambda: {k: make_object(k, "box", [48, 48, h], [C[0], C[1], h / 2]) for k, h in boxes.items()})
    return pp


def test_only_low_boxes_are_ghosts_for_ik():
    pp = pp_with(cam_obs_1=97, cam_obs_2=150, cam_obs_3=117)
    excl = ("cube", "cam_obs_1", "cam_obs_2", "cam_obs_3", "cam_obs_9")
    assert pp.low_ghosts(excl) == ("cam_obs_1", "cam_obs_3")
    pp._ghost_anchor = None
    assert pp.low_ghosts(excl) == ()


def fake_mp(raw, blocked_by):
    """solve_ik thật, dịch vụ giả: có xét va chạm thì không ra nghiệm nào."""
    mp = types.SimpleNamespace(calls=[])
    real = MovePose.solve_ik

    def solve_ik(frame, p, R, **kw):
        mp.calls.append(kw.get("avoid_collisions", True))
        return list(raw) if kw.get("avoid_collisions") is False else []
    mp.solve_ik = solve_ik
    mp.need = lambda *_a: None
    mp.ik = types.SimpleNamespace(call_async=lambda _r: None)
    mp.wait = lambda _f: types.SimpleNamespace(error_code=types.SimpleNamespace(val=-31))
    mp.with_arm = lambda _q: __import__("moveit_msgs.msg", fromlist=["x"]).RobotState()
    mp.arm_q = lambda: np.zeros(7)
    mp.check_states = lambda qs, ign, stop_at_first=True: types.SimpleNamespace(valid=[blocked_by[i] in ("", *ign) for i in range(len(qs))])
    return lambda ghosts: (real(mp, "world", np.zeros(3), np.eye(3), tries=2, all_solutions=True, ghosts=ghosts), mp.calls)


def test_second_pass_filters_everything_but_the_ghost():
    raw = [np.full(7, 0.1), np.full(7, 0.2), np.full(7, 0.3)]
    run = fake_mp(raw, ["cam_obs_1", "wall", ""])
    sols, calls = run(("cam_obs_1",))
    assert [q[0] for q in sols] == [0.1, 0.3] and calls == [False]


def test_no_ghost_no_second_pass():
    sols, calls = fake_mp([np.zeros(7)], [""])(())
    assert sols == [] and calls == []


def test_gripper_bypasses_planner_only_for_the_objects_own_ghost():
    """MoveIt từ chối đóng kẹp khi khối camera của chính vật còn đè lên hai ngón; khối cao (tay người) thì vẫn phải qua MoveIt."""
    sent = []
    for h, want in ((97, "direct"), (150, "moveit")):
        pp = pp_with(cam_obs_1=h)
        pp.check = lambda code, what: sent.append(code)
        pp.mp = types.SimpleNamespace(go_joints=lambda *_a, **_k: "moveit", joint_values=lambda: {"right_joint": 0.025},
                                      execute=lambda g, T: ("direct", g.trajectory.joint_trajectory, T))
        pp.gripper(10.0)
        r = sent.pop()
        assert (r if isinstance(r, str) else r[0]) == want
        if want == "direct":
            x = [p.positions[0] for p in r[1].points]
            assert r[1].joint_names == ["right_joint"] and x[0] == 0.025 and abs(x[-1] - 0.010) < 1e-9 and x == sorted(x, reverse=True)
            assert max(abs(p.velocities[0]) for p in r[1].points) <= 0.0201 and r[2] >= 0.6
    pp = pp_with(cam_obs_1=97)
    pp._ghost_anchor = None
    pp.check = lambda code, what: sent.append(code)
    pp.mp = types.SimpleNamespace(go_joints=lambda *_a, **_k: "moveit")
    pp.gripper(25.0)
    assert sent == ["moveit"]
