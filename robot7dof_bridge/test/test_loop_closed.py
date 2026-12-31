"""Vài ca của loop_suite chạy như kiểm thử: các lỗi tìm ra ngày 31/12/2026 (lượt 2). Mã a3879bf trượt lap_luc_qua và treo. Chạy cả bộ: test/loop_suite.py."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
for m in ("coal", "rclpy", "moveit_msgs", "cv2"):
    pytest.importorskip(m)


@pytest.fixture(scope="module")
def env():
    from robot7dof_bridge import far_move, geom, motion_exec, online_exec, online_worker, pick_place, pick_safety
    old, acm, path = [(m, m.time) for m in (far_move, geom, motion_exec, online_exec, online_worker, pick_place, pick_safety)], geom.ACM.__dict__["from_msg"], list(sys.path)
    import loop_sim
    yield loop_sim.setup()
    for m, t in old:
        m.time = t
    geom.ACM.from_msg, sys.path[:] = acm, path


@pytest.mark.parametrize("group, k", [
    ("lap_luc_qua", 1),          # vật đi ngang lúc robot đang lập đường: trước chỉ né khi đang chạy, đứng yên thì bị đâm
    ("dong_tinh", 3),            # lao tới từ xa: né tại chỗ, không được thôi né khi vật còn đang tới (lỗi của bản sửa đầu)
    ("treo", 0),                 # MoveIt treo 5.7 s: đứng chờ rồi lập lại, trước làm hỏng cả chu trình
    ("treo", 9),                 # hộp đặt lên đường lúc MoveIt đang treo: đứng lại sau 0.3 s, trước đi mù thêm 1 s và chạm hộp
])
def test_case(env, group, k):
    import loop_sim
    import loop_suite
    mk = loop_suite.Maker(env[0], env[2], 1000 + loop_suite.GROUPS.index(group))
    for _ in range(k + 1):
        c = mk.case(group)
    r = loop_sim.run(env, c, seed=100 + k)
    assert not loop_suite.judge(c, r)
