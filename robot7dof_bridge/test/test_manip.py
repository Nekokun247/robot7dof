"""Tránh điểm kỳ dị: khả năng thao tác chuẩn hoá theo home, mục tiêu phụ null-space, xếp hạng nghiệm."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from robot7dof_bridge import kin  # noqa: E402

Q_NEAR = np.radians([0, 30, 0, -60, 0, -110, 0])     # w ≈ 13 % so với home (gần kỳ dị cổ tay + khuỷu)
ONLY_MANIP = dict(kin.NULL_OFF, manip=1.0)


def test_manip_rel_home_is_one():
    assert abs(kin.manip_rel(np.zeros(7)) - 1.0) < 1e-9
    assert kin.manip_rel(Q_NEAR) < kin.MANIP_MIN_REL


def test_null_manip_off_in_normal_workspace():
    # w ở home = 100 % > ngưỡng bật 50 %: mục tiêu phụ không tác động -> hành vi cũ giữ nguyên
    q = np.zeros(7)
    g = kin.null_gradient(q, kin.fk_frames(q), kin.NullWeights(**ONLY_MANIP))
    assert np.allclose(g, 0.0)


def test_null_manip_raises_w_without_moving_tool():
    q = Q_NEAR.copy()
    F = kin.fk_frames(q)
    g = kin.null_gradient(q, F, kin.NullWeights(**ONLY_MANIP))
    assert np.linalg.norm(g) > 0
    J = kin.jacobian(F)
    gn = g - np.linalg.pinv(J) @ (J @ g)               # chiếu vào null-space như trong cbf_step
    q1 = q + 0.02 * gn / np.linalg.norm(gn)
    assert kin.manip_rel(q1) > kin.manip_rel(q)
    dp = np.linalg.norm(kin.fk(q1)[:3, 3] - kin.fk(q)[:3, 3])
    assert dp < 1e-3                                    # bước nhỏ trong null-space: đầu tay gần như đứng yên


def test_manip_gradient_matches_numeric():
    w = kin.NullWeights(**ONLY_MANIP)

    def H(q):
        return -w.manip / (2 * w.manip_on ** 2) * max(0.0, w.manip_on - kin.manip_rel(q)) ** 2
    q = Q_NEAR.copy()
    g = kin.null_gradient(q, kin.fk_frames(q), w)
    gn = np.array([(H(q + 1e-6 * e) - H(q - 1e-6 * e)) / 2e-6 for e in np.eye(7)])
    assert np.allclose(g, gn, atol=1e-3 * max(1.0, np.abs(gn).max()))


def test_score_puts_near_singular_last():
    t_good, _, info_good = kin.solution_score(np.zeros(7), np.zeros(7))
    t_bad, _, info_bad = kin.solution_score(Q_NEAR, np.zeros(7))
    assert t_good == 0 and t_bad == 1
    assert info_bad["manip_rel"] < kin.MANIP_MIN_REL
