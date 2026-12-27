"""Vật cản động tới lúc kẹp đang ôm quanh vật gắp: chỉ được rút dọc đường vừa đi, ra khỏi vật rồi mới né ngang."""
import math

import numpy as np
import pytest

from robot7dof_bridge import kin
from robot7dof_bridge.dyn_obstacles import DynObstacle, predicted_boxes
from robot7dof_bridge.online_cbf import OnlineParams, OnlineTracker, Rail

KEEP = 0.040


def vertical(q0=(0.5, 0.75, -0.25, -0.45, 0.05, -0.45, 0.3), rise=0.10, n=60):
    """Đường khớp đi lên thẳng rise (m), giữ hướng tay."""
    Q, q = [np.array(q0, float)], np.array(q0, float)
    for _ in range(n):
        J = kin.jacobian(kin.fk_frames(q))
        q = q + np.linalg.pinv(J) @ np.r_[0, 0, rise / n, 0, 0, 0]
        Q.append(q.copy())
    return np.array(Q)


def run(path, away, start, side, t_max=4.0, v=0.1, gap=0.25):
    p = OnlineParams()
    tcp = kin.fk(path[0 if away > 0 else -1])[:3, 3]
    ob = DynObstacle("9", np.array([tcp[0], tcp[1] - side * gap, 0.1]), np.array([0.06, 0.06, 0.2]), 0.0,
                     np.array([0.0, side * v, 0.0]), 0.01, 0.0, True, "moving")
    tr = OnlineTracker(path[start:], p, q0=path[start], boxes_fn=lambda ts: predicted_boxes([ob], ts, np.eye(4)), rail=Rail(path, away, KEEP))
    T = []
    for k in range(int(t_max / p.dt)):
        q, _ = tr.step(k * p.dt)
        T.append(kin.fk(q)[:3, 3] - tcp)
    return tr, 1000 * np.array(T)


@pytest.mark.parametrize("side", [1, -1])
def test_lowering_goes_back_up_the_same_line(side):
    down = vertical()[::-1]
    tr, T = run(down, -1, 50, side)                       # còn cách đầu thấp 17 mm
    low = T[:, 2] < 1000 * KEEP - 2
    assert tr.stats["n_rail"] > 0 and T[:, 2].max() > 1000 * KEEP
    assert T[:, 2].min() > -1.0 and np.hypot(T[low, 0], T[low, 1]).max() < 3.0


def test_lifting_continues_upwards_without_sideways_motion():
    tr, T = run(vertical(), 1, 0, 1)
    low = T[:, 2] < 1000 * KEEP - 2
    assert tr.stats["n_rail"] > 0 and T[:, 2].max() > 1000 * KEEP and np.hypot(T[low, 0], T[low, 1]).max() < 3.0


def test_no_obstacle_means_no_retreat():
    down = vertical()[::-1]
    tr = OnlineTracker(down, OnlineParams(), q0=down[0], boxes_fn=lambda ts: [], rail=Rail(down, -1, KEEP))
    for k in range(600):
        q, _ = tr.step(0.01 * k)
        if tr.state == "done":
            break
    assert tr.state == "done" and "n_rail" not in tr.stats and np.allclose(q, down[-1], atol=math.radians(0.4))


def test_rail_is_left_when_the_arm_is_elsewhere():
    up = vertical()
    r = Rail(up, 1, KEEP)
    x, d, h = r.locate(up[30])
    assert np.allclose(x, up[30]) and abs(h - 0.05) < 2e-3 and abs(np.linalg.norm(d) - 1) < 1e-9
    assert r.locate(up[30] + np.radians([6, 0, 0, 0, 0, 0, 0])) is None
