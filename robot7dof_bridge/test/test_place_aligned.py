"""Vật thả xuống luôn có cạnh song song với hướng chỗ thả (yaw 0: trục X của vật // trục X world)."""
import math

import numpy as np
import pytest

pytest.importorskip("moveit_msgs")

from robot7dof_bridge.grasp_candidates import GraspCandidates  # noqa: E402
from robot7dof_bridge.move_pose import rpy_to_mat  # noqa: E402


class G(GraspCandidates):
    floor_z_mm = 0.0
    round = False
    p = {"approach": 80.0}

    def base_xy_mm(self):
        return 70.0, 250.0

    def near_obstacles(self, *_a, **_k):
        return {"cot": (np.array([215.0, 25.0, 50.0]), 20.0, np.array([20.0, 20.0, 100.0]))}


def err(deg, step):
    return abs((deg + step / 2) % step - step / 2)


def placed(g, size, yaw, tilt, pyaw, place_rpy=None):
    c = np.array([420.0, 300.0, size[2] / 2])
    R = rpy_to_mat(math.pi, 0, math.radians(yaw)) @ rpy_to_mat(0, math.radians(tilt), 0)
    out, _ = g.place_candidates(R, np.array([0, 0, 20.0]), c, size, yaw, (175, 25, pyaw), place_rpy, world={})
    for x in out:
        Ro = x[4] @ rpy_to_mat(0, 0, math.radians(yaw))
        yield math.degrees(math.atan2(Ro[1, 0], Ro[0, 0]))


@pytest.mark.parametrize("yaw", [-77.0, -36.0, 0.0, 12.5, 44.0, 90.0])
@pytest.mark.parametrize("tilt", [0.0, 15.0])
@pytest.mark.parametrize("pyaw", [0.0, 30.0])
@pytest.mark.parametrize("size,n,step", [((28, 28, 92), 4, 90.0), ((92, 28, 28), 2, 180.0)])
def test_sides_parallel(yaw, tilt, pyaw, size, n, step):
    got = list(placed(G(), size, yaw, tilt, pyaw))
    assert len(got) == n
    assert max(err(a - pyaw, step) for a in got) < 1e-6


@pytest.mark.parametrize("yaw", [-36.0, 12.5])
def test_place_rpy_also_parallel(yaw):
    got = list(placed(G(), (28, 28, 92), yaw, 0.0, 0.0, place_rpy=[180.0, 0.0]))
    assert len(got) == 4 and max(err(a, 90.0) for a in got) < 1e-6


def test_round_object_keeps_free_yaw():
    g = G()
    g.round = True
    assert len(list(placed(g, (28, 28, 92), 10.0, 0.0, 0.0))) > 8
