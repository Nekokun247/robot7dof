"""Lõi C++ (robot7dof_geom_cpp) phải cho CÙNG kết quả với bản Python của geom.SceneGeom (chuẩn đã kiểm chéo với
scene_tools / MoveIt bằng geom_xcheck): robot + khung camera theo URDF, vật cản (hộp, trụ, mesh), vật đang cầm,
400 tư thế ngẫu nhiên. Chạy khi đã build gói robot7dof_geom_cpp."""
import math
import os
import sys

import numpy as np
import pytest

geom = pytest.importorskip("robot7dof_bridge.geom")
pytest.importorskip("robot7dof_geom_cpp")
pytest.importorskip("xacro")
sys.path.insert(0, os.path.dirname(__file__))
from robot7dof_bridge import kin  # noqa: E402
from robot7dof_bridge.dyn_obstacles import DynObstacle, dyn_proximities  # noqa: E402

DESC = os.path.join(os.path.dirname(__file__), "..", "..", "robot7dof_description")


def _robot():
    import xacro

    def res(u):
        pre = "package://robot7dof_description/"
        return os.path.join(DESC, u[len(pre):]) if u.startswith(pre) else geom.resolve(u)
    try:                                          # robot + khung camera (mesh lồi từng chi tiết), như robot.launch.py
        xml = xacro.process_file(os.path.join(DESC, "..", "robot7dof_moveit_config", "config", "robot7dof.urdf.xacro"),
                                 mappings={"sim_mode": "mock", "camera_frame": "true"}).toxml()
    except Exception:                             # noqa: BLE001 - không có ament index: chỉ robot
        xml = xacro.process_file(os.path.join(DESC, "urdf", "robot.urdf.xacro")).toxml()
    rm = geom.RobotModel(xml, [f"joint{i}" for i in range(1, 8)], resolver=res)
    rm.use_dh(kin.fk_frames, "base_link")
    return rm


def _scene():
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
    from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
    sc = PlanningScene()

    def prim(oid, kind, dims, xyz, qz=0.0):
        o = CollisionObject()
        o.id, o.header.frame_id = oid, "world"
        p = SolidPrimitive()
        p.type, p.dimensions = kind, list(dims)
        ps = Pose()
        ps.position.x, ps.position.y, ps.position.z = xyz
        ps.orientation.z, ps.orientation.w = math.sin(qz / 2), math.cos(qz / 2)
        o.primitives, o.primitive_poses = [p], [ps]
        return o
    sc.world.collision_objects += [prim("wall", 1, (0.22, 0.04, 0.18), (0.45, 0.26, 0.09), 0.3),
                                   prim("pole", 3, (0.25, 0.03), (0.55, 0.10, 0.125)),
                                   prim("ball", 2, (0.04,), (0.30, 0.45, 0.20)),
                                   prim("cone", 4, (0.10, 0.04), (0.25, 0.10, 0.05))]
    m = CollisionObject()                         # mesh tứ diện (không phải hình cơ bản)
    m.id, m.header.frame_id = "tet", "world"
    msh = Mesh()
    msh.vertices = [Point(x=0.0, y=0.0, z=0.0), Point(x=0.08, y=0.0, z=0.0), Point(x=0.0, y=0.08, z=0.0),
                    Point(x=0.0, y=0.0, z=0.08)]
    msh.triangles = [MeshTriangle(vertex_indices=v) for v in ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))]
    ps = Pose()
    ps.position.x, ps.position.y, ps.position.z, ps.orientation.w = 0.40, -0.05, 0.15, 1.0
    m.meshes, m.mesh_poses = [msh], [ps]
    sc.world.collision_objects.append(m)
    a = AttachedCollisionObject()                 # khối đang cầm trên tool_link
    a.link_name = "tool_link"
    a.object = prim("cube", 1, (0.03, 0.03, 0.05), (0.0, 0.0, 0.03))
    a.object.header.frame_id = "tool_link"
    a.touch_links = ["left_link", "right_link"]
    sc.robot_state.attached_collision_objects.append(a)
    return sc


@pytest.fixture(scope="module")
def pair():
    rm = _robot()
    py_, cc = geom.SceneGeom(rm), geom.SceneGeom(rm)
    if cc.core is None:
        pytest.skip("lõi C++ không dựng được")
    py_.core = None
    sc = _scene()
    py_.load_scene(sc)
    cc.load_scene(sc)
    rng = np.random.default_rng(42)
    lo, hi = np.maximum(rm.lo, -3.0), np.minimum(rm.hi, 3.0)
    qs = [rng.uniform(lo, hi) for _ in range(400)]
    return py_, cc, qs


def _key(r):
    return (r[1], r[4])


def test_distances_match(pair):
    py_, cc, qs = pair
    n = 0
    for q in qs:
        a = sorted(py_.distances(q, 0.08, True, ()), key=_key)
        b = sorted(cc.distances(q, 0.08, True, ()), key=_key)
        assert [_key(x) for x in a] == [_key(x) for x in b]
        for x, y in zip(a, b):
            assert abs(x[0] - y[0]) < 1e-9 and x[2:4] == y[2:4] and x[5] == y[5]
            for k in (6, 7, 8):
                assert np.allclose(x[k], y[k], atol=1e-9)
        n += len(a)
    assert n > 100                                   # có nhiều cặp trong ngưỡng: bài kiểm có nghĩa


def test_ignore_and_unlimited_match(pair):
    py_, cc, qs = pair
    for q in qs[:60]:
        for ign in ((), ("wall",), ("cube",), ("link6:pole",)):
            a = sorted(py_.distances(q, None, True, ign), key=_key)
            b = sorted(cc.distances(q, None, True, ign), key=_key)
            assert [_key(x) for x in a] == [_key(x) for x in b]
            assert np.allclose([x[0] for x in a], [x[0] for x in b], atol=1e-9)


def test_valid_clear_check_match(pair):
    py_, cc, qs = pair
    n_bad = 0
    for q in qs:
        v = py_.valid(q)
        assert v == cc.valid(q)
        n_bad += not v
        for dw, ds in ((0.01, 0.005), (0.03, 0.02)):
            assert py_.clear_of(q, dw, ds) == cc.clear_of(q, dw, ds)
    assert n_bad > 20                                # có cả tư thế va chạm
    a = py_.check(qs[:150], stop_at_first=False, compute_distance=True)
    b = cc.check(qs[:150], stop_at_first=False, compute_distance=True)
    assert a.valid == b.valid and a.first_invalid == b.first_invalid and a.contact == b.contact
    assert np.allclose(a.min_distance, b.min_distance, atol=1e-9)
    assert np.allclose(a.min_self_distance, b.min_self_distance, atol=1e-9)
    for x, y, dx in zip(a.min_pair, b.min_pair, a.min_distance):
        assert x == y or not math.isfinite(dx)
    c = cc.check(qs[:150], stop_at_first=True)
    assert c.first_invalid == a.first_invalid and len(c.valid) == a.first_invalid + 1


def test_dynamic_box_distances_match(pair):
    py_, cc, qs = pair
    Tb = np.eye(4)
    for i, q in enumerate(qs[:150]):
        c = np.array([0.3 + 0.002 * i, -0.1 + 0.003 * i, 0.15])
        ob = DynObstacle("7", c, np.array([0.06, 0.05, 0.15]), 0.4, np.array([0.1, -0.05, 0.0]), 0.02, 0.02, True,
                         "moving")
        a = dyn_proximities(py_, q, [ob], 0.1, Tb, max_distance=0.2)
        core, py_.core = py_.core, None
        b = dyn_proximities(cc, q, [ob], 0.1, Tb, max_distance=0.2)
        py_.core = core
        assert [x.body for x in a] == [x.body for x in b]
        for x, y in zip(a, b):
            assert abs(x.d - y.d) < 1e-9 and np.allclose(x.p, y.p, atol=1e-9) and np.allclose(x.n, y.n, atol=1e-9)


def test_scene_reload_frees_old_geometry(pair):
    """Vật cản camera đổi kích thước liên tục: nạp lại cảnh nhiều lần không làm số hình trong lõi C++ tăng mãi."""
    _, cc, qs = pair
    sc = _scene()
    n0 = None
    for k in range(30):
        sc.world.collision_objects[0].primitives[0].dimensions[0] = 0.20 + 0.001 * k
        cc.load_scene(sc)
        cc.distances(qs[k], 0.05)
        n0 = n0 or cc.core.n_geoms()
        assert cc.core.n_geoms() == n0
