"""Kiểm thử geom.py (khoảng cách / va chạm trong tiến trình) không cần ROS đang chạy.
Cần thư viện coal và gói robot7dof_description đã build (xacro tìm được $(find ...)); thiếu thì bỏ qua.
So khớp với dịch vụ scene_tools trên cảnh thật: test/geom_xcheck.py (cần robot.launch.py)."""
import math
import os

import numpy as np
import pytest

geom = pytest.importorskip("robot7dof_bridge.geom")
if not geom.HAVE_COAL:
    pytest.skip("chưa cài coal", allow_module_level=True)
from robot7dof_bridge import kin  # noqa: E402

ARM = [f"joint{i}" for i in range(1, 8)]
HERE = os.path.dirname(os.path.abspath(__file__))
DESC = os.path.normpath(os.path.join(HERE, "..", "..", "robot7dof_description"))


def _resolver(uri):
    pre = "package://robot7dof_description/"
    return os.path.join(DESC, uri[len(pre):]) if uri.startswith(pre) else geom.resolve(uri)


@pytest.fixture(scope="module")
def robot():
    xacro = pytest.importorskip("xacro")
    try:
        doc = xacro.process_file(os.path.join(DESC, "urdf", "robot.urdf.xacro"))
    except Exception as e:                                       # noqa: BLE001
        pytest.skip(f"không xử lý được xacro ({e})")
    return geom.RobotModel(doc.toxml(), ARM, resolver=_resolver)


@pytest.fixture(scope="module")
def srdf_acm():
    p = os.path.normpath(os.path.join(HERE, "..", "..", "robot7dof_moveit_config", "config", "robot7dof.srdf"))
    if not os.path.isfile(p):
        pytest.skip("không thấy SRDF")
    return geom.ACM.from_srdf(open(p, encoding="utf-8").read())


def _scene(robot, acm):
    sg = geom.SceneGeom(robot)
    sg.acm = acm
    return sg


def _box(oid, size, xyz):
    return geom.Body(geom.coal.Box(*size), geom.T_of(np.eye(3), xyz), oid, oid, "world")


def test_fk_matches_dh_table(robot):
    """URDF (geom) và bảng DH (kin) phải cho cùng tư thế tool_link so với base_link."""
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.uniform(kin.Q_MIN, kin.Q_MAX)
        X = robot.link_poses(q)
        T = np.linalg.inv(X["base_link"]) @ X["tool_link"]
        Td = kin.fk(q)
        assert np.allclose(T[:3, 3], Td[:3, 3], atol=1e-4)
        assert np.allclose(T[:3, :3], Td[:3, :3], atol=1e-4)


def test_chain_and_limits(robot):
    assert robot.chain["base_link"] == 0 and robot.chain["link0"] == 0
    assert robot.chain["link1"] == 1 and robot.chain["tool_link"] == 7 and robot.chain["right_link"] == 7
    assert np.allclose(robot.lo, kin.Q_MIN, atol=1e-6) and np.allclose(robot.hi, kin.Q_MAX, atol=1e-6)


def test_collision_meshes_are_convex(robot):
    """Mesh va chạm đã giản lược thành khối lồi -> dùng thẳng bao lồi (GJK nhanh)."""
    for b in robot.bodies:
        assert b.shape is b.hull, b.name


def test_acm_pair_entry_before_default():
    acm = geom.ACM({("a", "b"): False}, {})
    assert acm.allowed("a", "b") is False and acm.allowed("b", "a") is False
    assert acm.allowed("a", "c") is None
    acm2 = acm.with_ignore(["a"])                    # "id": bỏ mọi cặp dính tới id
    assert acm2.allowed("a", "b") is True and acm.allowed("a", "b") is False     # bản gốc không đổi
    acm3 = acm.with_ignore(["c:d"])                  # "a:b": chỉ bỏ đúng cặp
    assert acm3.allowed("d", "c") is True and acm3.allowed("c", "x") is None
    both = geom.ACM({}, {"x": True, "y": False})     # cả hai có mục mặc định: chỉ cho phép khi cả hai cho phép
    assert both.allowed("x", "y") is False
    # như MoveIt: <disable_default_collisions cam_frame> + <enable_collisions cam_frame link6>
    fr = geom.ACM({("cam_frame", "link6"): False}, {"cam_frame": True})
    assert fr.allowed("cam_frame", "link6") is False          # mục cặp trước mục mặc định
    assert fr.allowed("cam_frame", "wall") is True            # khung đứng yên – vật cản: bỏ
    assert fr.with_ignore(["link6"]).allowed("cam_frame", "link6") is True   # ignore "id" bỏ hẳn


def test_srdf_camera_frame_vs_scene_objects(robot, srdf_acm):
    """Vật cản chồng lên chân khung camera không làm mọi tư thế thành va chạm; khâu chuyển động và vật đang cầm vẫn
    kiểm với khung."""
    acm = srdf_acm
    assert acm.allowed("cam_frame", "wall") is True
    for lk in ("link6", "left_link", "right_link", "tool_link"):
        assert acm.allowed("cam_frame", lk) is False
    assert acm.allowed("cam_frame", "base_link") is True
    sg = geom.SceneGeom(robot)
    sg.acm = acm
    fr = geom.Body.__new__(geom.Body)
    fr.name, fr.owner, fr.kind = "cam_frame", "cam_frame", "link"
    cube = geom.Body.__new__(geom.Body)
    cube.name, cube.owner, cube.kind = "cube", "tool_link", "attached"
    assert not sg._allowed(acm, cube, fr)                     # vật đang cầm vẫn kiểm với khung
    assert sg._allowed(acm.with_ignore(["cube"]), cube, fr)


def test_distance_to_box(robot):
    sg = geom.SceneGeom(robot)
    q = np.zeros(7)
    X = robot.link_poses(q)
    p_tool = X["tool_link"][:3, 3]
    sg.world = [_box("blk", (0.02, 0.02, 0.02), p_tool + [0.0, 0.0, -0.20])]   # dưới tool 20 cm
    out = sg.distances(q, max_distance=1.0, include_self=False)
    near = [o for o in out if o[4] == "blk"]
    assert near, "phải thấy vật cản"
    d, body, link, k, other, ko, p, po, n = min(near, key=lambda o: o[0])
    assert 0.0 < d < 0.2
    assert ko == -1 and 1 <= k <= 7
    assert math.isclose(np.linalg.norm(p - po), d, abs_tol=1e-6)
    assert np.allclose(n, (p - po) / d, atol=1e-6)               # pháp tuyến từ vật cản sang thân robot
    # ngưỡng: không trả cặp xa hơn max_distance
    assert all(o[0] < d + 1e-9 for o in sg.distances(q, max_distance=d + 1e-9, include_self=False))


def test_check_limits_and_collision(robot, srdf_acm):
    sg = _scene(robot, srdf_acm)
    q = np.zeros(7)
    r = sg.check([q])
    assert r.valid == [True] and r.first_invalid == -1
    bad = q.copy()
    bad[1] = kin.Q_MAX[1] + 0.1
    assert sg.check([bad]).contact[0] == "vượt giới hạn khớp"
    X = robot.link_poses(q)
    sg.world = [_box("blk", (0.05, 0.05, 0.05), X["link4"][:3, 3])]       # hộp đặt đè lên khâu 4
    sg.version += 1
    r = sg.check([q, q], stop_at_first=False, compute_distance=True)
    assert r.valid == [False, False] and "blk" in r.contact[0]
    assert r.min_distance[0] <= 0.0


def test_ignore_skips_object(robot, srdf_acm):
    sg = _scene(robot, srdf_acm)
    q = np.zeros(7)
    X = robot.link_poses(q)
    sg.world = [_box("cube", (0.05, 0.05, 0.05), X["link4"][:3, 3])]
    assert not sg.check([q]).valid[0]
    assert sg.check([q], ignore=("cube",)).valid[0]
    assert not any(o[4] == "cube" for o in sg.distances(q, 1.0, True, ignore=("cube",)))
