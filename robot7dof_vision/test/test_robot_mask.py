"""Kiểm thử bộ lọc/tách thân robot 7-DOF (robot_mask.py) + tích hợp ObstacleDetector. Không cần ROS."""
import os
import struct
import sys
import time

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))

from test_obstacles import D, K, add_box, board_depth, frames  # noqa: E402
from robot7dof_vision.geometry import make_T  # noqa: E402
from robot7dof_vision.obstacles import ObstacleDetector, background_from_frames  # noqa: E402
from robot7dof_vision.robot_mask import (  # noqa: E402
    DEFAULT_ROBOT7DOF_LINKS,
    LinkGeometry,
    RobotMasker,
    _build_mesh_geometry,
    load_stl_vertices,
    parse_urdf_geometries,
)


def _box_triangles(cx, cy, cz, sx, sy, sz):
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    v = [
        (cx - hx, cy - hy, cz - hz), (cx + hx, cy - hy, cz - hz),
        (cx + hx, cy + hy, cz - hz), (cx - hx, cy + hy, cz - hz),
        (cx - hx, cy - hy, cz + hz), (cx + hx, cy - hy, cz + hz),
        (cx + hx, cy + hy, cz + hz), (cx - hx, cy + hy, cz + hz),
    ]
    tris = [
        (0, 1, 2), (0, 2, 3), (4, 6, 5), (4, 7, 6),
        (0, 5, 1), (0, 4, 5), (2, 7, 3), (2, 6, 7),
        (0, 3, 7), (0, 7, 4), (1, 6, 2), (1, 5, 6),
    ]
    return [(v[a], v[b], v[c]) for a, b, c in tris]


def _write_binary_stl_tris(path, tri_list):
    with open(path, "wb") as f:
        f.write(b"solid test_binary".ljust(80, b"\x00"))
        f.write(struct.pack("<I", len(tri_list)))
        for p0, p1, p2 in tri_list:
            f.write(struct.pack("<12fH", 0.0, 0.0, 0.0, *p0, *p1, *p2, 0))


def _write_binary_stl_box(path, sx, sy, sz):
    _write_binary_stl_tris(path, _box_triangles(0.0, 0.0, 0.0, sx, sy, sz))


def _write_ascii_stl_tri(path):
    txt = (
        "solid tri\n"
        "  facet normal 0 0 1\n"
        "    outer loop\n"
        "      vertex 0.0 0.0 0.0\n"
        "      vertex 0.1 0.0 0.0\n"
        "      vertex 0.0 0.1 0.0\n"
        "    endloop\n"
        "  endfacet\n"
        "endsolid tri\n"
    )
    with open(path, "w", encoding="utf-8") as f:
        f.write(txt)


def test_stl_binary_and_ascii_loaders(tmp_path):
    p_bin = tmp_path / "box.STL"
    _write_binary_stl_box(p_bin, 0.10, 0.06, 0.08)
    vb = load_stl_vertices(str(p_bin))
    assert vb.shape == (36, 3)
    assert np.allclose(vb.max(0) - vb.min(0), [0.10, 0.06, 0.08], atol=1e-5)

    p_asc = tmp_path / "tri.stl"
    _write_ascii_stl_tri(p_asc)
    va = load_stl_vertices(str(p_asc))
    assert va.shape == (3, 3) and abs(va[:, 0].max() - 0.1) < 1e-6


def test_urdf_parser_skips_base_link_and_loads_meshes(tmp_path):
    p_mesh = tmp_path / "link3.STL"
    _write_binary_stl_box(p_mesh, 0.08, 0.08, 0.16)
    urdf = f"""
    <robot name="robot7dof">
      <link name="base_link">
        <collision><geometry><box size="0.6 0.5 0.02"/></geometry></collision>
      </link>
      <link name="link3">
        <collision>
          <origin xyz="0 0 -0.05" rpy="0 0 0"/>
          <geometry><mesh filename="file://{p_mesh}"/></geometry>
        </collision>
      </link>
      <link name="tool_link">
        <collision><geometry><cylinder radius="0.03" length="0.08"/></geometry></collision>
      </link>
    </robot>
    """
    geoms = parse_urdf_geometries(urdf, pad_m=0.015)
    names = [g.link_name for g in geoms]
    assert "base_link" not in names
    assert names == ["link3", "tool_link"]
    g3 = geoms[0]
    span = g3.padded_verts.max(0) - g3.padded_verts.min(0)
    assert np.all(span > np.array([0.105, 0.105, 0.185]))


def test_robot_mask_removes_arm_keeps_obstacle_and_hand_above(tmp_path):
    """Thân robot bị loại sạch; vật cản bên cạnh vẫn giữ nguyên; vật lạ phía trên tay robot vẫn phát hiện được."""
    rng = np.random.default_rng(11)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)

    scene = add_box(z0, x, y, -60, 0, 140, 60, 200, 0)
    scene = np.minimum(scene, add_box(z0, x, y, 120, 30, 90, 50, 60, 15))
    d16 = frames(scene, 1, rng)[0]

    p_arm = tmp_path / "arm.STL"
    _write_binary_stl_box(p_arm, 0.14, 0.06, 0.08)
    urdf = f"""
    <robot name="r">
      <link name="link3">
        <collision><geometry><mesh filename="file://{p_arm}"/></geometry></collision>
      </link>
    </robot>
    """
    rm = RobotMasker.from_urdf(urdf, K, D, pad_m=0.012, dilate_px=4, front_clear=True,
                               z_front_margin_m=0.04, trail_frames=0)
    T_cam_link = {"link3": make_T(t=[-0.06, 0.0, 0.55])}
    det = ObstacleDetector(bg)

    assert len(det.detect(d16)) == 2

    ex, polys = rm.mask(d16.shape, T_cam_link, depth16=d16)
    assert ex is not None and len(polys) == 1
    obs = det.detect(d16, ex)
    assert len(obs) == 1, [o.size_mm for o in obs]
    assert abs(obs[0].size_mm[0] - 90) < 6 and abs(obs[0].size_mm[2] - 60) < 4

    scene_hand = np.minimum(scene, add_box(z0, x, y, -60, 0, 80, 50, 400, 0))
    d_hand = frames(scene_hand, 1, rng)[0]
    ex2, _ = rm.mask(d_hand.shape, T_cam_link, depth16=d_hand)
    obs2 = det.detect(d_hand, ex2)
    assert len(obs2) == 2, f"vật phía trên tay robot phải vẫn được phát hiện, thấy: {[o.size_mm for o in obs2]}"


def test_concave_l_link_preserves_inner_workspace_obstacle(tmp_path):
    """Khâu chữ L (giống link5): không nuốt vật cản đặt ngay trong góc lõm nằm bên trong bao lồi khuỷu tay."""
    rng = np.random.default_rng(17)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)

    tris_l = _box_triangles(0.0, -0.065, 0.0, 0.16, 0.03, 0.04) + _box_triangles(0.065, 0.0, 0.0, 0.03, 0.16, 0.04)
    p_l = tmp_path / "link5_l.STL"
    _write_binary_stl_tris(p_l, tris_l)
    g_l = _build_mesh_geometry("link5", load_stl_vertices(str(p_l)), pad_m=0.012)

    scene = np.minimum(
        add_box(z0, x, y, 0, -65, 160, 30, 160, 0),
        add_box(z0, x, y, 65, 0, 30, 160, 160, 0),
    )
    scene = np.minimum(scene, add_box(z0, x, y, 0, 0, 45, 45, 50, 0))
    d16 = frames(scene, 1, rng)[0]

    rm = RobotMasker(K, D, [g_l], pad_m=0.012, dilate_px=4, front_clear=True, trail_frames=0)
    ex, _ = rm.mask(d16.shape, {"link5": make_T(t=[0.0, 0.0, 0.55])}, depth16=d16)
    obs = ObstacleDetector(bg).detect(d16, ex)
    assert len(obs) == 1, f"vật cản trong góc lõm khâu L phải còn nguyên, thấy: {[o.size_mm for o in obs]}"
    assert abs(obs[0].size_mm[0] - 45) < 6 and abs(obs[0].size_mm[2] - 50) < 4


def test_velocity_lead_covers_lagged_moving_arm_and_clears_stale_trail(tmp_path):
    """Tiên đoán vận tốc (lead_s) che kín cạnh dẫn khi TF trễ 50 ms; đổi dilate_px lập tức xả sạch trail cũ."""
    rng = np.random.default_rng(23)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)

    p_arm = tmp_path / "arm.STL"
    _write_binary_stl_box(p_arm, 0.08, 0.06, 0.06)
    g_arm = _build_mesh_geometry("link5", load_stl_vertices(str(p_arm)), pad_m=0.006)
    rm = RobotMasker(K, D, [g_arm], pad_m=0.006, dilate_px=2, front_clear=True,
                     trail_frames=1, lead_s=0.06, max_lead_m=0.04)

    # Giả lập khâu chạy +0.40 m/s theo trục X; ở t=0.10 s, vật thật đã tới x=+20 mm trong khi TF mới ở x=0 mm
    d_dummy = np.full((720, 1280), 700, dtype=np.uint16)
    rm.mask(d_dummy.shape, {"link5": make_T(t=[-0.04, 0.0, 0.55])}, depth16=d_dummy, stamp=0.00)

    scene_real = add_box(z0, x, y, 20, 0, 80, 60, 160, 0)
    d_real = frames(scene_real, 1, rng)[0]
    ex, polys = rm.mask(d_real.shape, {"link5": make_T(t=[0.00, 0.0, 0.55])}, depth16=d_real, stamp=0.10)
    assert ex is not None and len(polys) == 1
    assert ObstacleDetector(bg).detect(d_real, ex) == []

    # Sau khi dừng đủ (trail_frames + 1) khung, mặt nạ tĩnh phải thu gọn sạch phần tiên đoán cạnh dẫn
    m_still1, _ = rm.mask(d_dummy.shape, {"link5": make_T(t=[0.00, 0.0, 0.55])}, depth16=d_dummy, stamp=0.18)
    m_still2, _ = rm.mask(d_dummy.shape, {"link5": make_T(t=[0.00, 0.0, 0.55])}, depth16=d_dummy, stamp=0.26)
    assert int(m_still2.sum()) < int(m_still1.sum())

    # Giảm dilate_px nóng -> phải xả sạch _trail cũ ngay trong khung tiếp theo
    rm.dilate_px = 10
    m_wide, _ = rm.mask(d_dummy.shape, {"link5": make_T(t=[0.00, 0.0, 0.55])}, depth16=d_dummy, stamp=0.34)
    rm.dilate_px = 0
    m_tight, _ = rm.mask(d_dummy.shape, {"link5": make_T(t=[0.00, 0.0, 0.55])}, depth16=d_dummy, stamp=0.42)
    assert int(m_tight.sum()) < int(m_wide.sum())


def test_trail_and_speed_budget(tmp_path):
    """Vết trượt trail_frames=2 giữ vùng vừa quét và toàn bộ 10 khâu HD chạy < 5 ms (kể cả có tiên đoán vận tốc)."""
    p_box = tmp_path / "link.STL"
    _write_binary_stl_box(p_box, 0.09, 0.09, 0.14)
    raw = load_stl_vertices(str(p_box))
    geoms = [_build_mesh_geometry(name, raw, pad_m=0.012) for name in DEFAULT_ROBOT7DOF_LINKS]
    rm = RobotMasker(K, D, geoms, pad_m=0.012, dilate_px=4, front_clear=True, trail_frames=2, lead_s=0.04)
    rm.set_pad(0.010)

    d16 = np.full((720, 1280), 700, dtype=np.uint16)
    tfs0 = {name: make_T(t=[-0.15 + 0.03 * i, 0.0, 0.45 + 0.01 * i]) for i, name in enumerate(DEFAULT_ROBOT7DOF_LINKS)}
    m0, _ = rm.mask(d16.shape, tfs0, depth16=d16, stamp=0.0)
    tfs1 = {name: make_T(t=[-0.10 + 0.03 * i, 0.0, 0.45 + 0.01 * i]) for i, name in enumerate(DEFAULT_ROBOT7DOF_LINKS)}
    m1, _ = rm.mask(d16.shape, tfs1, depth16=d16, stamp=0.08)
    assert m1 is not None and m1[m0].all()

    t0 = time.perf_counter()
    for step in range(20):
        dx = 0.004 * (step - 10)
        tfs_m = {
            name: make_T(t=[-0.10 + dx + 0.03 * i, 0.0, 0.45 + 0.01 * i])
            for i, name in enumerate(DEFAULT_ROBOT7DOF_LINKS)
        }
        rm.mask(d16.shape, tfs_m, depth16=d16, stamp=1.0 + 0.08 * step)
    ms_move = (time.perf_counter() - t0) / 20.0 * 1000.0
    assert ms_move < 5.0, f"chiếu 10 khâu HD khi di chuyển mất {ms_move:.2f} ms (> 5 ms)"

    legacy_geoms = [LinkGeometry(name, raw, raw) for name in DEFAULT_ROBOT7DOF_LINKS[:2]]
    rm_leg = RobotMasker(K, D, legacy_geoms, pad_m=0.012, dilate_px=4, trail_frames=0)
    ml, pl = rm_leg.mask(d16.shape, tfs0, depth16=d16)
    assert ml is not None and len(pl) >= 1


def test_real_robot7dof_description_stls_if_present():
    """Nếu máy có sẵn gói robot7dof_description thì xác nhận nạp đủ 10 STL collision và tốc độ thực < 5 ms."""
    rm = RobotMasker.from_package(K, D, package="robot7dof_description", pad_m=0.012, dilate_px=4, lead_s=0.04)
    if not rm.geometries:
        pytest.skip("không tìm thấy gói robot7dof_description trên môi trường kiểm thử")
    assert len(rm.link_names) == 10, rm.link_names
    d16 = np.full((720, 1280), 700, dtype=np.uint16)
    t0 = time.perf_counter()
    for step in range(15):
        dx = 0.004 * (step - 7)
        tfs = {
            name: make_T(t=[-0.12 + dx + 0.025 * i, 0.0, 0.45 + 0.01 * i])
            for i, name in enumerate(rm.link_names)
        }
        rm.mask(d16.shape, tfs, depth16=d16, stamp=0.08 * step)
    ms_real = (time.perf_counter() - t0) / 15.0 * 1000.0
    assert ms_real < 5.0, f"chiếu 10 STL thật HD khi di chuyển mất {ms_real:.2f} ms (> 5 ms)"