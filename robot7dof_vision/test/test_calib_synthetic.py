"""Kiểm thử offline: dựng ảnh camera ảo nhìn bảng in, biết trước tư thế, rồi kiểm tra
phát hiện marker + PnP + ghép world + kiểm tra độ sâu cho ra đúng tư thế đó.
Chạy: python3 -m pytest -q test/   (không cần ROS)
"""
import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robot7dof_vision.aruco_compat import MarkerDetector  # noqa: E402
from robot7dof_vision.board import PAGES_MM, BoardSpec, render_board  # noqa: E402
from robot7dof_vision.geometry import (R_to_quat, R_to_rpy_deg, angle_between_R_deg, inv_T,  # noqa: E402
                                       make_T, mean_pose, quat_to_R, rpy_deg_to_R, rot_x, rot_y,
                                       rot_z, transform_points)
from robot7dof_vision.vision_core import (deproject, depth_at, estimate_board_pose,  # noqa: E402
                                          estimate_marker_center)

DPI = 300
K = np.array([[910.0, 0, 642.0], [0, 908.0, 358.0], [0, 0, 1]])
D0 = np.zeros(5)
W, H = 1280, 720


@pytest.fixture(scope="module")
def paper():
    spec = BoardSpec()
    img = np.array(render_board(spec, DPI))
    return spec, img


def paper_to_board(spec):
    """Ma trận 3x3: pixel giấy (cột, hàng) -> tọa độ board (m), z = 0."""
    k = DPI / 25.4
    pw, ph = PAGES_MM[spec.page]
    gw = (spec.cols - 1) * spec.pitch + spec.marker_mm
    gh = (spec.rows - 1) * spec.pitch + spec.marker_mm
    left, top = (pw - gw) / 2, (ph - gh) / 2
    s = 1.0 / k / 1000.0
    return np.array([[s, 0, -left / 1000.0], [0, -s, (top + gh) / 1000.0], [0, 0, 1]])


def camera_pose(spec, height=0.70, tilt=(4.0, -3.0, 7.0), shift=(0.02, -0.015)):
    """T_board_opt: camera cao `height` trên tâm bảng, nhìn xuống, nghiêng nhẹ."""
    c = spec.center_mm() / 1000.0
    R0 = np.diag([1.0, -1.0, -1.0])               # z quang học hướng xuống mặt bảng
    R = R0 @ rot_x(math.radians(tilt[0])) @ rot_y(math.radians(tilt[1])) @ rot_z(math.radians(tilt[2]))
    t = np.array([c[0] + shift[0], c[1] + shift[1], height])
    return make_T(R, t)


def render_view(spec, paper_img, T_opt_board, noise=2.0, seed=0):
    Hb = K @ np.column_stack([T_opt_board[:3, 0], T_opt_board[:3, 1], T_opt_board[:3, 3]])
    Hp = Hb @ paper_to_board(spec)
    scale = math.sqrt(abs(np.linalg.det(Hp[:2, :2]))) if Hp[2, 2] else 1
    src = cv2.GaussianBlur(paper_img, (0, 0), sigmaX=max(0.5, 0.5 / max(scale, 1e-3) / 1.0))
    img = cv2.warpPerspective(src, Hp / Hp[2, 2], (W, H), flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=180)
    rng = np.random.default_rng(seed)
    img = np.clip(img.astype(float) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img


def plane_depth(T_opt_board):
    n = T_opt_board[:3, 2]
    c = float(n @ T_opt_board[:3, 3])
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1)
    return (c / (d @ n)).astype(np.float32)


def test_geometry_roundtrips():
    rng = np.random.default_rng(1)
    for _ in range(50):
        rpy = rng.uniform([-170, -80, -170], [170, 80, 170])
        R = rpy_deg_to_R(*rpy)
        assert np.allclose(R_to_rpy_deg(R), rpy, atol=1e-6)
        assert np.allclose(quat_to_R(R_to_quat(R)), R, atol=1e-9)
        T = make_T(R, rng.normal(size=3))
        assert np.allclose(T @ inv_T(T), np.eye(4), atol=1e-12)
    Ts = [make_T(rpy_deg_to_R(0.01 * i, -0.02 * i, 0.03), [0.001 * i, 0, 0]) for i in range(-3, 4)]
    Tm, st, sr = mean_pose(Ts)
    assert np.allclose(Tm[:3, 3], [0, 0, 0], atol=1e-9)
    assert angle_between_R_deg(Tm[:3, :3], rpy_deg_to_R(0, 0, 0.03)) < 1e-3


@pytest.mark.parametrize("tilt,shift,height", [
    ((0.0, 0.0, 0.0), (0.0, 0.0), 0.70),
    ((4.0, -3.0, 7.0), (0.02, -0.015), 0.70),
    ((-6.0, 5.0, -95.0), (-0.03, 0.02), 0.62),     # camera xoay 95°, thấp hơn
])
def test_board_pose_recovered(paper, tilt, shift, height):
    spec, img = paper
    T_bo = camera_pose(spec, height, tilt, shift)
    T_ob = inv_T(T_bo)
    view = render_view(spec, img, T_ob)
    det = MarkerDetector(spec.dictionary).detect(view)
    assert set(spec.ids) <= set(det), f"chỉ thấy {sorted(det)}"
    res = estimate_board_pose(det, spec, K, D0)
    assert res is not None
    dt = np.linalg.norm(res["T"][:3, 3] - T_ob[:3, 3]) * 1000
    dr = angle_between_R_deg(res["T"][:3, :3], T_ob[:3, :3])
    assert res["rms"] < 0.5, res["rms"]
    assert dt < 1.0, f"lệch vị trí {dt:.3f} mm"
    assert dr < 0.1, f"lệch góc {dr:.4f}°"


def test_world_chain_and_depth(paper):
    """Ghép world: T_world_opt = T_world_board · inv(T_opt_board); kiểm tra độ sâu − PnP ≈ 0."""
    spec, img = paper
    T_bo = camera_pose(spec)
    T_ob = inv_T(T_bo)
    T_wb = make_T(rpy_deg_to_R(0, 0, 0.0), [0.180, 0.130, 0.0])
    T_wo_true = T_wb @ T_bo
    view = render_view(spec, img, T_ob, seed=3)
    det = MarkerDetector(spec.dictionary).detect(view)
    res = estimate_board_pose(det, spec, K, D0)
    T_wo = T_wb @ inv_T(res["T"])
    assert np.linalg.norm(T_wo[:3, 3] - T_wo_true[:3, 3]) * 1000 < 1.0
    # một điểm trên bàn (world) được camera "thấy" đúng chỗ
    p_w = np.array([0.40, 0.30, 0.0])
    p_o = transform_points(inv_T(T_wo_true), p_w)[0]
    u, v = K[0, 0] * p_o[0] / p_o[2] + K[0, 2], K[1, 1] * p_o[1] / p_o[2] + K[1, 2]
    dm = plane_depth(T_ob)
    p_back = transform_points(T_wo, deproject(u, v, depth_at(dm, u, v), K, D0))[0]
    assert np.linalg.norm(p_back - p_w) * 1000 < 1.5
    # kiểm tra độ sâu tại tâm marker như camera_calib làm
    diffs = []
    for i in res["ids"]:
        c_px = det[i].mean(axis=0)
        z_pred = transform_points(res["T"], spec.corners_mm(i).mean(axis=0) / 1000)[0, 2]
        diffs.append(depth_at(dm, *c_px, win=3) - z_pred)
    assert abs(np.mean(diffs)) * 1000 < 0.5


def test_single_marker_center(paper):
    spec, img = paper
    T_ob = inv_T(camera_pose(spec))
    view = render_view(spec, img, T_ob, seed=5)
    det = MarkerDetector(spec.dictionary).detect(view)
    for i in (0, 5, 11):
        c_true = transform_points(T_ob, spec.corners_mm(i).mean(axis=0) / 1000)[0]
        c, rms = estimate_marker_center(det[i], spec.marker_mm / 1000, K, D0)
        assert np.linalg.norm(c[:2] - c_true[:2]) * 1000 < 1.0
        assert abs(c[2] - c_true[2]) * 1000 < 6.0     # một marker đơn: z kém chính xác hơn
        assert rms < 0.5


def test_partial_occlusion(paper):
    """Robot che mất một phần bảng: vẫn đủ marker thì vẫn đúng."""
    spec, img = paper
    T_ob = inv_T(camera_pose(spec))
    view = render_view(spec, img, T_ob, seed=7)
    view[:, : W // 2 - 60] = 90                     # che nửa trái ảnh
    det = MarkerDetector(spec.dictionary).detect(view)
    res = estimate_board_pose(det, spec, K, D0, min_markers=4)
    assert res is not None and res["n"] < 12
    assert np.linalg.norm(res["T"][:3, 3] - T_ob[:3, 3]) * 1000 < 2.0


def test_ray_plane_marker_centre(paper):
    """Tâm marker qua giao đường chéo + tia ∩ mặt bảng khớp tâm thật dưới 0.5 mm."""
    from robot7dof_vision.vision_core import quad_center, ray_plane_world
    spec, img = paper
    T_bo = camera_pose(spec, 0.70, (5.0, -4.0, 20.0), (0.03, 0.02))
    view = render_view(spec, img, inv_T(T_bo), seed=11)
    det = MarkerDetector(spec.dictionary).detect(view)
    for i in spec.ids:
        u, v = quad_center(det[i])
        p = ray_plane_world(u, v, K, D0, T_bo, 0.0)       # "world" = hệ bảng ở đây
        c = spec.corners_mm(i).mean(axis=0) / 1000
        assert np.linalg.norm(p[:2] - c[:2]) * 1000 < 0.5
