"""Làn nhanh cho vật cản (rà soát 17/12): ảnh độ sâu giảm mẫu k lần + ảnh nền suy ra từ ảnh nền HD phải cho vật cản
cùng vị trí / kích thước như đường HD (sai lệch trong cỡ 1 pixel thấp phân giải), không bỏ sót vật nhỏ, và nhanh hơn."""
import os
import sys
import time

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from robot7dof_vision.obstacles import (DetectParams, ObstacleDetector, background_decimated,  # noqa: E402
                                        background_from_frames, scale_detect_params, scale_px)
from robot7dof_vision.preprocess import decimate_min  # noqa: E402
from robot7dof_vision.ros_utils import scale_K  # noqa: E402
from test_obstacles import D, K, add_box, add_cyl, board_depth, frames  # noqa: E402


def test_decimate_min_keeps_nearest_and_ignores_holes():
    d = np.array([[0, 5, 7, 0], [3, 0, 0, 0], [0, 0, 9, 9], [0, 0, 9, 1]], np.uint16)
    assert decimate_min(d, 2).tolist() == [[3, 7], [0, 1]]
    assert decimate_min(np.zeros((5, 7), np.uint16), 2).shape == (2, 3)     # cắt phần dư


def test_scale_K_maps_pixel_centres():
    """Điểm 3D chiếu bằng K HD rồi chia k phải trùng chiếu bằng K co (tâm pixel: (u + 0.5)/k − 0.5)."""
    P = np.array([0.1, -0.05, 0.7])
    for k in (2, 4):
        Kk = scale_K(K, k)
        u_hd = (K @ P)[:2] / P[2]
        u_k = (Kk @ P)[:2] / P[2]
        assert np.allclose((u_hd + 0.5) / k - 0.5, u_k, atol=1e-9)


def test_pixel_params_scale_length_and_area():
    assert scale_px("close_px", 7, 2) == 3 and scale_px("open_px", 3, 2) == 1 and scale_px("guard_px", 40, 4) == 10
    assert scale_px("edge_min_hole_px", 1500, 2) == 375 and scale_px("top_min_px", 40, 4) == 2
    assert scale_px("trim_px", 1, 4) == 1 and scale_px("min_height_mm", 8.0, 4) == 8.0


@pytest.mark.parametrize("k", [2, 4])
def test_fast_lane_matches_hd(k):
    rng = np.random.default_rng(3)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    scene = add_box(z0, x, y, -80, 20, 120, 70, 50, 30)
    scene = add_cyl(scene, x, y, 120, -40, 30, 40)                       # vật nhỏ Ø30, cao 40
    f = frames(scene, 1, rng)[0]
    det_hd = ObstacleDetector(bg)
    t0 = time.perf_counter()
    hd = det_hd.detect(f)
    t_hd = time.perf_counter() - t0
    bgk = background_decimated(bg, k)
    assert bgk.depth.shape == (f.shape[0] // k, f.shape[1] // k)
    det_k = ObstacleDetector(bgk, scale_detect_params(DetectParams(), k))
    fk = decimate_min(f, k)
    det_k.detect(fk)                                                       # lần đầu dựng bảng tia
    t0 = time.perf_counter()
    lo = det_k.detect(fk)
    t_lo = time.perf_counter() - t0
    assert len(hd) == 2 and len(lo) == 2, ([o.size_mm for o in hd], [o.size_mm for o in lo])
    tol = 1.5 * 0.71 * k / K[0, 0] * 1000 + 3.0                            # ~1.5 pixel thấp phân giải ở 0.71 m (mm)
    for a in hd:
        b = min(lo, key=lambda o: np.linalg.norm(o.center_cam - a.center_cam))
        assert np.linalg.norm(b.center_cam - a.center_cam) * 1000 < tol
        assert abs(b.size_mm[2] - a.size_mm[2]) < 4.0                      # chiều cao: theo độ sâu, không theo pixel
        assert b.size_mm[0] >= a.size_mm[0] - tol and b.size_mm[1] >= a.size_mm[1] - tol   # không co lại
    assert t_lo < t_hd, (t_lo, t_hd)
    print(f"k={k}: HD {1000 * t_hd:.1f} ms -> {1000 * t_lo:.1f} ms")
