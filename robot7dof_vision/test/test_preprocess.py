"""Kiểm thử bộ lọc độ sâu trên cảnh tổng hợp: mặt ván phẳng 700 mm + hộp cao 50 mm,
nhiễu stereo, điểm bay ở mép hộp, lỗ ngẫu nhiên. Không cần ROS.
"""
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robot7dof_vision.preprocess import (DepthFilter, DepthFilterParams, depth_metrics,  # noqa: E402
                                         enhance_color, flying_mask, color_metrics)

K = np.array([[453.8, 0, 322.9], [0, 453.8, 243.2], [0, 0, 1.0]])
H, W = 480, 640
BOX = (slice(200, 280), slice(280, 380))        # hộp 80 x 100 px


def scene(rng, noise_mm=1.5, flying=True, holes=0.03):
    d = np.full((H, W), 0.700, np.float32)
    d[BOX] = 0.650
    d += rng.normal(0, noise_mm / 1000, d.shape).astype(np.float32)
    if flying:                                   # mép hộp: điểm lơ lửng giữa hai mức
        for r in range(200, 280):
            d[r, 279] = 0.650 + rng.uniform(0.01, 0.04)
            d[r, 380] = 0.650 + rng.uniform(0.01, 0.04)
    m = rng.random(d.shape) < holes
    d[m] = 0
    d[:40, :] = 0                                # dải không có độ sâu như camera thật
    return d


def top_minus_floor_mm(d):
    top = d[210:270, 290:370]
    floor = d[100:150, 100:200]
    return (np.median(floor[floor > 0]) - np.median(top[top > 0])) * 1000


def test_filter_improves_and_keeps_geometry():
    rng = np.random.default_rng(0)
    raw = [scene(rng) for _ in range(30)]
    f = DepthFilter(DepthFilterParams())
    filt = [f.apply(x) for x in raw]
    a = depth_metrics(raw[10:], K)
    b = depth_metrics(filt[10:], K)
    assert b["flying_pct"] < 0.1 * a["flying_pct"] + 1e-6, (a, b)
    assert b["temporal_std_mm"] < 0.6 * a["temporal_std_mm"], (a, b)
    assert b["fill_center_pct"] > a["fill_center_pct"] + 1.0, (a, b)
    assert b["plane_rms_mm"] < a["plane_rms_mm"], (a, b)
    # chiều cao hộp 50 mm giữ nguyên
    assert abs(top_minus_floor_mm(filt[-1]) - 50.0) < 1.0
    # cạnh không bị nhòe: số điểm có độ sâu "lưng chừng" (655..695 mm) gần như bằng 0
    mid = (filt[-1] > 0.657) & (filt[-1] < 0.693)
    assert mid.sum() < 20, mid.sum()
    # dải không có độ sâu ở trên vẫn là 0 (không bịa dữ liệu)
    assert np.all(filt[-1][:38, :] == 0)


def test_true_edges_not_flagged():
    d = np.full((50, 50), 0.7, np.float32)
    d[:, 25:] = 0.65                              # bậc thật, không có điểm lưng chừng
    assert flying_mask(d, 0.008, 0.02).sum() == 0
    d[:, 25] = 0.675                              # thêm một cột điểm bay
    assert flying_mask(d, 0.008, 0.02)[:, 25].all()


def test_temporal_follows_semistatic_change():
    """Vật cản xuất hiện đột ngột: bộ lọc thời gian phải nhận ngay ở khung kế tiếp."""
    rng = np.random.default_rng(1)
    f = DepthFilter(DepthFilterParams())
    for _ in range(10):
        f.apply(scene(rng, flying=False, holes=0))
    new = scene(rng, flying=False, holes=0)
    new[300:360, 100:160] = 0.600                 # vật cao 100 mm mới đặt vào
    out = f.apply(new)
    assert abs(np.median(out[310:350, 110:150]) - 0.600) < 0.003


def test_speed():
    rng = np.random.default_rng(2)
    f = DepthFilter(DepthFilterParams())
    x = scene(rng)
    f.apply(x)
    t = time.perf_counter()
    for _ in range(20):
        f.apply(x)
    ms = (time.perf_counter() - t) / 20 * 1000
    assert ms < 25, f"{ms:.1f} ms/khung"


def test_color_tools():
    rng = np.random.default_rng(3)
    base = rng.integers(40, 200, (H, W, 3)).astype(np.uint8)
    frames = [np.clip(base.astype(int) + rng.normal(0, 2, base.shape), 0, 255).astype(np.uint8)
              for _ in range(5)]
    m = color_metrics(frames)
    assert 1.0 < m["noise"] < 3.0
    dark = (base * 0.3).astype(np.uint8)
    for mode in ("gamma", "clahe"):
        e = enhance_color(dark, mode, gamma=2.0)
        assert e.shape == dark.shape and e.mean() > dark.mean()


def test_auto_gamma_normalises_brightness():
    """Cảnh tối và cảnh sáng vừa đều được đưa về gần độ sáng mục tiêu, không làm sáng cảnh đã đủ sáng."""
    from robot7dof_vision.preprocess import AutoGamma
    rng = np.random.default_rng(4)
    base = rng.integers(20, 235, (H, W, 3)).astype(np.float32)
    for scale, expect_change in ((0.35, True), (0.6, True), (1.2, False)):
        img = np.clip(base * scale, 0, 255).astype(np.uint8)
        ag = AutoGamma(target=110.0, alpha=1.0)
        out = ag.apply(img)
        m_in = img.mean()
        if expect_change:
            assert abs(out.mean() - 110) < 20, (scale, m_in, out.mean())
        else:
            assert ag.gamma == 1.0 and np.array_equal(out, img)
