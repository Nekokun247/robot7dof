"""Kiểm thử bộ lọc độ sâu trên cảnh tổng hợp: mặt ván phẳng 700 mm + hộp cao 50 mm,
nhiễu stereo, điểm bay ở mép hộp, lỗ ngẫu nhiên. Không cần ROS.
"""
import os
import sys
import time

import numpy as np
import pytest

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


def _render(refl, illum, gain):
    """Ảnh 8 bit sRGB của cảnh có hệ số phản xạ `refl` (tuyến tính) dưới đèn màu `illum`, cường độ `gain`."""
    from robot7dof_vision.preprocess import _lin_to_srgb
    lin = refl * np.asarray(illum, np.float64)[None, None, :] * gain
    return np.round(_lin_to_srgb(lin) * 255).astype(np.uint8)


def test_reference_normalizer_cancels_light_changes():
    """Cùng một cảnh dưới đèn vàng tối và đèn trắng xanh sáng: sau chuẩn hóa hai ảnh gần như trùng nhau."""
    from robot7dof_vision.preprocess import ReferenceNormalizer
    rng = np.random.default_rng(5)
    refl = rng.uniform(0.05, 0.6, (H, W, 3))              # BGR, tuyến tính
    refl[400:460, 560:630] = 0.80                          # giấy trắng mờ (trung tính)
    roi = (570, 410, 620, 450)
    warm_dim = _render(refl, (0.55, 0.8, 1.0), 0.45)       # B thấp, R cao: đèn vàng, tối
    cool_bright = _render(refl, (1.0, 0.95, 0.8), 1.1)     # đèn trắng xanh, sáng
    outs = []
    for img in (warm_dim, cool_bright):
        rn = ReferenceNormalizer(roi, target=200.0, alpha=1.0)
        outs.append(rn.apply(img).astype(np.float64))
        assert rn.status == "ok"
        patch = outs[-1][roi[1]:roi[3], roi[0]:roi[2]].reshape(-1, 3).mean(axis=0)
        assert np.all(np.abs(patch - 200) < 3), patch       # mảng ra xám trung tính đúng mức
    raw_diff = np.abs(warm_dim.astype(float) - cool_bright.astype(float)).mean()
    norm_diff = np.abs(outs[0] - outs[1]).mean()
    assert raw_diff > 40 and norm_diff < 3, (raw_diff, norm_diff)


def test_reference_normalizer_guards():
    """Mảng bị che hoặc cháy sáng: giữ hệ số cũ, không cập nhật."""
    from robot7dof_vision.preprocess import ReferenceNormalizer
    rng = np.random.default_rng(6)
    refl = rng.uniform(0.05, 0.6, (H, W, 3))
    refl[400:460, 560:630] = 0.80
    roi = (570, 410, 620, 450)
    rn = ReferenceNormalizer(roi, alpha=1.0)
    rn.apply(_render(refl, (0.6, 0.8, 1.0), 0.5))
    k0 = rn.k.copy()
    occl = refl.copy()
    occl[415:445, 560:600] = 0.05                          # tay robot che nửa mảng
    rn.apply(_render(occl, (1.0, 1.0, 1.0), 1.0))
    assert rn.status == "occluded" and np.allclose(rn.k, k0)
    rn.apply(_render(refl, (1.0, 1.0, 1.0), 3.0))          # cháy sáng
    assert rn.status == "saturated" and np.allclose(rn.k, k0)


def test_reference_normalizer_reports_clamp():
    """Kênh đỏ quá tối (cân bằng trắng camera lệch nặng): báo 'clamped' thay vì im lặng."""
    from robot7dof_vision.preprocess import ReferenceNormalizer
    rng = np.random.default_rng(7)
    refl = rng.uniform(0.05, 0.6, (H, W, 3))
    refl[400:460, 560:630] = 0.80
    rn = ReferenceNormalizer((570, 410, 620, 450), alpha=1.0)
    rn.apply(_render(refl, (1.0, 1.0, 0.02), 0.6))         # gần như không có đỏ
    assert rn.status == "clamped"


def test_inv_offset_roundtrip():
    from robot7dof_vision.preprocess import correct_depth, inv_offset_from_step
    c_true = 0.088
    zb, zt = 0.705, 0.601                       # khoảng cách thật: ván và mặt vật cao 104 mm
    meas = lambda z: 1.0 / (1.0 / z + c_true)   # camera đo thiếu theo mô hình lệch disparity
    c = inv_offset_from_step(meas(zb), meas(zt), 0.104)
    assert abs(c - c_true) < 1e-4
    d = np.array([[meas(zb), 0.0, meas(zt)]], np.float32)
    out = correct_depth(d, c)
    assert abs(out[0, 0] - zb) < 1e-4 and out[0, 1] == 0 and abs(out[0, 2] - zt) < 1e-4
    assert correct_depth(d, 0.0) is d


def test_plane_fit_bowl_and_outliers():
    from robot7dof_vision.preprocess import plane_fit
    K = np.array([[453.8, 0, 322.9], [0, 453.8, 243.2], [0, 0, 1]])
    D = np.array([0.0497, -0.0662, 0.0003, 0.0007, 0, 0, 0, 0])
    vv, uu = np.mgrid[0:480, 0:640]
    r2 = ((uu - 322.9) ** 2 + (vv - 243.2) ** 2) / 300.0 ** 2
    d = (0.700 + 0.004 * (1 - r2)).astype(np.float32)      # tâm xa hơn mép 4 mm: lõm
    d[200:230, 300:330] = 0.600                              # một vật lạ: phải bị loại
    f = plane_fit(d, K, (40, 80, 600, 400), D)
    assert f["bowl_mm"] > 2.0 and f["rms_mm"] < 3.0
    flat = np.full((480, 640), 0.700, np.float32)
    g = plane_fit(flat, K, (40, 80, 600, 400), D)
    assert g["rms_mm"] < 0.05 and abs(g["bowl_mm"]) < 0.05


def test_registrar_identity_and_shift():
    from robot7dof_vision.preprocess import DepthRegistrar
    K = np.array([[600.0, 0, 320], [0, 600.0, 200], [0, 0, 1]])
    d = np.full((400, 640), 700, np.uint16)
    d[150:250, 250:350] = 600
    reg = DepthRegistrar(K, np.zeros(5), (640, 400), K, np.zeros(5), (640, 400), np.eye(3), [0, 0, 0])
    assert np.array_equal(reg.apply(d), d)
    # camera màu dịch 30 mm theo x: mặt ván dịch 600*30/700 ≈ 25.7 px, mặt khối 30 px; khối che ván
    reg = DepthRegistrar(K, np.zeros(5), (640, 400), K, np.zeros(5), (640, 400), np.eye(3), [-30.0, 0, 0])
    o = reg.apply(d)
    assert o[200, 300 - 30] == 600 and o[200, 240 - 30] == 700
    assert o[200, 349 - 30] == 600                       # mép khối: điểm gần thắng điểm xa


def test_fast_filter_matches_speed_budget():
    from robot7dof_vision.preprocess import DepthFilter, DepthFilterParams
    rng = np.random.default_rng(3)
    d = (665 + rng.normal(0, 1.5, (720, 1280))).astype(np.uint16)
    d[rng.random(d.shape) < 0.03] = 0
    f = DepthFilter(DepthFilterParams(inv_offset=0.0841))
    out = f.apply_mm(d)
    assert out.dtype == np.uint16 and out.shape == d.shape
    assert abs(np.median(out[out > 0]) - 704) <= 2       # 665 mm đo -> 704 mm sau hiệu chỉnh
    t = time.perf_counter()
    for _ in range(5):
        f.apply_mm(d)
    assert (time.perf_counter() - t) / 5 * 1000 < 60


def test_fast_registrar_matches_exact():
    import cv2
    from robot7dof_vision.preprocess import DepthRegistrar, DepthRegistrarFast
    Kd = np.array([[900.0, 0, 640], [0, 900.0, 400], [0, 0, 1]])
    Kc = np.array([[907.6, 0, 645.8], [0, 907.6, 363.0], [0, 0, 1]])
    Dd, Dc = np.array([0.01, -0.02, 0, 0, 0]), np.array([0.0497, -0.0662, 0.0003, 0.0007, 0])
    R = cv2.Rodrigues(np.array([0.002, -0.003, 0.001]))[0]
    t = np.array([-15.0, 0.2, 0.5])
    rng = np.random.default_rng(4)
    d = (704 + rng.normal(0, 1.5, (800, 1280))).astype(np.uint16)
    d[300:420, 560:720] = 600
    d[rng.random(d.shape) < 0.03] = 0
    a = DepthRegistrar(Kd, Dd, (1280, 800), Kc, Dc, (1280, 720), R, t).apply(d)
    b = DepthRegistrarFast(Kd, Dd, (1280, 800), Kc, Dc, (1280, 720), R, t).apply(d)
    both = (a > 0) & (b > 0)
    assert (a[both] == b[both]).mean() > 0.995
    assert abs((a > 0).mean() - (b > 0).mean()) < 0.002
    with pytest.raises(ValueError):
        DepthRegistrarFast(np.zeros((3, 3)), Dd, (1280, 800), Kc, Dc, (1280, 720), R, t)


def test_card_in_blue_skylight_is_still_balanced():
    """27/12: thẻ trắng nhận ánh sáng trời xanh (BGR gốc 139, 99, 62; tỉ lệ 5.36) phải được cân màu; vật màu che thẻ thì không."""
    import os
    import yaml

    from robot7dof_vision.preprocess import ReferenceNormalizer
    p = os.path.join(os.path.dirname(__file__), "..", "config", "color_enhance_hd.yaml")
    with open(p, encoding="utf-8") as f:
        c = yaml.safe_load(f)["color_enhance"]["ros__parameters"]

    def run(bgr):
        r = ReferenceNormalizer(c["ref_roi"], target=c["ref_target"], alpha=1.0, k_min=c["ref_k_min"], k_max=c["ref_k_max"],
                                sat_level=c["ref_sat_level"], dark_level=c["ref_dark_level"], gamma=c["gamma"],
                                max_chroma_ratio=c["ref_max_chroma_ratio"], scene_guard=True)
        im = np.full((720, 1280, 3), bgr, np.uint8)
        return r.update(im), r.apply_lut(im)[0, 0]

    st, out = run((139, 99, 62))
    assert st == "ok" and np.all(np.abs(out.astype(int) - 170) <= 2)
    for bgr in ((45, 40, 170), (40, 110, 220), (190, 110, 40)):
        assert run(bgr)[0] == "colored_occluded"


@pytest.mark.parametrize("bands", [1, 2, 4])
def test_banded_uint16_matches_float_frame_rounding(bands):
    from robot7dof_vision.preprocess import BandedDepthFilter

    rng = np.random.default_rng(41)
    ref = BandedDepthFilter(DepthFilterParams(), bands)
    optimized = BandedDepthFilter(DepthFilterParams(), bands)
    for _ in range(5):
        d16 = np.rint(scene(rng) * 1000).astype(np.uint16)
        a = np.rint(ref.apply_f32(d16)).astype(np.uint16)
        b = optimized.apply_mm(d16)
        np.testing.assert_array_equal(a, b)
        assert ref.last_stats == optimized.last_stats


def test_temporal_private_output_matches_original_and_no_alias_public():
    from robot7dof_vision.preprocess import TemporalFilterMM
    rng = np.random.default_rng(7)
    a, b = TemporalFilterMM(.3, 15, 3), TemporalFilterMM(.3, 15, 3)
    for _ in range(8):
        d = np.rint(scene(rng) * 1000).astype(np.uint16)
        x = a.apply(d)
        y = b.apply(d, copy_output=False)
        assert not np.shares_memory(x, a.state)
        np.testing.assert_array_equal(x, y)
        np.testing.assert_array_equal(a.age, b.age)


def test_shared_band_lut_updates_without_changing_result():
    from robot7dof_vision.preprocess import BandedDepthFilter
    rng = np.random.default_rng(42)
    a = BandedDepthFilter(DepthFilterParams(), 4)
    b = BandedDepthFilter(DepthFilterParams(), 4)
    for offset in (0., .01, .03):
        a.p.inv_offset = b.p.inv_offset = offset
        d = np.rint(scene(rng) * 1000).astype(np.uint16)
        result = a.apply_mm(d)
        # Independent per-band LUT reference, same padding and temporal state.
        if b.shape != d.shape:
            b._setup(d.shape)
        ref = np.empty_like(d)
        for i,(r0,r1) in enumerate(b.cuts):
            lo,hi=max(0,r0-b.PAD),min(d.shape[0],r1+b.PAD)
            ref[r0:r1] = np.rint(b.subs[i]._run(d[lo:hi])[r0-lo:r1-lo])
        np.testing.assert_array_equal(result, ref)


@pytest.mark.parametrize("k,min_valid,max_range", [(3, .5, 10), (5, .5, 10), (5, .8, 25)])
def test_v043_hole_fill_exact_legacy(k, min_valid, max_range):
    """Independent v0.4.2 operation order, including border and rounding."""
    import cv2
    from robot7dof_vision.preprocess import fill_small_holes_mm
    rng = np.random.default_rng(43)
    for probability in (0.0, .03, .5, .99, 1.0):
        d = rng.integers(690, 702, size=(70, 90), dtype=np.uint16)
        d[30:, 30:] += 100
        d[rng.random(d.shape) < probability] = 0
        valid = cv2.compare(d, 0, cv2.CMP_GT)
        hole0 = cv2.bitwise_not(valid)
        sums = cv2.boxFilter(d, cv2.CV_32F, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT)
        n = cv2.boxFilter(valid, cv2.CV_32F, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT) / 255.
        kern = np.ones((k, k), np.uint8)
        lo = cv2.erode(d - np.uint16(1), kern, borderType=cv2.BORDER_CONSTANT, borderValue=65535) + np.uint16(1)
        hi = cv2.dilate(d, kern, borderType=cv2.BORDER_CONSTANT, borderValue=0)
        rng_ok = cv2.compare(cv2.subtract(hi, lo), int(max_range), cv2.CMP_LT)
        many = cv2.compare(n, float(min_valid * k * k), cv2.CMP_GE)
        hole = cv2.bitwise_and(hole0, cv2.bitwise_and(rng_ok, many)).view(bool)
        ref = d.copy()
        ref[hole] = np.rint(sums[hole] / np.maximum(n[hole], 1e-6)).astype(np.uint16)
        got, count = fill_small_holes_mm(d, k, min_valid, max_range)
        np.testing.assert_array_equal(got, ref)
        assert count == int(np.count_nonzero(hole))
