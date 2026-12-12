"""Tiền xử lý ảnh độ sâu và ảnh màu (thuần numpy/OpenCV, không cần ROS).

Ảnh độ sâu: mảng float32 đơn vị mét, 0 = không có độ sâu.
Thứ tự lọc trong DepthFilter.apply:
  0. hiệu chỉnh độ sâu      1/Z_đúng = 1/Z_đo − inv_offset (bù lệch độ lệch ảnh stereo)
  1. ngưỡng khoảng cách   bỏ điểm gần/xa hơn vùng làm việc
  2. điểm bay              bỏ điểm lơ lửng giữa hai mức sâu ở mép vật (giữ nguyên cạnh thật)
  3. trung vị không gian   giảm nhiễu hạt, chỉ trên điểm hợp lệ
  4. lấp lỗ nhỏ            chỉ lấp lỗ mà xung quanh cùng một mặt phẳng (không lấp qua cạnh)
  5. lọc thời gian         trung bình trượt có đặt lại khi cảnh đổi (vật cản bán tĩnh vẫn được cập nhật)
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class DepthFilterParams:
    inv_offset: float = 0.0           # 1/m; 0 = không hiệu chỉnh (đo bằng check_depth mode:=step)
    min_m: float = 0.30
    max_m: float = 1.20
    flying: bool = True
    flying_abs_m: float = 0.008       # ngưỡng chênh tối thiểu
    flying_rel: float = 0.02          # hoặc 2 % độ sâu, lấy số lớn hơn
    median: bool = True
    median_ksize: int = 5             # 3 hoặc 5
    fill_holes: bool = True
    fill_ksize: int = 5
    fill_min_valid: float = 0.5       # tỉ lệ điểm hợp lệ tối thiểu quanh lỗ
    fill_max_range_m: float = 0.010   # các điểm quanh lỗ phải lệch nhau dưới 10 mm
    temporal: bool = True
    temporal_alpha: float = 0.3       # trọng số khung mới
    temporal_delta_m: float = 0.015   # chênh hơn 15 mm = cảnh đổi -> lấy ngay giá trị mới
    temporal_persist: int = 3         # giữ giá trị cũ tối đa N khung khi điểm tạm mất


def correct_depth(d, inv_offset):
    """Bù lệch cố định của độ lệch ảnh (disparity) stereo: Z = f·B/d nên lệch d một lượng hằng
    tương đương 1/Z lệch một hằng số. 1/Z_đúng = 1/Z_đo − inv_offset (đơn vị 1/m)."""
    if inv_offset == 0.0:
        return d
    out = np.zeros_like(d)
    v = d > 0
    den = 1.0 / d[v] - inv_offset
    z = np.where(den > 1e-6, 1.0 / np.maximum(den, 1e-6), 0.0)
    out[v] = z.astype(d.dtype)
    return out


def inv_offset_from_step(board_m, top_m, h_m):
    """inv_offset (1/m) để hiệu hai độ sâu đo được (mặt ván, mặt vật) sau hiệu chỉnh đúng bằng h.

    1/(A−c) − 1/(B−c) = h với A = 1/board, B = 1/top -> h·c² − h(A+B)·c + h·A·B − (B−A) = 0."""
    A, B = 1.0 / board_m, 1.0 / top_m
    disc = (A + B) ** 2 - 4 * (A * B - (B - A) / h_m)
    if disc < 0:
        return float("nan")
    return float(((A + B) - np.sqrt(disc)) / 2)


def threshold_depth(d, zmin, zmax):
    out = d.copy()
    out[(out < zmin) | (out > zmax)] = 0.0
    return out


def flying_mask(d, abs_m, rel):
    """True ở điểm bay: lệch xa cả hai hàng xóm đối diện (trái–phải hoặc trên–dưới).

    Điểm ở mép thật của vật bằng một trong hai hàng xóm, nên không bị bỏ.
    """
    v = d > 0
    p = np.pad(d, 1, mode="edge")
    L, R = p[1:-1, :-2], p[1:-1, 2:]
    U, D = p[:-2, 1:-1], p[2:, 1:-1]
    t = np.maximum(abs_m, rel * d)
    horiz = (np.abs(d - L) > t) & (np.abs(d - R) > t) & (L > 0) & (R > 0)
    vert = (np.abs(d - U) > t) & (np.abs(d - D) > t) & (U > 0) & (D > 0)
    return v & (horiz | vert)


def median_valid(d, k):
    """Trung vị k×k; điểm không hợp lệ vẫn không hợp lệ."""
    mm = np.clip(d * 1000.0, 0, 65535).astype(np.uint16)
    med = cv2.medianBlur(mm, k).astype(np.float32) / 1000.0
    out = np.where(d > 0, med, 0.0).astype(np.float32)
    # trung vị lẫn số 0 ở rìa lỗ có thể cho 0: giữ giá trị gốc ở đó
    bad = (d > 0) & (out <= 0)
    out[bad] = d[bad]
    return out


def fill_small_holes(d, k, min_valid, max_range):
    """Lấp lỗ bằng trung bình hàng xóm hợp lệ, chỉ khi hàng xóm cùng một mặt (max − min nhỏ)."""
    v = (d > 0).astype(np.float32)
    s = cv2.boxFilter(d, -1, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT)
    n = cv2.boxFilter(v, -1, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT)
    big = np.where(d > 0, d, 1e3).astype(np.float32)
    kern = np.ones((k, k), np.uint8)
    lo = cv2.erode(big, kern, borderType=cv2.BORDER_CONSTANT, borderValue=1e3)
    hi = cv2.dilate(d, kern, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    hole = (d <= 0) & (n >= min_valid * k * k) & ((hi - lo) < max_range)
    out = d.copy()
    out[hole] = s[hole] / n[hole]
    return out, int(hole.sum())


class TemporalFilter:
    def __init__(self, alpha, delta_m, persist):
        self.alpha, self.delta, self.persist = alpha, delta_m, persist
        self.state = None
        self.age = None

    def reset(self):
        self.state = None

    def apply(self, d):
        if self.state is None or self.state.shape != d.shape:
            self.state = d.copy()
            self.age = np.zeros(d.shape, np.int16)
            return d.copy()
        s, a = self.state, self.age
        cur = d > 0
        prev = s > 0
        both = cur & prev
        jump = both & (np.abs(d - s) > self.delta)
        smooth = both & ~jump
        out = np.zeros_like(d)
        out[smooth] = self.alpha * d[smooth] + (1 - self.alpha) * s[smooth]
        out[jump] = d[jump]
        new = cur & ~prev
        out[new] = d[new]
        a[cur] = 0
        keep = ~cur & prev & (a < self.persist)
        out[keep] = s[keep]
        a[~cur] += 1
        self.state = out
        return out.copy()


class DepthFilter:
    def __init__(self, p: DepthFilterParams = None):
        self.p = p or DepthFilterParams()
        self.temporal = TemporalFilter(self.p.temporal_alpha, self.p.temporal_delta_m,
                                       self.p.temporal_persist)
        self.last_stats = {}

    def apply(self, d):
        p = self.p
        st = {}
        x = correct_depth(d.astype(np.float32), p.inv_offset)
        x = threshold_depth(x, p.min_m, p.max_m)
        if p.flying:
            m = flying_mask(x, p.flying_abs_m, p.flying_rel)
            st["flying"] = int(m.sum())
            x[m] = 0.0
        if p.median:
            x = median_valid(x, p.median_ksize)
        if p.fill_holes:
            x, st["filled"] = fill_small_holes(x, p.fill_ksize, p.fill_min_valid, p.fill_max_range_m)
        if p.temporal:
            x = self.temporal.apply(x)
        self.last_stats = st
        return x


# ----------------------------------------------------------------------------- ảnh màu
def enhance_color(bgr, mode="none", gamma=1.0, clahe_clip=2.0, clahe_tile=8):
    """none | gamma | clahe (chỉ trên kênh sáng L của Lab, giữ nguyên màu)."""
    if mode == "gamma" and abs(gamma - 1.0) > 1e-3:
        return cv2.LUT(bgr, gamma_lut(gamma))
    if mode == "clahe":
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        cl = cv2.createCLAHE(clipLimit=clahe_clip, tileGridSize=(clahe_tile, clahe_tile))
        lab[:, :, 0] = cl.apply(lab[:, :, 0])
        return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    return bgr


def gamma_lut(gamma):
    return np.clip(((np.arange(256) / 255.0) ** (1.0 / gamma)) * 255.0, 0, 255).astype(np.uint8)


class AutoGamma:
    """Gamma thích nghi: chọn γ để độ sáng trung bình về `target`, làm mượt theo thời gian.

    γ = ln(mean/255) / ln(target/255), kẹp trong [g_min, g_max], trung bình trượt hệ số `alpha`
    để ảnh không nhấp nháy. Độ sáng đo trong vùng `roi` (mặc định cả ảnh).
    Ảnh huấn luyện YOLO và ảnh lúc chạy phải qua cùng bộ chuẩn hóa này.
    """

    def __init__(self, target=110.0, g_min=1.0, g_max=2.2, alpha=0.1, roi=None):
        self.target, self.g_min, self.g_max, self.alpha = target, g_min, g_max, alpha
        self.roi = roi            # (u0, v0, u1, v1): chỉ đo sáng trong vùng làm việc; None = cả ảnh
        self.gamma = None

    def apply(self, bgr):
        m = roi_mean_brightness(bgr, self.roi)
        m = min(max(m, 1.0), 254.0)
        g = np.log(m / 255.0) / np.log(self.target / 255.0)
        g = float(np.clip(g, self.g_min, self.g_max))
        self.gamma = g if self.gamma is None else (1 - self.alpha) * self.gamma + self.alpha * g
        return cv2.LUT(bgr, gamma_lut(self.gamma))


_SRGB_LIN = None


def _srgb_tables():
    """Bảng đổi giá trị 8 bit sRGB <-> tuyến tính (ánh sáng tỉ lệ thuận)."""
    global _SRGB_LIN
    if _SRGB_LIN is None:
        x = np.arange(256) / 255.0
        _SRGB_LIN = np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)
    return _SRGB_LIN


def _lin_to_srgb(y):
    y = np.clip(y, 0.0, 1.0)
    return np.where(y <= 0.0031308, 12.92 * y, 1.055 * np.power(y, 1 / 2.4) - 0.055)


def roi_mean_brightness(bgr, roi=None):
    small = bgr if roi is None else bgr[roi[1]:roi[3], roi[0]:roi[2]]
    return float(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).mean())


class ReferenceNormalizer:
    """Chuẩn hóa màu và độ sáng theo một mảng tham chiếu trung tính (giấy trắng/xám mờ) cố định trong ảnh.

    Mỗi khung: đo màu mảng (trung bình đã cắt 10 % hai đầu, từng kênh), đổi sang không gian tuyến tính,
    tính hệ số k_c = L(target) / L(m_c) để mảng luôn ra màu xám trung tính mức `target`, làm mượt theo
    thời gian rồi áp bằng 3 bảng tra (LUT) cho 3 kênh. Không cập nhật hệ số khi mảng bị cháy sáng,
    quá tối hoặc bị che (độ lệch chuẩn trong mảng lớn): giữ hệ số của khung trước.
    """

    def __init__(self, roi, target=200.0, alpha=0.2, k_min=0.4, k_max=8.0,
                 sat_level=250, sat_frac=0.02, dark_level=12.0, max_std=18.0):
        self.roi = tuple(int(v) for v in roi)
        self.target, self.alpha = float(target), float(alpha)
        self.k_min, self.k_max = k_min, k_max
        self.sat_level, self.sat_frac = sat_level, sat_frac
        self.dark_level, self.max_std = dark_level, max_std
        self.k = None
        self.status = "init"

    def measure(self, bgr):
        u0, v0, u1, v1 = self.roi
        p = bgr[v0:v1, u0:u1].reshape(-1, 3).astype(np.float32)
        if p.shape[0] < 20:
            return None, "roi_small"
        if np.mean(np.any(p >= self.sat_level, axis=1)) > self.sat_frac:
            return None, "saturated"
        lo, hi = np.percentile(p, 10, axis=0), np.percentile(p, 90, axis=0)
        m = np.array([p[(p[:, c] >= lo[c]) & (p[:, c] <= hi[c]), c].mean() for c in range(3)])
        if m.mean() < self.dark_level:
            return None, "dark"
        if float(np.mean(p.std(axis=0))) > self.max_std:
            return None, "occluded"
        return m, "ok"

    def apply(self, bgr):
        lin = _srgb_tables()
        m, st = self.measure(bgr)
        self.status = st
        if m is not None:
            t = lin[int(round(self.target))]
            k_raw = t / np.maximum(lin[np.clip(np.round(m).astype(int), 0, 255)], 1e-6)
            k = np.clip(k_raw, self.k_min, self.k_max)
            if np.any(k_raw > self.k_max):
                # kênh quá tối, không bù hết được: ảnh gốc cần sáng hơn / cân bằng trắng camera hợp hơn
                self.status = "clamped"
            self.k = k if self.k is None else (1 - self.alpha) * self.k + self.alpha * k
        if self.k is None:
            return bgr
        lut = np.stack([np.round(_lin_to_srgb(lin * kc) * 255.0) for kc in self.k], axis=1)
        return cv2.LUT(bgr, lut.astype(np.uint8).reshape(1, 256, 3))


# ----------------------------------------------------------------------------- chỉ số chất lượng
def color_metrics(frames):
    """frames: list ảnh BGR của cảnh đứng yên."""
    g = [cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in frames]
    g0 = g[len(g) // 2]
    f0 = frames[len(frames) // 2].astype(np.float32)
    means = f0.reshape(-1, 3).mean(axis=0)              # B, G, R
    noise = [np.std(a.astype(np.float32) - b.astype(np.float32)) / np.sqrt(2) for a, b in zip(g, g[1:])]
    return {
        "brightness": float(g0.mean()),
        "contrast": float(g0.std()),
        "clip_high_pct": float(100 * np.mean(g0 >= 250)),
        "clip_low_pct": float(100 * np.mean(g0 <= 5)),
        "sharpness": float(cv2.Laplacian(g0, cv2.CV_64F).var()),
        "noise": float(np.median(noise)) if noise else float("nan"),
        "cast_pct": float(100 * (means.max() - means.min()) / max(means.mean(), 1e-6)),
        "bgr_mean": [round(float(v), 1) for v in means],
        "flicker_pct": float(100 * np.std([x.mean() for x in g]) / max(np.mean([x.mean() for x in g]), 1e-6)),
    }


def plane_fit(depth_m, K, roi, D=None, outlier_mm=10.0):
    """Khớp mặt phẳng trong roi (u0, v0, u1, v1), bỏ điểm ngoại lai (vật lạ) qua 3 vòng.

    Tọa độ x, y tính từ pixel đã khử méo (nếu có D). Trả về dict:
      rms_mm    độ lệch RMS so với mặt phẳng (gồ ghề + méo dạng)
      p99_mm    99 % điểm lệch không quá số này
      bowl_mm   độ lõm (+) / lồi (−) của mặt so với phẳng, từ tâm tới mép roi (khớp thêm x² + y²)
      n         số điểm dùng; resid: ảnh phần dư (mm, NaN ngoài vùng dùng)"""
    u0, v0, u1, v1 = roi
    z = depth_m[v0:v1, u0:u1].astype(np.float64)
    vv, uu = np.mgrid[v0:v1, u0:u1].astype(np.float64)
    m = z > 0
    if m.sum() < 100:
        return {"rms_mm": float("nan"), "p99_mm": float("nan"), "bowl_mm": float("nan"), "n": int(m.sum()),
                "resid": None}
    if D is not None and np.any(np.abs(np.asarray(D, float)) > 0):
        pts = np.column_stack([uu[m], vv[m]]).reshape(-1, 1, 2)
        xn, yn = cv2.undistortPoints(pts, K, np.asarray(D, float)).reshape(-1, 2).T
    else:
        xn, yn = (uu[m] - K[0, 2]) / K[0, 0], (vv[m] - K[1, 2]) / K[1, 1]
    zz = z[m]
    x, y = xn * zz, yn * zz
    keep = np.ones_like(zz, bool)
    for _ in range(3):
        A = np.column_stack([x, y, np.ones_like(x)])
        coef, *_ = np.linalg.lstsq(A[keep], zz[keep], rcond=None)
        r = zz - A @ coef
        keep = np.abs(r) < outlier_mm / 1000.0
        if keep.sum() < 100:
            keep = np.ones_like(zz, bool)
            break
    rk = r[keep] * 1000
    # độ lõm: thêm số hạng bậc hai quanh tâm roi
    xc, yc = x[keep] - x[keep].mean(), y[keep] - y[keep].mean()
    rho2 = xc ** 2 + yc ** 2
    A2 = np.column_stack([xc, yc, np.ones_like(xc), rho2])
    c2, *_ = np.linalg.lstsq(A2, zz[keep], rcond=None)
    bowl = float(-c2[3] * rho2.max() * 1000)   # + : tâm xa camera hơn mép (lõm)
    resid = np.full(z.shape, np.nan)
    idx = np.flatnonzero(m.ravel())
    rr = np.full(zz.shape, np.nan)
    rr[keep] = rk
    resid.ravel()[idx] = rr
    return {"rms_mm": float(np.sqrt(np.mean(rk ** 2))), "p99_mm": float(np.percentile(np.abs(rk), 99)),
            "bowl_mm": bowl, "n": int(keep.sum()), "resid": resid}


def plane_rms(depth_m, K, roi, D=None):
    """RMS (mm) và số điểm của mặt phẳng khớp trong roi (giữ cho mã cũ)."""
    f = plane_fit(depth_m, K, roi, D)
    return f["rms_mm"], f["n"]


def depth_metrics(stack, K=None, roi=None, D=None):
    """stack: list ảnh độ sâu (m) của cảnh đứng yên. Mặt phẳng khớp trên ảnh trung vị theo thời gian
    (bớt nhiễu ngẫu nhiên để lộ sai số có hệ thống như mặt ván lõm/lồi)."""
    d = np.stack(stack)
    h, w = d.shape[1:]
    c = d[:, h // 4:3 * h // 4, w // 4:3 * w // 4]
    valid_all = np.all(c > 0, axis=0)
    tstd = np.std(c, axis=0)[valid_all] * 1000 if valid_all.any() else np.array([np.nan])
    last = d[-1]
    fm = flying_mask(last, 0.008, 0.02)
    out = {
        "fill_center_pct": float(100 * np.mean(c > 0)),
        "temporal_std_mm": float(np.median(tstd)),
        "temporal_std_p95_mm": float(np.percentile(tstd, 95)),
        "flying_pct": float(100 * fm.sum() / max((last > 0).sum(), 1)),
    }
    if K is not None:
        roi = roi or (w // 2 - 40, h // 2 - 40, w // 2 + 40, h // 2 + 40)
        st = d.astype(np.float32).copy()
        st[st <= 0] = np.nan
        with np.errstate(all="ignore"):
            import warnings
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)
                med = np.nan_to_num(np.nanmedian(st, axis=0))
        f = plane_fit(med, K, roi, D)
        out["plane_rms_mm"], out["plane_n"] = f["rms_mm"], f["n"]
        out["plane_p99_mm"], out["plane_bowl_mm"] = f["p99_mm"], f["bowl_mm"]
        out["_plane_resid"] = f["resid"]
    return out
