"""Phát hiện và theo dõi vật cản từ ảnh độ sâu (hệ camera): ảnh nền, tách vật, khối bao và ước lượng vận tốc.

Phần lõi không phụ thuộc ROS (để kiểm thử). Node ROS: obstacle_detector.py; chụp ảnh nền: capture_background.py.

Tối ưu & thuật toán:
  1. Cắt mọi phép toán theo khung base_valid có đệm biên; tính sẵn _bg_h0, _re1, _re2, _bg_s0 để tính
     chiều cao bằng 1 phép trừ vector và chỉ chạy cv2.minAreaRect trên đường viền cụm.
  2. Ổn định hình học (L, W, H, yaw): cắt thành đứng nhiễu (smooth_mm=12), gọt viền giữ mép vùng làm việc,
     loại đảo nhiễu thành bên (< 15% diện tích chính, vẫn giữ phần nhô cao hơn > 10 mm để an toàn va chạm),
     lọc trung vị 3 khung + vùng chết + EMA đối xứng.
  3. IAE CV-KF 3D trên tâm đáy (base): tách nhiễu H khỏi vận tốc 3D, dựng lại R_cam đồng bộ góc yaw đã lọc,
     ngắt đà nhanh (cả v và size_vel) khi vật dừng hẳn.
"""
from collections import deque
from dataclasses import dataclass, field, replace
import math

import cv2
import numpy as np

from .board_ref import OffsetEstimator, background_reference, shift_depth, shift_plane

_K3 = np.ones((3, 3), np.uint8)
_K5 = np.ones((5, 5), np.uint8)
_KER_CACHE = {3: _K3, 5: _K5}


def _rect_kernel(k):
    ker = _KER_CACHE.get(k)
    if ker is None:
        ker = np.ones((k, k), np.uint8)
        _KER_CACHE[k] = ker
    return ker


def _fast_median(a):
    """Trung vị chính xác với độ phức tạp O(N) bằng np.partition (không làm biến đổi mảng gốc)."""
    n = a.size
    if n == 0:
        return 0.0
    mid = n >> 1
    if n & 1:
        return float(np.partition(a, mid)[mid])
    part = np.partition(a, (mid - 1, mid))
    return 0.5 * (float(part[mid - 1]) + float(part[mid]))


def _small_median(seq):
    """Trung vị nhanh cho chuỗi ngắn (1..7 phần tử)."""
    s = sorted(seq)
    n = len(s)
    mid = n >> 1
    return float(s[mid]) if (n & 1) else 0.5 * float(s[mid - 1] + s[mid])


# ----------------------------------------------------------------------------- ảnh nền
@dataclass
class Background:
    depth: np.ndarray            # uint16 mm, 0 = không có độ sâu
    sigma: np.ndarray            # float32 mm, độ nhiễu từng điểm
    K: np.ndarray
    D: np.ndarray
    plane: np.ndarray = None     # (n, d): n·P + d = 0 (m), n hướng về camera
    meta: dict = field(default_factory=dict)

    def save(self, path):
        np.savez_compressed(
            path, depth=self.depth, sigma=self.sigma.astype(np.float16), K=self.K, D=self.D,
            plane=self.plane if self.plane is not None else np.zeros(4),
            meta=np.array([repr(self.meta)]),
        )

    @staticmethod
    def load(path):
        z = np.load(path, allow_pickle=False)
        import ast
        meta = ast.literal_eval(str(z["meta"][0])) if "meta" in z else {}
        pl = z["plane"]
        bg = Background(z["depth"], z["sigma"].astype(np.float32), z["K"], z["D"], pl if np.any(pl) else None, meta)
        if meta.get("plane_version", 1) < PLANE_VERSION:
            bg.plane = fit_plane(bg.depth, bg.K, bg.D)
            bg.meta["plane_version"] = PLANE_VERSION
            bg.meta["plane_refit"] = True
        return bg

    def shifted(self, o):
        """Ảnh nền sau phép 1/z' = 1/z + o (1/m): cho khớp ảnh đang chạy khi độ sâu camera đã trôi so với lúc chụp nền."""
        return Background(shift_depth(self.depth, o), self.sigma, self.K, self.D,
                          None if self.plane is None else shift_plane(self.plane, o), self.meta)

    def plane_depth_mm(self, rays):
        """Độ sâu (mm, float32) của mặt phẳng ván tại từng điểm ảnh."""
        n, d0 = self.plane[:3], float(self.plane[3])
        den = rays[0] * np.float32(n[0]) + rays[1] * np.float32(n[1]) + np.float32(n[2])
        return (np.float32(-d0 * 1000.0) / den).astype(np.float32)

    def blind_mask(self, rays, above_mm=15.0):
        """Điểm mà lúc chụp nền KHÔNG thấy mặt ván (robot / vật che, hoặc mất độ sâu): ở đó không phát hiện được vật cản."""
        z = self.plane_depth_mm(rays)
        return (self.depth == 0) | (self.depth.astype(np.float32) < z - above_mm)


def merge_backgrounds(old: Background, new: Background, near_mm=3.0):
    """Gộp hai ảnh nền chụp khi robot ở hai tư thế khác nhau: mỗi điểm lấy độ sâu XA hơn (mặt ván thật), nên chỗ robot che ở lần
    này được bù bằng lần kia. Ảnh cũ được dịch cho khớp độ trôi của ảnh mới trước khi gộp."""
    if old.depth.shape != new.depth.shape:
        raise ValueError(f"hai ảnh nền khác cỡ: {old.depth.shape[::-1]} và {new.depth.shape[::-1]}")
    if not np.allclose(old.K, new.K, rtol=2e-3):
        raise ValueError("hai ảnh nền chụp với thông số nội khác nhau")
    rays = pixel_rays(new.depth.shape, new.K, new.D)
    ref = background_reference(old.depth, old.plane, rays)
    o = OffsetEstimator(ref).measure(new.depth) if ref is not None else None
    if o is None:
        raise ValueError("hai ảnh nền không có phần mặt ván chung đủ lớn để so")
    od = shift_depth(old.depth, o)
    use_old = (od > 0) & ((new.depth == 0) | (od.astype(np.int32) > new.depth.astype(np.int32) + near_mm))
    depth = np.where(use_old, od, new.depth).astype(np.uint16)
    sigma = np.where(use_old, old.sigma, new.sigma).astype(np.float32)
    bg = Background(depth, sigma, new.K, new.D)
    bg.plane = fit_plane(depth, bg.K, bg.D)
    bg.meta = {**new.meta, "valid_pct": float(100 * np.mean(depth > 0)), "merged": int(old.meta.get("merged", 1)) + 1,
               "merge_shift": float(o)}
    return bg


def background_from_frames(frames, K, D, max_sigma_mm=6.0):
    """frames: list ảnh độ sâu uint16 mm của mặt ván trống. Trung vị + độ nhiễu (1.4826·MAD) từng điểm."""
    st = np.stack(frames).astype(np.float32)
    valid_n = np.count_nonzero(st > 0, axis=0)
    st[st == 0] = np.nan
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        med = np.nanmedian(st, axis=0)
        mad = np.nanmedian(np.abs(st - med[None]), axis=0)
    ok = (valid_n >= 0.6 * len(frames)) & np.isfinite(med)
    depth = np.where(ok, np.rint(med), 0).astype(np.uint16)
    sigma = np.where(ok, np.maximum(1.4826 * np.nan_to_num(mad), 0.5), max_sigma_mm).astype(np.float32)
    bg = Background(depth, sigma, np.asarray(K, float), np.asarray(D, float))
    bg.plane = fit_plane(depth, bg.K, bg.D)
    bg.meta = {
        "plane_version": PLANE_VERSION, "frames": len(frames),
        "valid_pct": float(100 * ok.mean()),
        "sigma_median_mm": float(np.median(sigma[ok])) if ok.any() else None,
    }
    return bg


# ----------------------------------------------------------------------------- hình học
def pixel_rays(shape, K, D):
    """Tia (x_n, y_n) đã khử méo cho mọi pixel (float32)."""
    h, w = shape
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float32)
    n = cv2.undistortPoints(np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2), K, D).reshape(h, w, 2)
    return n[..., 0], n[..., 1]


PLANE_VERSION = 2


def _svd_plane(P):
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    n = vt[2]
    if n @ (-c) < 0:
        n = -n
    return n, c


def _ransac_plane(P, thr, iters, rng):
    best, best_n = None, -1
    N = len(P)
    for _ in range(iters):
        q = P[rng.choice(N, 3, replace=False)]
        nrm = np.cross(q[1] - q[0], q[2] - q[0])
        ln = np.linalg.norm(nrm)
        if ln < 1e-9:
            continue
        nrm /= ln
        if abs(nrm[2]) < 0.8:
            continue
        inl = np.abs((P - q[0]) @ nrm) < thr
        k = int(inl.sum())
        if k > best_n:
            best, best_n = inl, k
    return best


def plane_layers(depth16, K, D, step=4, band_mm=2.0, min_frac=0.12, max_layers=3, seed=0):
    """Các mặt phẳng lớn trong ảnh nền (ván, sàn quanh ván ...), tìm lần lượt bằng RANSAC, sắp từ gần ra xa."""
    d = depth16[::step, ::step].astype(np.float64) / 1000.0
    h, w = depth16.shape
    vv, uu = np.mgrid[0:h:step, 0:w:step]
    m = d > 0
    if m.sum() < 100:
        return None, [], None
    pts = cv2.undistortPoints(np.stack([uu[m], vv[m]], 1).astype(np.float32).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    z = d[m]
    P = np.column_stack([pts[:, 0] * z, pts[:, 1] * z, z])
    rng = np.random.default_rng(seed)
    left = np.ones(len(P), bool)
    layers = []
    thr = band_mm / 1000.0
    for _ in range(max_layers):
        idx = np.nonzero(left)[0]
        if len(idx) < min_frac * len(P):
            break
        inl = _ransac_plane(P[idx], thr, 300, rng)
        if inl is None or inl.sum() < min_frac * len(P):
            break
        sel = np.zeros(len(P), bool)
        sel[idx[inl]] = True
        for _ in range(2):
            n, c = _svd_plane(P[sel])
            sel = left & (np.abs((P - c) @ n) < thr)
        n, c = _svd_plane(P[sel])
        layers.append((float(abs(n @ c)), float(sel.mean()), sel, n))
        left &= ~sel
    layers.sort(key=lambda t: t[0])
    if not layers:
        return None, [], P
    return layers[0][3], [t[:3] for t in layers], P


def fit_plane(depth16, K, D, step=4, outlier_mm=15.0):
    """Mặt phẳng ván từ ảnh nền. Trả về [nx, ny, nz, d] (m), n hướng về camera."""
    _, layers, P = plane_layers(depth16, K, D, step)
    if not layers:
        return None
    nn, c = _svd_plane(P[layers[0][2]])
    return np.array([nn[0], nn[1], nn[2], -nn @ c])


def plane_basis(plane):
    """Hệ trục trên mặt ván: e1 theo hướng x ảnh chiếu lên mặt ván, e2 = n × e1, n hướng về camera."""
    n = plane[:3] / np.linalg.norm(plane[:3])
    e1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2, n


def local_height(P, z_m, bg_mm, n, d0):
    """Chiều cao (mm) từng điểm so với mặt ván NGAY DƯỚI nó (giữ tương thích cho targets.py)."""
    zb = np.asarray(bg_mm, np.float64) / 1000.0
    r = P / np.asarray(z_m, np.float64)[:, None]
    h = (zb - z_m) * (-(r @ n)) * 1000.0
    glob = (P @ n + d0) * 1000.0
    return np.where(zb > 0, h, glob)


def smooth_points(grid_mask, hgt, max_spread_mm, k=5):
    """Điểm nằm trên bề mặt liền: trong lân cận k x k, cao nhất - thấp nhất < max_spread_mm."""
    hi = np.full(grid_mask.shape, -1e6, np.float32)
    lo = np.full(grid_mask.shape, 1e6, np.float32)
    hi[grid_mask] = hgt
    lo[grid_mask] = hgt
    ker = _K5 if k == 5 else _rect_kernel(k)
    spread = cv2.dilate(hi, ker) - cv2.erode(lo, ker)
    return spread[grid_mask] < max_spread_mm


def trim_edge(grid_mask, sel, px=1):
    """Co cụm px điểm ảnh trên lưới ảnh với borderValue=0."""
    if px <= 0:
        return sel
    img = np.zeros(grid_mask.shape, np.uint8)
    img[grid_mask] = sel.astype(np.uint8)
    er = cv2.erode(img, _rect_kernel(2 * px + 1), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    out = er[grid_mask].astype(bool) & sel
    return out if int(out.sum()) >= 0.5 * int(sel.sum()) else sel


def largest_blob(grid_mask, sel):
    """Giữ lại cụm liền lớn nhất của các điểm được chọn trên lưới ảnh."""
    img = np.zeros(grid_mask.shape, np.uint8)
    img[grid_mask] = sel.astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(img, connectivity=8)
    if n <= 2:
        return sel
    big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return (lab[grid_mask] == big) & sel


def _keep_main_parts(mask_u8, n_sel, h_grid=None, min_frac=0.15, keep_tall_px=40, *, compact=False):
    """Loại bỏ đảo nhiễu tách rời nhỏ (< min_frac diện tích cụm chính) sau khi lọc bề mặt và gọt viền.

    Bảo toàn an toàn va chạm: luôn giữ các mảng tách rời có diện tích >= keep_tall_px và cao hơn bề mặt
    chính > 10 mm (vật nhiều tầng như nắp chai, hộp chồng, phần nhô cao) để không đo thiếu chiều cao H.
    """
    sl = None
    original_h = h_grid
    component_mask = mask_u8
    if compact:
        x, y, w, h = cv2.boundingRect(mask_u8)
        if not w or not h:
            return mask_u8, n_sel
        # A nearly full ROI gains little from a crop and would require
        # an additional full-size output allocation. Use legacy path.
        if w*h >= .7*mask_u8.size:
            return _keep_main_parts(mask_u8, n_sel, h_grid, min_frac, keep_tall_px)
        sl = np.s_[y:y+h, x:x+w]
        component_mask = mask_u8[sl]
        if h_grid is not None:
            h_grid = h_grid[sl]
    n_cc, lab, stats, _ = cv2.connectedComponentsWithStats(component_mask, connectivity=8)
    if n_cc <= 2:
        return mask_u8, n_sel
    areas = stats[1:, cv2.CC_STAT_AREA]
    main_idx = int(np.argmax(areas))
    if compact and np.count_nonzero(areas == areas[main_idx]) > 1:
        return _keep_main_parts(mask_u8, n_sel, original_h, min_frac, keep_tall_px)
    min_a = max(20, int(min_frac * int(areas[main_idx])))

    keep_ids = []
    main_h = None
    for cid in range(1, n_cc):
        a = int(areas[cid - 1])
        if a >= min_a:
            keep_ids.append(cid)
        elif h_grid is not None and a >= keep_tall_px:
            if main_h is None:
                main_h = _fast_median(h_grid[lab == (main_idx + 1)])
            if _fast_median(h_grid[lab == cid]) > main_h + 10.0:
                keep_ids.append(cid)

    if len(keep_ids) == (n_cc - 1) or not keep_ids:
        return mask_u8, n_sel
    if compact:
        lut = np.zeros(n_cc, np.uint8)
        lut[keep_ids] = 1
        out = lut[lab]
    else:
        out = (lab == keep_ids[0]).astype(np.uint8) if len(keep_ids) == 1 else np.isin(lab, keep_ids).astype(np.uint8)
    n_out = int(cv2.countNonZero(out))
    if n_out < 20:
        return mask_u8, n_sel
    if sl is not None:
        full = np.zeros_like(mask_u8)
        full[sl] = out
        out = full
    return out, n_out


def _drop_guard_residue(sel_u8, n_sel, h_grid, guard, tol_mm, min_out_frac=0.3):
    """Bỏ điểm trong vùng sát robot (guard) có chiều cao lệch khỏi dải [p2, p98] của phần nằm ngoài vùng quá tol_mm.
    Chỉ áp dụng khi phần ngoài vùng đủ lớn (>= min_out_frac); cụm gần như nằm hết trong vùng thì để nguyên (bộ lọc
    phần sót của Tracker xử lý)."""
    sel = sel_u8.view(bool)
    nz = sel & guard
    if not nz.any():
        return sel_u8, n_sel
    out_m = sel & ~guard
    n_out = int(np.count_nonzero(out_m))
    if n_out < max(20, int(min_out_frac * n_sel)):
        return sel_u8, n_sel
    lo_h, hi_h = np.percentile(h_grid[out_m], (2.0, 98.0))
    hz = h_grid
    bad = nz & ((hz > hi_h + tol_mm) | (hz < lo_h - tol_mm))
    if not bad.any():
        return sel_u8, n_sel
    keep = (sel & ~bad).astype(np.uint8)
    return keep, int(cv2.countNonZero(keep))


def _project_box_px(center_cam, R_cam, size_mm, K, D):
    """Chiếu 4 góc mặt trên + 4 góc mặt đáy của khối hộp 3D lên ảnh màu."""
    L, W, H = (float(v) for v in size_mm)
    dl, ds, n = R_cam[:, 0], R_cam[:, 1], R_cam[:, 2]
    top_c = center_cam + n * (H / 2000.0)
    base = center_cam - n * (H / 2000.0)
    corners = [
        sx * (L / 2000.0) * dl + sy * (W / 2000.0) * ds
        for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))
    ]
    pts3 = np.array([top_c + c for c in corners] + [base + c for c in corners], dtype=np.float64)
    pix, _ = cv2.projectPoints(pts3.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, D)
    pix = pix.reshape(-1, 2).tolist()
    return pix[:4], pix[4:]


# ----------------------------------------------------------------------------- phát hiện
@dataclass
class DetectParams:
    min_height_mm: float = 8.0
    k_sigma: float = 5.0
    min_area_mm2: float = 150.0
    min_width_mm: float = 10.0
    open_px: int = 3
    close_px: int = 7
    top_tol_mm: float = 4.0
    top_tol_rel: float = 0.05
    top_tol_max_mm: float = 6.0
    top_support: float = 0.005
    top_min_px: int = 40
    smooth_mm: float = 12.0
    edge_px: int = 4
    trim_px: int = 1
    edge_min_hole_px: int = 1500
    # Vùng sát mặt nạ loại trừ (thân robot / vật gắp), nới guard_px: điểm ở đó mà cao/thấp hơn dải chiều cao phần
    # vật nằm ngoài vùng quá guard_mm là phần sót của thân robot dính vào vật -> bỏ (không làm vật cao/rộng ra).
    guard_px: int = 40
    guard_mm: float = 10.0


@dataclass
class Obstacle:
    """Vật cản: khối hộp bao xoay theo mặt ván + vận tốc 3D và tốc độ nở cạnh (hệ quang học ảnh màu)."""
    center_cam: np.ndarray        # tâm khối (giữa đáy và đỉnh), hệ quang học ảnh màu, m
    top_center_cam: np.ndarray    # tâm mặt trên của khối, m
    size_mm: tuple                # (dài, rộng, cao) của khối bao
    yaw_rad: float                # góc cạnh dài so với trục e1 của mặt ván
    R_cam: np.ndarray             # cột: cạnh dài, cạnh ngắn, pháp tuyến ván (hướng lên)
    area_px: int
    touches_edge: bool            # chạm mép vùng có độ sâu: có thể chỉ thấy một phần vật
    poly_px: list                 # 4 góc mặt trên của khối, chiếu lên ảnh màu
    foot_px: list = None          # 4 góc mặt đáy (trên mặt ván), chiếu lên ảnh màu
    kind: str = "vat_can"
    vel_cam: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))       # m/s, hệ camera
    vel_std_mps: float = 0.0      # độ lệch chuẩn vận tốc ước lượng từ CV-KF (m/s)
    size_vel_mps: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))  # d(L,W,H)/dt (m/s)
    omega_rad_s: float = 0.0      # vận tốc góc xoay quanh pháp tuyến (rad/s)
    is_moving: bool = False
    age_s: float = 0.0
    occluded: bool = False        # đang bị thân robot che: giữ nguyên khối bao cuối cùng nhìn thấy rõ

    def to_dict(self):
        v = np.asarray(self.vel_cam, float)
        sv = np.asarray(self.size_vel_mps, float)
        spd = float(np.linalg.norm(v))
        return {
            "kind": self.kind,
            "center_cam_m": [round(float(x), 4) for x in self.center_cam],
            "top_center_cam_m": [round(float(x), 4) for x in self.top_center_cam],
            "size_mm": [round(float(x), 1) for x in self.size_mm],
            "yaw_deg": round(float(np.degrees(self.yaw_rad)), 1),
            "R_cam": [[round(float(x), 5) for x in r] for r in self.R_cam],
            "area_px": self.area_px,
            "touches_edge": self.touches_edge,
            "poly_px": [[int(round(u)), int(round(v_))] for u, v_ in (self.poly_px or [])],
            "foot_px": [[int(round(u)), int(round(v_))] for u, v_ in (self.foot_px or [])],
            "vel_cam_mps": [round(float(x), 4) for x in v],
            "speed_mps": round(spd, 4),
            "vel_std_mps": round(float(self.vel_std_mps), 4),
            "size_vel_mps": [round(float(x), 4) for x in sv],
            "omega_deg_s": round(float(np.degrees(self.omega_rad_s)), 1),
            "is_moving": bool(self.is_moving),
            "age_s": round(float(self.age_s), 2),
            "occluded": bool(self.occluded),
        }


class ObstacleDetector:
    def __init__(self, bg: Background, params: DetectParams = None, workspace_mask=None, *, compact=False, reliable=False):
        self.reliable = reliable
        self.compact = compact
        self.bg = bg
        self.p = params or DetectParams()
        self.rx, self.ry = pixel_rays(bg.depth.shape, bg.K, bg.D)
        if bg.plane is None:
            raise ValueError("ảnh nền chưa có mặt phẳng ván")
        self.workspace = None if workspace_mask is None else np.asarray(workspace_mask, bool)
        self._bg0 = bg                       # ảnh nền gốc (đã vá vùng mù nếu có), chưa dịch
        self.shift = 0.0                     # phần dịch 1/z đang áp vào self.bg
        self.align = None                    # OffsetEstimator so ảnh đang chạy với ảnh nền gốc
        self._heal_n = None
        self._t_align = self._t_heal = None
        self.n_healed = 0
        self.edge_zone = None
        self._full_mask = np.zeros(bg.depth.shape, np.uint8)
        self._roi = None
        self._roi_pad = 0
        self._bg_thresh_roi = None
        self._thresh_key = None
        self._build_maps()
        self.last_mask = None

    def _build_maps(self):
        """Tính sẵn các bản đồ chiếu tĩnh từ self.bg (gọi lại khi ảnh nền được dịch hoặc vá)."""
        bg = self.bg
        self.e1, self.e2, self.n = plane_basis(bg.plane)
        self.d0 = float(bg.plane[3])
        d0_mm = np.float32(self.d0 * 1000.0)
        n_32 = self.n.astype(np.float32)
        e1_32 = self.e1.astype(np.float32)
        e2_32 = self.e2.astype(np.float32)
        self._neg_rn = (-(self.rx * n_32[0] + self.ry * n_32[1] + n_32[2])).astype(np.float32)
        self._re1 = (self.rx * e1_32[0] + self.ry * e1_32[1] + e1_32[2]).astype(np.float32)
        self._re2 = (self.rx * e2_32[0] + self.ry * e2_32[1] + e2_32[2]).astype(np.float32)
        bg_pos = bg.depth > 0
        self._bg_h0 = np.where(bg_pos, bg.depth.astype(np.float32) * self._neg_rn, d0_mm).astype(np.float32)
        self._bg_s0 = np.where(bg_pos, (-0.001) * self._bg_h0, np.float32(-self.d0)).astype(np.float32)

        self.base_valid = bg_pos if self.workspace is None else (bg_pos & self.workspace)
        ys, xs = np.nonzero(self.base_valid)
        self._valid_bounds = (int(ys.min()), int(ys.max()) + 1, int(xs.min()), int(xs.max()) + 1) if ys.size else None
        self._build_edge_zone()
        self._setup_roi(max(int(self.p.open_px), int(self.p.close_px), 11, self._roi_pad))

    # ------------------------------------------------------------------ giữ ảnh nền khớp với camera
    def track_background(self, depth16, t_now, exclude=None, align_s=1.0, heal_s=0.33, heal_n=10):
        """Gọi mỗi khung trước detect(). (1) Mỗi align_s giây so mặt ván đang thấy với ảnh nền, dịch ảnh nền theo độ trôi.
        (2) Vá vùng mù: điểm lúc chụp nền bị robot che mà nay thấy đúng mặt ván heal_n lần liền thì nhận làm nền.
        Trả về True nếu ảnh nền vừa đổi (Tracker cần set_camera lại)."""
        changed = False
        if self.align is None:
            ref = background_reference(self._bg0.depth, self._bg0.plane, (self.rx, self.ry), self.workspace)
            self.align = OffsetEstimator(ref, max_abs=0.025, snap_n=2) if ref is not None else False
        # cả mặt ván lệch bậc (vd. depth_filter vừa bù trôi lần đầu): so lại ngay trong khung này, nếu không thì cả ván thành vật
        # cản. Vật / robot che quá nửa ván cũng làm moved() báo động, khi đó phép so đầy đủ vẫn ra đúng mặt ván (~1 ms).
        jump = bool(self.align) and self.align.moved(depth16)
        if self.align and (jump or self._t_align is None or t_now - self._t_align >= align_s or t_now < self._t_align):
            self._t_align = t_now
            changed |= self._realign(depth16, exclude, jump)
        if heal_n > 0 and (self._t_heal is None or t_now - self._t_heal >= heal_s or t_now < self._t_heal):
            self._t_heal = t_now
            changed |= self._heal(depth16, exclude, int(heal_n))
        return changed

    def _realign(self, depth16, exclude=None, jump=False):
        d = depth16
        if exclude is not None:
            d = np.where(exclude, 0, depth16).astype(np.uint16)
        v = self.align.update(d)
        if jump and self.align.n_bad == 0 and v is not None and abs(self.align.last - v) > self.align.snap:
            v = self.align.value = self.align.last
        if v is None or abs(v - self.shift) < 0.0008:           # < 0.4 mm ở 0.7 m
            return False
        self.shift = float(v)
        self.bg = self._bg0.shifted(self.shift)
        self._build_maps()
        return True

    def _heal(self, depth16, exclude, need):
        bg = self.bg
        if self._heal_n is None:
            b = bg.blind_mask((self.rx, self.ry))
            if self.workspace is not None:
                b &= self.workspace
            self._blind = b
            self._heal_n = np.zeros(b.shape, np.uint8)
            self._zp = None
        if not self._blind.any():
            return False
        if self._zp is None or self._zp[0] != self.shift:
            self._zp = (self.shift, bg.plane_depth_mm((self.rx, self.ry)))
        near = self._blind & (depth16 > 0) & (np.abs(depth16.astype(np.float32) - self._zp[1]) < 4.0)
        if exclude is not None:
            near &= ~exclude
        self._heal_n = np.where(near, np.minimum(self._heal_n, 250) + 1, 0).astype(np.uint8)
        done = self._heal_n >= need
        if int(np.count_nonzero(done)) < 60:
            return False
        d0 = shift_depth(depth16, -self.shift)                    # về hệ của ảnh nền gốc
        depth = np.where(done, d0, self._bg0.depth).astype(np.uint16)
        sig = np.where(done, np.maximum(1.5, float(np.median(self._bg0.sigma[self._bg0.depth > 0]))), self._bg0.sigma)
        self._bg0 = Background(depth, sig.astype(np.float32), self._bg0.K, self._bg0.D, self._bg0.plane, self._bg0.meta)
        self.bg = self._bg0 if self.shift == 0.0 else self._bg0.shifted(self.shift)
        self._blind &= ~done
        self._heal_n[done] = 0
        self.n_healed += int(np.count_nonzero(done))
        self._build_maps()
        return True

    def blind_pct(self):
        """% vùng ván (trong vùng làm việc) mà ảnh nền chưa thấy được mặt ván."""
        b = self._blind if self._heal_n is not None else self.bg.blind_mask((self.rx, self.ry))
        ws = self.workspace if self.workspace is not None else np.ones(b.shape, bool)
        return 100.0 * float(np.count_nonzero(b & ws)) / max(int(np.count_nonzero(ws)), 1)

    def empty_patch(self, depth16, sl, tol_mm=5):
        """Trong khung cắt sl: điểm đo được độ sâu và ở đó là mặt nền trống (không có gì nhô lên)."""
        d, b = depth16[sl], self.bg.depth[sl]
        return (d > 0) & (b > 0) & (d.astype(np.int32) + int(tol_mm) >= b)

    def _build_edge_zone(self):
        """Dựng vùng rìa tiếp giáp miền mất độ sâu (gọi lại khi đổi edge_px / edge_min_hole_px)."""
        inv = (~self.base_valid).astype(np.uint8)
        _, lab_h, st_h, _ = cv2.connectedComponentsWithStats(inv, connectivity=8)
        small = np.nonzero(st_h[:, cv2.CC_STAT_AREA] < int(self.p.edge_min_hole_px))[0]
        small = small[small > 0]
        if len(small):
            inv[np.isin(lab_h, small)] = 0
        inv[0, :] = inv[-1, :] = inv[:, 0] = inv[:, -1] = 1
        ep = max(1, int(self.p.edge_px))
        self.edge_zone = cv2.dilate(inv, _rect_kernel(2 * ep + 1)).astype(bool)

    def _setup_roi(self, pad):
        """Tính khung cắt có đệm biên >= pad để morphologyEx khớp từng bit với xử lý toàn khung."""
        self._full_mask.fill(0)
        self._roi_pad = int(pad)
        if self._valid_bounds is None:
            self._roi = None
        else:
            h_img, w_img = self.bg.depth.shape
            by0, by1, bx0, bx1 = self._valid_bounds
            self._roi = (max(0, by0 - pad), min(h_img, by1 + pad), max(0, bx0 - pad), min(w_img, bx1 + pad))
        self._thresh_key = None
        self._build_thresh()

    def _build_thresh(self):
        """Với bg, d là uint16: (bg - d > thr) <=> (d < ceil(bg - thr)) trên vùng base_valid."""
        if self._roi is None:
            self._bg_thresh_roi = np.zeros((0, 0), np.uint16)
            self._thresh_key = (self.p.min_height_mm, self.p.k_sigma)
            return
        y0, y1, x0, x1 = self._roi
        sl = (slice(y0, y1), slice(x0, x1))
        thr = np.maximum(self.p.min_height_mm, self.p.k_sigma * self.bg.sigma[sl])
        lim = np.ceil(self.bg.depth[sl].astype(np.float32) - thr)
        lim = np.where(self.base_valid[sl] & (lim > 0.0), np.clip(lim, 0.0, 65535.0), 0.0)
        self._bg_thresh_roi = np.ascontiguousarray(lim, dtype=np.uint16)
        self._thresh_key = (self.p.min_height_mm, self.p.k_sigma)

    def _candidate_mask_roi(self, depth16, exclude=None):
        """Tính mặt nạ ứng viên trên ROI đã đệm biên bằng OpenCV uint16/uint8 SIMD."""
        if depth16.shape != self.bg.depth.shape:
            raise ValueError(f"cỡ ảnh độ sâu {depth16.shape} khác ảnh nền {self.bg.depth.shape}")
        need_pad = max(int(self.p.open_px), int(self.p.close_px))
        if need_pad > self._roi_pad:
            self._setup_roi(need_pad)
        if self._roi is None:
            return None
        if (self.p.min_height_mm, self.p.k_sigma) != self._thresh_key:
            self._build_thresh()
        y0, y1, x0, x1 = self._roi
        d_roi = depth16[y0:y1, x0:x1]
        if d_roi.dtype != np.uint16:
            d_roi = d_roi.astype(np.uint16, copy=False)
        valid = cv2.compare(d_roi, 0, cv2.CMP_GT)
        higher = cv2.compare(d_roi, self._bg_thresh_roi, cv2.CMP_LT)
        m = cv2.bitwise_and(valid, higher)
        if exclude is not None:
            ex_roi = exclude[y0:y1, x0:x1]
            ex_u8 = ex_roi.view(np.uint8) if ex_roi.dtype == bool else ex_roi.astype(np.uint8, copy=False)
            m = cv2.bitwise_and(m, cv2.compare(ex_u8, 0, cv2.CMP_EQ))
        if self.p.open_px > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, _rect_kernel(int(self.p.open_px)))
        if self.p.close_px > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, _rect_kernel(int(self.p.close_px)))
        if self.reliable:
            # Closing may bridge a narrow, measured floor gap or refill a robot cut.
            # Missing depth alone is not evidence of free space.
            sl = (slice(y0, y1), slice(x0, x1))
            blocked = ~self.base_valid[sl] | self.empty_patch(depth16, sl)
            if exclude is not None:
                blocked |= ex_roi != 0
            m[blocked] = 0
        return m

    def candidates(self, depth16, exclude=None):
        """Giữ tương thích ngược cho mã ngoài cần mặt nạ đầy đủ và bản đồ chiều cao thô h."""
        depth16 = np.asarray(depth16, np.uint16)
        m_roi = self._candidate_mask_roi(depth16, exclude)
        full = np.zeros(depth16.shape, np.uint8)
        if m_roi is not None:
            y0, y1, x0, x1 = self._roi
            full[y0:y1, x0:x1] = m_roi
        h = (self.bg.depth.astype(np.int32) - depth16.astype(np.int32)).astype(np.float32)
        return full, h

    def detect(self, depth16, exclude=None, project=True):
        """exclude: mặt nạ bool/uint8 các vùng bỏ qua (vật gắp YOLO, thân robot).
        project=False bỏ qua bước chiếu 2D khi Tracker phía sau sẽ tự chiếu lại sau khi lọc.
        """
        depth16 = np.asarray(depth16, np.uint16)
        m_roi = self._candidate_mask_roi(depth16, exclude)
        if m_roi is None:
            self._full_mask.fill(0)
            self.last_mask = self._full_mask
            return []
        y0, y1, x0, x1 = self._roi
        self._full_mask[y0:y1, x0:x1] = m_roi
        self.last_mask = self._full_mask
        if not cv2.countNonZero(m_roi):
            return []

        n_lab, lab, stats, _ = cv2.connectedComponentsWithStats(m_roi, connectivity=8)
        out = []
        guard = None
        if exclude is not None and int(self.p.guard_px) > 0:
            ex_u8 = np.asarray(exclude).astype(np.uint8, copy=False)
            if cv2.countNonZero(ex_u8):
                guard = cv2.dilate(ex_u8, _rect_kernel(2 * int(self.p.guard_px) + 1)).view(bool)  # tách trục, nhanh
        fx = float(self.bg.K[0, 0])
        min_h_keep = max(self.p.min_height_mm * 0.5, 3.0)
        trim_px = int(self.p.trim_px)
        trim_ker = _rect_kernel(2 * trim_px + 1) if trim_px > 0 else None
        by0, by1, bx0, bx1 = self._valid_bounds

        for i in range(1, n_lab):
            rx, ry, w, hh, area = stats[i]
            if area < 30:
                continue
            gx, gy = rx + x0, ry + y0
            sl = (slice(gy, gy + hh), slice(gx, gx + w))
            comp = lab[ry:ry + hh, rx:rx + w] == i
            d_roi = depth16[sl]
            ok = comp & (d_roi > 0)
            n_ok = int(np.count_nonzero(ok))
            if n_ok < 30:
                continue

            # 1 phép tính vector ra thẳng chiều cao cục bộ trên khung cắt (tự động xử lý cả điểm bg == 0)
            d_f = d_roi.astype(np.float32)
            h_grid = self._bg_h0[sl] - d_f * self._neg_rn[sl]

            h_ok = h_grid[ok]
            k90 = max(0, min(n_ok - 1, int(0.9 * (n_ok - 1))))
            if float(np.partition(h_ok, k90)[k90]) < self.p.min_height_mm:
                continue

            # Lọc bề mặt liền trên lưới 2D (loại biên nhảy bậc và thành đứng quá dốc)
            hi = h_grid.copy()
            lo = h_grid.copy()
            not_ok = ~ok
            hi[not_ok] = -1e6
            lo[not_ok] = 1e6
            spread = cv2.dilate(hi, _K5) - cv2.erode(lo, _K5)
            keep_mask = ok & (h_grid > min_h_keep) & (spread < self.p.smooth_mm)
            n_keep = int(np.count_nonzero(keep_mask))
            if n_keep < 20:
                continue

            # Gọt viền tiếp giáp nền (giữ nguyên các cạnh chạm mép vùng làm việc/khung ảnh)
            keep_u8 = keep_mask.view(np.uint8)
            trimmed = False
            if trim_ker is not None:
                p = trim_px
                pad_u8 = np.zeros((hh + 2 * p, w + 2 * p), dtype=np.uint8)
                pad_u8[p:p + hh, p:p + w] = keep_u8
                if gx <= bx0:
                    pad_u8[p:p + hh, :p] = keep_u8[:, 0:1]
                if gx + w >= bx1:
                    pad_u8[p:p + hh, p + w:] = keep_u8[:, -1:]
                if gy <= by0:
                    pad_u8[:p, :] = pad_u8[p:p + 1, :]
                if gy + hh >= by1:
                    pad_u8[p + hh:, :] = pad_u8[p + hh - 1:p + hh, :]
                er_u8 = cv2.erode(pad_u8, trim_ker)[p:p + hh, p:p + w]
                n_er = int(cv2.countNonZero(er_u8))
                if n_er >= 0.5 * n_keep and n_er >= 20:
                    sel_u8, n_sel, trimmed = er_u8, n_er, True
                else:
                    sel_u8, n_sel = keep_u8, n_keep
            else:
                sel_u8, n_sel = keep_u8, n_keep

            # Xóa đảo nhiễu tách rời nhỏ bên cạnh bề mặt chính (vẫn giữ tầng/phần nhô cao hơn > 10 mm)
            sel_u8, n_sel = _keep_main_parts(sel_u8, n_sel, h_grid=h_grid, keep_tall_px=int(self.p.top_min_px), compact=self.compact)
            sel_mask = sel_u8.view(bool)
            if guard is not None:
                sel_u8, n_sel = _drop_guard_residue(sel_u8, n_sel, h_grid, guard[sl], float(self.p.guard_mm))
                sel_mask = sel_u8.view(bool)

            # Ước lượng chiều cao H trên vùng lõi sạch
            hv = h_grid[sel_mask]
            rank_top = min(
                max(1, int(0.20 * n_sel)),
                max(int(self.p.top_min_px), int(self.p.top_support * n_sel)),
            )
            kth = max(0, n_sel - 1 - rank_top)
            hv.partition(kth)
            Hmax = float(hv[kth])
            tol_top = max(self.p.top_tol_mm, min(self.p.top_tol_rel * Hmax, self.p.top_tol_max_mm))
            band = hv[hv > (Hmax - tol_top)]
            H = _fast_median(band) if band.size >= 10 else Hmax

            # Lấy mẫu đều để tính s0 và độ sâu trung vị (sai số < 0.05 mm)
            step_s = max(1, n_sel // 512)
            pad = 0.0
            if trimmed:
                z_med_m = _fast_median(d_roi[sel_mask][::step_s]) * 0.001
                pad = 2.0 * trim_px * z_med_m / fx * 1000.0

            # Chỉ chiếu đường viền cụm sang mặt ván cho cv2.minAreaRect (~10-20x ít điểm hơn)
            if n_sel > 256:
                inner = cv2.erode(sel_u8, _K3, borderType=cv2.BORDER_CONSTANT, borderValue=0)
                iy, ix = np.nonzero(cv2.subtract(sel_u8, inner))
                if iy.size < 16:
                    iy, ix = np.nonzero(sel_mask)
            else:
                iy, ix = np.nonzero(sel_mask)

            d_bdr = d_f[iy, ix]
            uv = np.empty((iy.size, 2), dtype=np.float32)
            uv[:, 0] = d_bdr * self._re1[sl][iy, ix]
            uv[:, 1] = d_bdr * self._re2[sl][iy, ix]
            (cx, cy), (a, b), ang = cv2.minAreaRect(uv)
            L, W = (a, b) if a >= b else (b, a)
            L, W = float(L + pad), float(W + pad)
            if W < self.p.min_width_mm or L * W < self.p.min_area_mm2:
                continue
            if not trimmed and H > 120.0 and W < 2.0 * self.p.min_width_mm:
                continue

            yaw = math.radians(ang if a >= b else ang + 90.0)
            yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
            dl = math.cos(yaw) * self.e1 + math.sin(yaw) * self.e2
            ds = np.cross(self.n, dl)
            s0 = _fast_median(self._bg_s0[sl][sel_mask][::step_s])
            base = (cx * 0.001) * self.e1 + (cy * 0.001) * self.e2 + s0 * self.n
            center = base + self.n * (H / 2000.0)
            top_c = base + self.n * (H / 1000.0)
            R_cam = np.column_stack([dl, ds, self.n])
            if project:
                poly_px, foot_px = _project_box_px(center, R_cam, (L, W, H), self.bg.K, self.bg.D)
            else:
                poly_px, foot_px = None, None
            touches = bool(self.edge_zone[sl][comp].any())
            out.append(Obstacle(center, top_c, (L, W, H), yaw, R_cam, int(area), touches, poly_px, foot_px))
        out.sort(key=lambda o: -o.area_px)
        return out


# ----------------------------------------------------------------------------- theo dõi & ước lượng vận tốc (IAE CV-KF)
def _wrap_half_pi(ang):
    """Đưa hiệu góc của hình hộp đối xứng 180° về [-pi/2, pi/2)."""
    return (ang + math.pi / 2.0) % math.pi - math.pi / 2.0


def _rot_around_n(R_cam, d_rad):
    """Xoay cột 0, 1 của R_cam quanh cột 2 (pháp tuyến n) một góc d_rad."""
    c, s = math.cos(d_rad), math.sin(d_rad)
    dl = c * R_cam[:, 0] + s * R_cam[:, 1]
    ds = -s * R_cam[:, 0] + c * R_cam[:, 1]
    return np.column_stack([dl, ds, R_cam[:, 2]])


def _resolve_conflicts(pairs, matched, used, max_cost):
    """Repair contested one-to-one assignments within existing distance gates.

    Consider a single displacement or swap. A contested observation can go
    to an unmatched track only if its current owner has a compatible free
    alternative. Never displace a track to a poor fit to increase counts.
    """
    if len(pairs) > 128:
        return 0
    edges = {}
    owners = {oi: ti for ti, oi in matched.items()}
    for cost, ti, oi in pairs:
        if cost <= max_cost:
            edges.setdefault(ti, {})[oi] = cost
    repairs = 0
    for ti, candidates in edges.items():
        prev = matched.get(ti)
        best = None
        for oi, cost in candidates.items():
            other = owners.get(oi)
            if other is None or other == ti or other not in edges:
                continue
            current = edges[other].get(oi)
            if current is None:
                continue
            for alt, second in edges[other].items():
                if (prev is None and alt in used) or (prev is not None and alt != prev):
                    continue
                delta = cost + second - current - candidates.get(prev, max_cost)
                if delta < -1e-9:
                    proposal = (delta, oi, other, alt)
                    if best is None or proposal < best:
                        best = proposal
        if best is not None:
            _, oi, other, alt = best
            matched[ti], matched[other] = oi, alt
            owners[oi], owners[alt] = ti, other
            used.add(alt)
            repairs += 1
    return repairs


def _clean_repair_pairs(pairs, matched, tracks, occ, near_frac, contam_frac):
    """Restrict repairs to components not involved with robot occlusion."""
    def clean(oi):
        return near_frac is None or near_frac[oi] < contam_frac
    eligible = {ti for ti, tr in enumerate(tracks) if ti not in occ
                and not tr["obs"].occluded and (ti not in matched or clean(matched[ti]))}
    protected = {oi for ti, oi in matched.items() if ti not in eligible}
    return [(c, ti, oi) for c, ti, oi in pairs if ti in eligible and oi not in protected and clean(oi)]


def _edge_extent_evidence(raw, previous_R, previous_size, raw_delta):
    """Projected footprint half-width change along observed translation.
    In metres. Rotation can also change support; it is not evidence of clipping.
    Return None for uninformative/rotating measurements.
    """
    disp = float(np.linalg.norm(raw_delta))
    if disp < .005 or previous_R is None or previous_size is None:
        return None
    direction = raw_delta / disp
    if abs(float(direction @ raw.R_cam[:, 2])) > .2:
        return None
    # OBB axes have sign and 90-degree symmetry. Require aligned long/short axes
    # up to that symmetry; a changing yaw is not identifiable as clipping.
    alignment = np.abs(previous_R[:, :2].T @ raw.R_cam[:, :2])
    if float(np.min(np.max(alignment, axis=0))) < .98:
        return None
    old = float(np.abs(direction @ previous_R[:, :2]) @ np.asarray(previous_size[:2])) * .0005
    new = float(np.abs(direction @ raw.R_cam[:, :2]) @ np.asarray(raw.size_mm[:2])) * .0005
    change = abs(new - old)
    return disp, change


class Tracker:
    """Theo dõi đa vật cản bằng CV-KF 3D thích nghi trên tâm đáy (base) + ổn định đồng bộ L, W, H, yaw.

    - CV-KF theo dõi tâm đáy (base = center - n*H/2) để nhiễu chiều cao không rò vào vận tốc 3D.
    - L, W, H qua lọc trung vị trượt (h_median_win) + vùng chết + EMA đối xứng; tốc độ nở cạnh size_vel_mps
      tính từ bộ trung vị đã lọc (không tạo xung giả từ 1 khung nhiễu).
    - Dựng lại R_cam đồng bộ với yaw đã lọc (kèm vùng chết góc < 1.5° khi đứng yên) và hoán đổi nguyên tử L >= W.
    - Ngắt đà nhanh (dập cả v, p01 và sv) sau 2 khung đứng yên liên tiếp.
    """

    def __init__(self, match_m=0.03, confirm=3, hold=5, alpha=0.3,
                 default_dt=0.1, max_speed_mps=2.0, q_acc=0.8, r_pos=0.003,
                 v_deadband=0.03, k_vel_sig=1.5, move_disp_m=0.012,
                 confirm_moving=None, miss_vel_decay=0.85, r_edge_mult=1.5,
                 K=None, D=None, basis=None,
                 h_median_win=3, h_deadband_mm=2.5, h_alpha=0.30,
                 occ_frac=0.03, occ_hold_s=60.0, occ_grow_mm=15.0, occ_absorb_mm=20.0,
                 free_frac=0.01, resid_px=25, resid_frac=0.6, occ_hold_frac=0.5, contam_frac=0.02,
                 hold_s=0.3, free_s=0.2, empty_frac=0.15, e0_win_s=1.0, ring_px=6,
                 occ_hold_moving_s=5.0, whole_frac=0.85, local_dilation=False, reassociate=False, robust=False, efficient=False, coherent=False, reliable=False, recovery=False, guarded=False, adaptive=False, lifecycle=False):
        self.recovery = recovery and reliable and coherent and efficient and robust and reassociate
        self.guarded = guarded and self.recovery
        self.adaptive = adaptive and self.guarded
        self.lifecycle = lifecycle and self.adaptive
        self.clear_expired = self.tentative_suppressed = 0
        self.reliable = reliable
        self._retired = deque(maxlen=32)
        self.restored = 0
        self.reassociate = reassociate
        self.robust = robust and reassociate
        self.efficient = efficient
        self._edge_shape = efficient and self.robust
        self._coherent = coherent and self._edge_shape
        self.edge_coherent_updates = 0
        self._projection_cache = None
        self.edge_shape_updates = 0
        self.interior_updates = self.edge_updates = self.shape_conflicts = 0
        self.repairs = 0
        self.local_dilation = local_dilation
        self.match = float(match_m)
        # Che khuất bởi thân robot (cần mặt nạ robot):
        #  - Track chỉ được GIỮ khi bị che nếu đã "xác nhận tự do": từng được thấy với mặt nạ robot có mặt mà khối
        #    bao chạm mặt nạ < free_frac, đủ `confirm` khung. Bóng ma của chính robot (camera chạy trước MoveIt,
        #    mặt nạ trễ khi robot chạy) luôn dính vào robot nên không bao giờ đạt -> hết hạn bình thường.
        #    (Không dùng độ sâu đo được: thân robot đen, ở gần camera nên phần lớn không có độ sâu.)
        #  - Track đã xác nhận mà khối bao chạm mặt nạ >= occ_frac: KHÓA kích thước/vị trí (phần thấy dở dang
        #    không làm co dần), không tính miss, tối đa occ_hold_s từ lần thấy rõ cuối; chỉ cập nhật nếu phát hiện
        #    to hơn rõ rệt (occ_grow_mm).
        #  - Phát hiện mà >= resid_frac MẶT TRÊN nằm trong mặt nạ nở resid_px: là phần sót của thân robot
        #    (mép thân lệch mặt nạ do TF/hiệu chuẩn) -> bỏ.
        #  - Mảnh vụn của vật đang bị che (đáy trong khối đang giữ + occ_absorb_mm) -> gộp, không sinh track mới.
        self.occ_frac = float(occ_frac)
        self.occ_hold_s = float(occ_hold_s)
        #  - Track đã xác nhận ĐANG CHUYỂN ĐỘNG mà khối bao chạm mặt nạ và không còn được thấy trọn (cỡ phát hiện < whole_frac cỡ lúc
        #    thấy rõ): _coast_hidden, tối đa occ_hold_moving_s từ lần thấy rõ cuối.
        self.occ_hold_moving_s = float(occ_hold_moving_s)
        self.whole_frac = float(whole_frac)
        self.occ_grow_mm = float(occ_grow_mm)
        self.occ_absorb_mm = float(occ_absorb_mm)
        self.free_frac = float(free_frac)
        self.resid_px = int(resid_px)
        self.resid_frac = float(resid_frac)
        # Không còn phát hiện khớp mà robot che < occ_hold_frac khối bao: phần lớn khối đang nhìn thấy được và ở đó
        # trống -> vật đã bị lấy đi, đếm hết hạn bình thường (không chờ robot rời hẳn khỏi khối bao).
        self.occ_hold_frac = float(occ_hold_frac)
        # Phát hiện khớp với track đã xác nhận mà TO HƠN rõ rệt (occ_grow_mm) trong khi khối bao của nó chạm mặt nạ
        # robot nở resid_px >= contam_frac: phần lớn là thân robot (mặt nạ trễ khi robot lướt qua) dính vào vật ->
        # KHÔNG nhận kích thước mới, giữ nguyên khối cũ; nhận lại khi robot đã rời xa.
        self.contam_frac = float(contam_frac)
        # Thời gian tính bằng GIÂY bên cạnh số khung, để hành vi không đổi theo tốc độ khung (10 fps: 5 khung = 0.5 s, 30 fps
        # chỉ còn 0.17 s). Track mất phát hiện chỉ bị xóa khi quá CẢ hold khung lẫn hold_s; xác nhận tự do cần CẢ confirm khung
        # lẫn free_s.
        self.hold_s = float(hold_s)
        self.free_s = float(free_s)
        # Bằng chứng trống: khối đang giữ mà phần KHÔNG bị robot che lại thấy rõ mặt nền trống nhiều hơn lúc xác nhận quá
        # empty_frac diện tích khối -> khối đó sai (vd. phình theo tay người lúc đặt vật) hoặc vật đã bị lấy đi -> thôi giữ.
        # So theo SỐ ĐIỂM so với lúc xác nhận, nên vật lõm / chữ L (khối bao vốn có chỗ trống) vẫn được giữ đúng.
        # Mốc "lúc xác nhận" (e0) là GIÁ TRỊ NHỎ NHẤT trong e0_win_s giây thấy rõ gần nhất, không phải của một khung: đúng khung tay
        # vừa rút ra thì khối còn phình mà bên trong đã trống, lấy khung đó làm mốc là khối kẹt tới occ_hold_s (thử máy 25/12).
        self.empty_frac = float(empty_frac)
        self.e0_win_s = float(e0_win_s)
        self.ring_px = int(ring_px)               # bề rộng viền mất độ sâu quanh vật (px ảnh đang chạy)
        self.confirm = int(confirm)
        self.confirm_moving = int(confirm_moving) if confirm_moving is not None else int(confirm)
        self.hold = int(hold)
        self.alpha = float(alpha)
        self.default_dt = float(default_dt)
        self.max_speed = float(max_speed_mps)
        self.q2 = float(q_acc) ** 2
        self.r_pos = float(r_pos)
        self.v_deadband = float(v_deadband)
        self.k_vel_sig = float(k_vel_sig)
        self.move_disp = float(move_disp_m)
        self.miss_vel_decay = float(miss_vel_decay)
        self.r_edge_mult = float(r_edge_mult)
        self.h_median_win = max(1, int(h_median_win))
        self.h_deadband_mm = max(0.0, float(h_deadband_mm))
        self.h_alpha = float(min(max(h_alpha, 0.05), 1.0))
        self.K = None if K is None else np.asarray(K, float)
        self.D = None if D is None else np.asarray(D, float)
        self.basis = basis
        self.tracks = []
        self.next_id = 1
        self._clock = 0.0
        self._last_t = None

    def set_camera(self, K, D, basis=None):
        """Cung cấp K, D và hệ mặt ván (e1, e2, n) để dựng lại R_cam + chiếu poly_px chính xác."""
        self.K = np.asarray(K, float)
        self.D = np.asarray(D, float)
        if basis is not None:
            self.basis = tuple(np.asarray(v, float) for v in basis)

    def _projected(self, o):
        if o.poly_px is not None and o.foot_px is not None:
            return o.poly_px, o.foot_px
        if self.K is None or self.D is None:
            return o.poly_px, o.foot_px
        cache = self._projection_cache
        if cache is not None and id(o) in cache:
            return cache[id(o)][1]
        result = _project_box_px(o.center_cam, o.R_cam, o.size_mm, self.K, self.D)
        if cache is not None:
            cache[id(o)] = (o, result)
        return result

    def occluded_fraction(self, o, occ_mask, top_only=False, *, dilate=None):
        """Tỷ lệ diện tích khối bao (bao lồi mặt đáy + mặt trên chiếu lên ảnh; top_only: chỉ mặt trên) nằm trong
        occ_mask."""
        if occ_mask is None:
            return 0.0
        poly, foot = self._projected(o)
        pts = list(poly or []) if top_only else [q for q in (poly or []) + (foot or [])]
        if len(pts) < 3:
            return 0.0
        h, w = occ_mask.shape
        hull = cv2.convexHull(np.asarray(pts, np.float32)).reshape(-1, 2)
        x0, y0 = np.floor(hull.min(0)).astype(int)
        x1, y1 = np.ceil(hull.max(0)).astype(int) + 1
        # phần khối bao nằm ngoài khung ảnh: không biết, không tính vào mẫu số
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, w), min(y1, h)
        if x1 <= x0 or y1 <= y0:
            return 0.0
        if self.efficient and dilate is None and not occ_mask[y0:y1, x0:x1].any():
            return 0.0
        patch = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillConvexPoly(patch, np.rint(hull - [x0, y0]).astype(np.int32), 1)
        area = int(cv2.countNonZero(patch))
        if area == 0:
            return 0.0
        region = occ_mask[y0:y1, x0:x1]
        if dilate is not None:
            # Every contributing pixel lies within this halo, including when
            # the projected hull crosses a frame edge. Never crop the kernel.
            r = dilate.shape[0] // 2
            a, b = max(0, y0-r), max(0, x0-r)
            source = occ_mask[a:min(h, y1+r), b:min(w, x1+r)].view(np.uint8)
            if cv2.countNonZero(source) == 0:
                return 0.0
            region = cv2.dilate(source, dilate)[y0-a:y1-a, x0-b:x1-b] > 0
        return int(np.count_nonzero(region & (patch > 0))) / area

    def _hull_px(self, o):
        """Bao lồi (px) của khối o chiếu lên ảnh, None nếu chưa có thông số camera."""
        poly, foot = self._projected(o)
        if poly is None or foot is None:
            return None
        return cv2.convexHull(np.asarray(list(poly) + list(foot), np.float32)).reshape(-1, 2)

    def _seen_whole(self, held, raw, occ_mask, empty_fn, e0=0, min_empty=0.3):
        """Phần khối đang giữ nằm NGOÀI phát hiện raw chủ yếu là ván trống, không phải bị robot che hay mất độ sâu: raw không bị cắt
        cụt, khối đang giữ mới là sai. e0: chỗ trống vốn có của vật (chữ L) lúc xác nhận, không tính là bằng chứng."""
        hh, hr = self._hull_px(held), self._hull_px(raw)
        if hh is None or hr is None:
            return False
        h, w = occ_mask.shape
        x0, y0 = np.maximum(np.floor(hh.min(0)).astype(int), 0)
        x1, y1 = np.minimum(np.ceil(hh.max(0)).astype(int) + 1, (w, h))
        if x1 <= x0 or y1 <= y0:
            return False
        rest = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillConvexPoly(rest, np.rint(hh - [x0, y0]).astype(np.int32), 1)
        q = np.rint(hr - [x0, y0]).astype(np.int32)
        cv2.fillConvexPoly(rest, q, 0)
        cv2.polylines(rest, [q.reshape(-1, 1, 2)], True, 0, 2 * self.ring_px + 1)       # viền mất độ sâu quanh vật
        n = int(cv2.countNonZero(rest))
        if n < 30:
            return False
        sl = (slice(int(y0), int(y1)), slice(int(x0), int(x1)))
        cov = int(np.count_nonzero((rest > 0) & occ_mask[sl]))
        ne = int(np.count_nonzero((rest > 0) & ~occ_mask[sl] & empty_fn(sl))) - int(e0)
        return ne >= min_empty * n and ne >= 1.5 * cov

    def empty_count(self, o, occ_mask, empty_fn):
        """(số điểm thấy nền trống, tổng số điểm) trong khối bao, chỉ tính phần không bị robot che."""
        hull = self._hull_px(o)
        if hull is None:
            return 0, 0
        c = hull.mean(0)
        hull = c + (hull - c) * 0.92                      # bỏ viền: sai số khối bao và điểm lẫn ở mép
        h, w = occ_mask.shape
        x0, y0 = np.maximum(np.floor(hull.min(0)).astype(int), 0)
        x1, y1 = np.minimum(np.ceil(hull.max(0)).astype(int) + 1, (w, h))
        if x1 <= x0 or y1 <= y0:
            return 0, 0
        patch = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillConvexPoly(patch, np.rint(hull - [x0, y0]).astype(np.int32), 1)
        area = int(cv2.countNonZero(patch))
        sl = (slice(int(y0), int(y1)), slice(int(x0), int(x1)))
        return int(np.count_nonzero((patch > 0) & ~occ_mask[sl] & empty_fn(sl))), area

    def _verified(self, tr):
        return (not self.lifecycle or tr.get("confirmed", False)) and tr.get("free", 0) >= self.confirm and tr.get("free_t", 0.0) >= self.free_s - 1e-3

    @staticmethod
    def _inside_footprint(o, base_pt, margin_m):
        """Điểm (hệ camera) có nằm trong đáy khối o (nới margin_m) theo hai trục cạnh dài/ngắn không."""
        base = o.center_cam - o.R_cam[:, 2] * (float(o.size_mm[2]) / 2000.0)
        d = np.asarray(base_pt, float) - base
        return (abs(float(d @ o.R_cam[:, 0])) <= float(o.size_mm[0]) / 2000.0 + margin_m
                and abs(float(d @ o.R_cam[:, 1])) <= float(o.size_mm[1]) / 2000.0 + margin_m)

    def reset_free(self):
        """Hủy mọi xác nhận tự do (gọi khi mặt nạ robot vừa đủ khâu/đổi hẳn: các xác nhận trước đó làm với mặt nạ
        sai, vd. chỉ có TF khâu cố định khi MoveIt chưa chạy, nên bóng ma của thân robot có thể đã được xác nhận)."""
        for tr in self.tracks:
            tr["free"] = 0
            tr["free_t"] = 0.0
            tr["obs"].occluded = False
            if self.lifecycle:
                tr["hit_streak"] = 0
                tr.pop("empty_baseline", None)
            if self.reliable:
                self._forget_support(tr)
                tr.pop("suspect_since", None)
                tr.pop("lost_motion", None)
                tr["clear_count"] = 0
            if self._coherent:
                tr.pop("coherent_delta", None)
                tr.pop("raw_stamp", None)

    @staticmethod
    def _shape_break(a, b):
        # Compare corresponding axes even across the OBB quarter-turn ambiguity.
        return any(abs(x-y) >= 25. and max(x, y) > 1.6 * min(x, y)
                   for x, y in zip((*sorted(a[:2]), a[2]), (*sorted(b[:2]), b[2])))

    @staticmethod
    def _forget_support(tr):
        tr.update(free=0, free_t=0., e0=0)
        for key in ("e_hist", "sz_free", "v_free", "coherent_delta", "interior_velocity"):
            tr.pop(key, None)

    def _freeze_occluded(self, tr, t_now):
        """Giữ nguyên track bị che: không tăng miss, không đổi hình, đứng yên."""
        if self.reliable:
            tr["obs"].age_s = max(0., t_now - tr["t0"])
            tr["omega"] = tr["obs"].omega_rad_s = 0.
        tr["miss"] = 0
        tr["t"] = t_now
        tr["v"] = np.zeros(3)
        tr["sv"] = np.zeros(3)
        tr["moving"] = False
        tr["move_streak"] = 0
        tr["obs"].occluded = True
        tr["obs"].is_moving = False
        tr["obs"].vel_cam = np.zeros(3)
        tr["obs"].size_vel_mps = np.zeros(3)

    def _hidden_moving(self, tr, raw, cover, t_now):
        """Vật đang chạy vừa chui (một phần) xuống dưới robot. raw: phát hiện khớp với track, None nếu không thấy gì."""
        if not (tr["moving"] and self._verified(tr) and cover >= self.occ_frac and "sz_free" in tr):
            return False
        if t_now - tr.get("t_vis", tr["t"]) > self.occ_hold_moving_s:
            return False
        if raw is None:
            return True
        whole, got = np.sort(tr["sz_free"][:2]), np.sort(np.asarray(raw.size_mm[:2], float))
        return bool(np.any(got < self.whole_frac * whole))

    def _coast_hidden(self, tr, raw_base, pred, occ_mask, t_now):
        """Vật đang chạy bị robot che: giữ cỡ và VẬN TỐC lúc thấy rõ (thấy dở dang thì tâm phát hiện lùi lại, vận tốc bị kéo thấp), không tính
        miss. Không đi quá chỗ mà bằng chứng còn cho phép:
        khối phải còn bị che ít nhất occ_frac (ló ra thì camera đã thấy) và còn phủ lên phần đang thấy được."""
        p_pred, p00, p01, p11 = pred
        size, v = tr["sz_free"], tr["v_free"]
        p_pred, tr["v"] = p_pred + (v - tr["v"]) * max(t_now - tr["t"], 0.0), v.copy()
        ghost = self._moved(tr, p_pred, size, t_now)
        ok = self.occluded_fraction(ghost, occ_mask) >= self.occ_frac
        if raw_base is not None:
            ok = ok and float(np.linalg.norm(raw_base - p_pred)) <= 0.5e-3 * float(np.hypot(size[0], size[1]))
        if self.reliable and (not ok or t_now - tr["t_vis"] > .15):
            # An unobserved moving object must not inherit a static 60 s lease.
            tr["lost_motion"] = True
            self._freeze_occluded(tr, t_now)
            return
        if ok:
            tr["p"], tr["obs"] = p_pred, ghost
            tr["p00"], tr["p01"], tr["p11"] = p00, p01, p11
        tr["obs"].occluded = True
        tr["miss"], tr["t"], tr["t_obs"] = 0, t_now, t_now

    def _moved(self, tr, p, size, t_now):
        """Obstacle của track khi không có phép đo mới: đáy ở p, hình dạng như lần cuối."""
        prev, mov = tr["obs"], tr["moving"]
        n = prev.R_cam[:, 2]
        return Obstacle(
            p + n * (size[2] / 2000.0), p + n * (size[2] / 1000.0), size, prev.yaw_rad, prev.R_cam, prev.area_px, prev.touches_edge,
            None if mov else prev.poly_px, None if mov else prev.foot_px, prev.kind,
            tr["v"].copy() if mov else np.zeros(3), math.sqrt(max(tr["p11"], 1e-8)),
            tr["sv"].copy() if mov else np.zeros(3), prev.omega_rad_s if mov else 0.0, mov, max(0.0, t_now - tr["t0"]))

    def _grows(self, raw, prev):
        """Phát hiện raw to hơn khối prev quá occ_grow_mm theo ít nhất một chiều (xét cả hoán đổi dài/rộng)."""
        sz_r = np.asarray(raw.size_mm, float)
        sz_p = np.asarray(prev.size_mm, float)
        return bool(np.any(sz_r - sz_p > self.occ_grow_mm)) and bool(
            np.any(sz_r[[1, 0, 2]] - sz_p > self.occ_grow_mm))

    @staticmethod
    def _obs_base(o):
        return o.center_cam - o.R_cam[:, 2] * (float(o.size_mm[2]) / 2000.0)

    def _predict(self, tr, dt):
        """Dự đoán trạng thái CV-KF qua bước thời gian dt (s)."""
        if dt <= 0.0:
            return tr["p"].copy(), tr["p00"], tr["p01"], tr["p11"]
        p_pred = tr["p"] + tr["v"] * dt
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        p00 = tr["p00"] + 2.0 * dt * tr["p01"] + dt2 * tr["p11"] + 0.25 * self.q2 * dt4
        p01 = tr["p01"] + dt * tr["p11"] + 0.5 * self.q2 * dt3
        p11 = tr["p11"] + self.q2 * dt2
        return p_pred, p00, p01, p11

    def _smooth_dim(self, med_v, prev_v, fast_init=False, fast_grow=False):
        dv = med_v - prev_v
        adv = abs(dv)
        if fast_init or (fast_grow and dv > self.h_deadband_mm):
            a = 0.65
        elif adv <= self.h_deadband_mm:
            a = 0.08
        elif adv > 15.0:
            a = 0.55
        else:
            a = self.h_alpha
        return float(a * med_v + (1.0 - a) * prev_v)

    def _recover_motion(self, obs, bases, now, cover, near, pairs):
        """Recover only an isolated reversal after a short gap, in camera metres.

        The CV prediction can overshoot the object when it stops or turns.
        Never displace an ordinary candidate or use a held/contaminated box.
        """
        blocked_t = {ti for _, ti, _ in pairs}
        blocked_o = {oi for _, _, oi in pairs}
        choices, owners = {}, {}
        for ti, tr in enumerate(self.tracks):
            gap = now - tr["t_obs"]
            if (ti in blocked_t or cover[ti] >= self.free_frac or not tr["moving"]
                    or tr["seen"] < self.confirm or tr["obs"].occluded
                    or tr.get("clear_count")
                    or tr.get("raw_stamp") != tr["t_obs"] or tr["t_vis"] != tr["t_obs"]
                    or not 0 < gap <= .15 or not (tr["miss"] or gap >= .06)):
                continue
            radius = min(self.match, self.max_speed * gap)
            for oi, o in enumerate(obs):
                if (oi in blocked_o or o.kind != tr["obs"].kind
                        or o.touches_edge != tr["obs"].touches_edge
                        or o.occluded or near[oi] >= self.contam_frac):
                    continue
                delta = bases[oi] - tr["p_raw"]
                distance = float(np.linalg.norm(delta))
                # Below 5 mm the direction of a centroid displacement is noisy.
                # Require a clean, unique stop with stable footprint axes.
                stopped = (self.guarded and (o.touches_edge or self.adaptive)
                           and distance < min(.005, 2*self.r_pos)
                           and abs(_wrap_half_pi(o.yaw_rad-tr["obs"].yaw_rad)) <= math.radians(5))
                if not distance < radius or (not stopped and np.dot(delta, tr["v"]) > 0):
                    continue
                if o.touches_edge and not stopped:
                    # Two clipped boxes need consistent axes and extent.
                    # A changed silhouette is not enough to restore an ID.
                    evidence = _edge_extent_evidence(o, tr["raw_R"], tr["raw_size"], delta)
                    if evidence is None or evidence[1] > .25 * evidence[0]:
                        continue
                a, b = o.size_mm, tr["raw_size"]
                if not all(abs(x-y) <= min(5. if stopped else 10., .2*y)
                           for x, y in zip((*sorted(a[:2]), a[2]), (*sorted(b[:2]), b[2]))):
                    continue
                choices.setdefault(ti, []).append(oi)
                owners[oi] = owners.get(oi, 0) + 1
        return {ti: ids[0] for ti, ids in choices.items()
                if len(ids) == 1 and owners[ids[0]] == 1}

    def _restore_static_ids(self, expired, now):
        """Retain identity only, never publish or filter from expired poses."""
        # Expiry order can differ from capture order after occlusion.
        if self._retired:
            self._retired = deque((x for x in self._retired if 0 < now - x[0] <= 1.), maxlen=32)
        for tr in expired:
            o = tr["obs"]
            if ((tr.get("confirmed", False) and tr.get("clear_count", 0) < 2
                 if self.lifecycle else tr["seen"] >= self.confirm) and not tr.get("was_moving")
                    and not tr.get("interrupted") and not o.occluded and now - tr["t_obs"] <= 1.):
                self._retired.append((tr["t_obs"], tr["id"], o))
        if not self._retired:
            return
        # Restore only on first confirmation of a fresh static track, with
        # reciprocal uniqueness. Keep the new geometry and covariance.
        choices = {}
        hits = {}
        for tr in self.tracks:
            o = tr["obs"]
            # Count competing live tracks even before they confirm.
            eligible = (not tr["miss"] and (tr.get("just_confirmed", False) if self.lifecycle
                        else tr["seen"] == self.confirm) and not tr.get("was_moving")
                        and not tr.get("interrupted") and not tr["move_streak"]
                        and not o.occluded and tr["t_obs"] == now)
            for stamp, oid, old in self._retired:
                if old.kind != o.kind or old.touches_edge != o.touches_edge:
                    continue
                if (np.linalg.norm(o.center_cam - old.center_cam) <= .008
                        and max(abs(a-b) for a, b in zip(o.size_mm, old.size_mm)) <= 8.
                        and abs(_wrap_half_pi(o.yaw_rad - old.yaw_rad)) <= math.radians(5)):
                    if eligible and tr["t0"] > stamp:
                        choices.setdefault(tr["id"], []).append(oid)
                    hits[oid] = hits.get(oid, 0) + 1
        used = set()
        for tr in self.tracks:
            ids = choices.get(tr["id"], [])
            if len(ids) == 1 and hits[ids[0]] == 1:
                tr["id"] = ids[0]
                used.add(ids[0])
        if used:
            self.restored = len(used)
            self._retired = deque((item for item in self._retired if item[1] not in used), maxlen=32)

    def _published(self):
        out = []
        for t in self.tracks:
            if (t.get("confirmed", False) if self.lifecycle else
                    t["seen"] >= (self.confirm_moving if t["moving"] else self.confirm)):
                o = t["obs"]
                if o.poly_px is None and self.K is not None and self.D is not None:
                    o.poly_px, o.foot_px = _project_box_px(o.center_cam, o.R_cam, o.size_mm, self.K, self.D)
                out.append((t["id"], o))
        return out

    def update(self, obs, stamp=None, occlusion=None, empty_fn=None):
        if not self.efficient or occlusion is None:
            return self._update(obs, stamp, occlusion, empty_fn)
        self._projection_cache = {}
        try:
            return self._update(obs, stamp, occlusion, empty_fn)
        finally:
            self._projection_cache = None

    def evidence(self, obs, published, stamp):
        """Only called by diagnostic subscribers, never part of scene input."""
        return dict(raw=[o.to_dict() for o in obs],
                    tracks=[dict(id=t["id"], source=t.get("source", "new"),
                                 visible_age_s=round(max(0., stamp-t["t_vis"]), 4),
                                 verified=self._verified(t),
                                 **(dict(confirmed=t["confirmed"], measurement_streak=t["hit_streak"],
                                         clear_count=t.get("clear_count", 0)) if self.lifecycle else {}),
                                 box=t["obs"].to_dict())
                            for t in self.tracks],
                    published_ids=[i for i, _ in published])

    def _update(self, obs, stamp=None, occlusion=None, empty_fn=None):
        """occlusion: mặt nạ bool (cỡ ảnh) thân robot, hoặc None (không có mặt nạ: không giữ/không xác nhận).
        empty_fn(sl) -> bool: điểm thấy nền trống trong khung cắt sl (ObstacleDetector.empty_patch); None = chỉ dùng quy tắc
        tỷ lệ che occ_hold_frac."""
        self.interior_updates = self.edge_updates = self.shape_conflicts = 0
        self.repairs = self.restored = self.edge_shape_updates = self.edge_coherent_updates = 0
        self.clear_expired = self.tentative_suppressed = 0
        if stamp is None:
            self._clock += self.default_dt
            t_now = self._clock
        else:
            t_now = float(stamp)
            if self._last_t is not None:
                if t_now < self._last_t - 1.0:
                    self.tracks.clear()
                    self._retired.clear()
                elif t_now <= self._last_t + 1e-4:
                    return self._published()
        if self.reassociate and self._last_t is not None and t_now - self._last_t > .5:
            self._retired.clear()
            for tr in self.tracks:
                tr["interrupted"] = True
        accepted = set()
        previous_update = self._last_t
        self._last_t = t_now

        if not self.tracks and not obs:
            return []

        # 0. Che khuất bởi thân robot (xem __init__): bỏ phần sót của thân robot, tìm track đã xác nhận đang bị che
        occ = set()
        cover = {}
        near_frac = None
        if occlusion is not None:
            if obs:
                ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * self.resid_px + 1,) * 2)
                # For crowded scenes bound work by one full-frame dilation.
                local = self.local_dilation and len(obs) <= 4
                near = occlusion if local else cv2.dilate(occlusion.view(np.uint8), ker) > 0
                kernel = ker if local else None
                if self.resid_frac < 1.0:
                    obs = [o for o in obs if self.occluded_fraction(o, near, top_only=True,
                                                                      dilate=kernel) < self.resid_frac]
                near_frac = [self.occluded_fraction(o, near, dilate=kernel) for o in obs]
            for ti, tr in enumerate(self.tracks):
                cover[ti] = self.occluded_fraction(tr["obs"], occlusion)
                limit = self.occ_hold_moving_s if tr.get("lost_motion") else self.occ_hold_s
                if self.reliable and t_now - tr["t_vis"] > limit and self._verified(tr):
                    # Also expire proof used by the contamination path. A new
                    # detection remains eligible for normal measurement.
                    self._forget_support(tr)
                if (self._verified(tr) and not tr["moving"] and cover[ti] >= self.occ_frac
                        and (t_now - tr.get("t_vis", tr["t"])) <= limit):
                    if empty_fn is not None and not tr.get("rel"):
                        ne, na = self.empty_count(tr["obs"], occlusion, empty_fn)
                        tr["rel"] = ne > tr.get("e0", 0) + self.empty_frac * na
                    if tr.get("rel"):                            # phần thấy được là mặt nền trống: khối đang giữ sai
                        tr["obs"].occluded = False
                        continue
                    occ.add(ti)
                else:
                    tr["rel"] = False

        # 1. Dự đoán vị trí tâm đáy của tất cả track tới thời điểm t_now
        preds = []
        for tr in self.tracks:
            dt = max(1e-3, min(t_now - tr["t"], 0.5))
            preds.append((dt, *self._predict(tr, dt)))

        # 2. Ghép cặp toàn cục theo khoảng cách tâm đáy dự đoán + tương đồng kích thước
        obs_bases = [self._obs_base(o) for o in obs]
        pairs = []
        for ti, tr in enumerate(self.tracks):
            dt, p_pred, p00_p, _, _ = preds[ti]
            v_est = float(np.linalg.norm(tr["v"]))
            dyn_margin = min(self.max_speed * dt, 2.5 * math.sqrt(p00_p) + 0.5 * v_est * dt)
            gate = self.match + dyn_margin
            sz_tr = np.asarray(tr["obs"].size_mm, float)
            for oi, o in enumerate(obs):
                dd = float(np.linalg.norm(obs_bases[oi] - p_pred))
                if self.reassociate and o.kind != tr["obs"].kind:
                    continue
                if dd < gate:
                    sz_o = np.asarray(o.size_mm, float)
                    dsz = min(
                        float(np.linalg.norm(sz_o - sz_tr)),
                        float(np.linalg.norm(sz_o[[1, 0, 2]] - sz_tr)),
                    ) * 0.001
                    # A confirmed static fragment can disappear behind a
                    # taller cluster. Do not transfer its ID to that cluster
                    # even without a gap. Keep the old box through normal hold.
                    if (self.robust and tr["seen"] >= self.confirm
                            and not tr.get("was_moving") and not tr["obs"].occluded
                            and ti not in occ and not tr["obs"].touches_edge and not o.touches_edge
                            and sz_o[2] > 2 * sz_tr[2] and max(sz_o[:2]) > 2 * max(sz_tr[:2])
                            and (near_frac is None or near_frac[oi] < self.contam_frac)):
                        self.shape_conflicts += 1
                        continue
                    cost = dd + 0.25 * dsz
                    if (self.reassociate and (not occ or (self.efficient and ti not in occ)) and not tr["obs"].occluded
                            and (near_frac is None or near_frac[oi] < self.contam_frac)):
                        # Retain a shape-consistent ID when a joined blob splits.
                        # Bound the shape term for real changes in visible extent.
                        cost += min(self.match / 2, .25 * dsz)
                        if self.lifecycle and self._shape_break(o.size_mm, tr.get("last_size", tr["obs"].size_mm)):
                            # Prefer a compatible observation when a split/merge offers alternatives.
                            # A sole changed observation is still eligible.
                            cost += min(self.match / 2, .015)
                        if tr["miss"]:
                            cost += min(3, tr["miss"]) * self.r_pos
                    pairs.append((cost, ti, oi))
        pairs.sort(key=lambda x: x[0])

        matched_tr = {}
        used_obs = set()
        for _, ti, oi in pairs:
            if ti in matched_tr or oi in used_obs:
                continue
            matched_tr[ti] = oi
            used_obs.add(oi)

        if self.reassociate and len(pairs) > len(matched_tr):
            if self.efficient:
                clean_pairs = _clean_repair_pairs(pairs, matched_tr, self.tracks, occ, near_frac, self.contam_frac)
                self.repairs = _resolve_conflicts(clean_pairs, matched_tr, used_obs, 1.5 * self.match)
            elif (not occ and not any(t["obs"].occluded for t in self.tracks)
                  and (near_frac is None or all(f < self.contam_frac for f in near_frac))):
                self.repairs = _resolve_conflicts(pairs, matched_tr, used_obs, 1.5 * self.match)

        # 3. Cập nhật track khớp và track tạm mất
        recovered = {}
        if (self.recovery and near_frac is not None and len(used_obs) < len(obs)
                and len(matched_tr) < len(self.tracks)):
            recovered = self._recover_motion(obs, obs_bases, t_now, cover, near_frac, pairs)
            matched_tr.update(recovered)
            used_obs.update(recovered.values())
        for ti, tr in enumerate(self.tracks):
            dt, p_pred, p00_p, p01_p, p11_p = preds[ti]
            # Consume prior evidence before any miss/hold/contaminated path can
            # continue. Only a clean measured update may establish a new one.
            previous_delta = tr.pop("coherent_delta", None) if self._coherent else None
            if self.lifecycle:
                prior_streak = tr["hit_streak"]
                tr["hit_streak"] = 0  # every non-measured path breaks continuity
                tr["just_confirmed"] = False
            if self.reliable:
                tr["source"] = "hold"
                # A coast is not a measured update, even if associated.
                if not self._verified(tr) and (ti not in matched_tr or dt > .2):
                    self._forget_support(tr)
                if ti in matched_tr or ti in occ or occlusion is None or empty_fn is None:
                    tr["clear_count"] = 0
                if ti not in matched_tr:
                    tr.pop("suspect_since", None)
            if ti in occ and empty_fn is None and ti not in matched_tr and cover.get(ti, 0.0) < self.occ_hold_frac:
                occ.discard(ti)                      # phần lớn khối thấy được mà trống: vật đã bị lấy đi
                tr["obs"].occluded = False
            if ti in occ:
                # bị che: chỉ cập nhật khi phát hiện (dở dang) lại TO HƠN rõ rệt khối đang giữ; ngược lại giữ nguyên
                grow = False
                if ti in matched_tr:
                    oi = matched_tr[ti]
                    clear = near_frac is None or near_frac[oi] < self.contam_frac
                    grow = clear and self._grows(obs[oi], tr["obs"])
                    if (not grow and empty_fn is not None and self._grows(tr["obs"], obs[oi])
                            and self.occluded_fraction(obs[oi], occlusion) < self.free_frac
                            and self._seen_whole(tr["obs"], obs[oi], occlusion, empty_fn, tr.get("e0", 0))):
                        # vật thật nằm trọn ngoài robot và nhỏ hơn hẳn khối đang giữ: tin phát hiện
                        tr["rel"] = grow = True
                        tr["obs"].occluded = False
                        occ.discard(ti)
                if not grow:
                    self._freeze_occluded(tr, t_now)
                    continue
            hit = matched_tr.get(ti)
            if occlusion is not None and self._hidden_moving(tr, None if hit is None else obs[hit], cover[ti], t_now):
                if self.reliable:
                    tr["source"] = "hidden"
                self._coast_hidden(tr, None if hit is None else obs_bases[hit], (p_pred, p00_p, p01_p, p11_p), occlusion, t_now)
                continue
            if ti not in matched_tr:
                if self.reassociate and (not tr.get("confirmed", False) if self.lifecycle else tr["seen"] < self.confirm):
                    tr["interrupted"] = True
                tr["miss"] += 1
                tr["t"] = t_now
                tr["move_streak"] = 0
                tr["stop_streak"] = 0
                d = self.miss_vel_decay ** (dt / max(self.default_dt, 1e-3))
                if self.reliable:
                    tr["source"] = "miss"
                    if t_now - tr["t_obs"] > .10:
                        if tr["moving"]:
                            tr["lost_motion"] = True
                        d = 0.
                        tr["omega"] = 0.
                    clear = False
                    if occlusion is not None and empty_fn is not None and cover[ti] < self.free_frac:
                        ne, area = self.empty_count(tr["obs"], occlusion, empty_fn)
                        baseline = tr.get("e0", 0)
                        if self.lifecycle and not tr.get("was_moving") and not tr["obs"].touches_edge:
                            # A miss clears free-support proof, not the last measured
                            # empty fraction. Do not interpret a hollow object as removal.
                            baseline = max(baseline, tr.get("empty_baseline", 0.) * area)
                        clear = (area >= 40 and ne >= .95 * area
                                 and ne > baseline + self.empty_frac * area)
                    tr["clear_count"] = (tr.get("clear_count", 0) + 1
                                         if clear and dt <= .10 else 0)
                tr["v"] = tr["v"] * d
                tr["p00"], tr["p01"], tr["p11"] = p00_p, p01_p * d, p11_p
                if tr["moving"]:
                    tr["p"] = tr["p"] + tr["v"] * dt
                    tr["sv"] = tr["sv"] * d
                else:
                    tr["sv"] = np.zeros(3)
                if float(np.linalg.norm(tr["v"])) < 0.6 * self.v_deadband:
                    tr["moving"] = False

                tr["obs"] = self._moved(tr, tr["p"], tr["obs"].size_mm, t_now)
                continue

            oi = matched_tr[ti]
            raw = obs[oi]
            if (near_frac is not None and self._verified(tr) and not tr["moving"]
                    and near_frac[oi] >= self.contam_frac and self._grows(raw, tr["obs"])):
                # thân robot dính vào vật (xem __init__): giữ khối cũ, không tính miss
                if self.reliable:
                    tr.setdefault("suspect_since", t_now)
                    if self._shape_break(raw.size_mm, tr.get("suspect_size", raw.size_mm)) or dt > .2:
                        tr["suspect_since"] = t_now
                    tr["suspect_size"] = tuple(raw.size_mm)
                    tr["source"] = "contaminated"
                if (not self.reliable or t_now - tr["suspect_since"] < .3
                        or self.occluded_fraction(raw, occlusion) >= self.free_frac):
                    self._freeze_occluded(tr, t_now)
                    if not self.reliable:
                        tr["obs"].occluded = False
                    continue
            if self.reliable:
                tr.pop("suspect_since", None)
            base_o = obs_bases[oi]
            prev = tr["obs"]
            dt_obs = max(1e-3, min(t_now - tr["t_obs"], 1.0))

            # Cập nhật CV-KF thích nghi trên tâm đáy (bơm nhiễu bước nhảy vận tốc khi NIS > 16.0)
            r_eff = self.r_pos * (self.r_edge_mult if raw.touches_edge else 1.0)
            r2 = r_eff * r_eff
            y = base_o - p_pred
            y2 = float(np.dot(y, y))
            S = p00_p + r2
            nis = y2 / S
            if nis > 16.0:
                dv = min(math.sqrt(y2) / dt, self.max_speed)
                dv2 = dv * dv
                p00_p += dv2 * (dt * dt)
                p01_p += dv2 * dt
                p11_p += dv2
                S = p00_p + r2

            K0 = p00_p / S
            K1 = p01_p / S
            # A clipped silhouette shifts its centroid. Retain the position
            # correction, but bound the influence of a single >4 sigma
            # edge innovation on velocity. Repeated motion still updates.
            velocity_gain = K1
            limited = False
            coherent_motion = False
            edge_evidence = None
            if (self._coherent and raw.touches_edge and prev.touches_edge
                    and tr["seen"] >= self.confirm and not tr["miss"]
                    and not prev.occluded and dt_obs <= .1
                    and previous_update is not None and tr.get("raw_stamp") == previous_update
                    and 0 < t_now - previous_update <= .1
                    and (near_frac is None or near_frac[oi] < self.contam_frac)):
                edge_evidence = _edge_extent_evidence(raw, tr.get("raw_R"), tr.get("raw_size"),
                                                      base_o-tr["p_raw"])
                if edge_evidence is not None:
                    disp_raw, extent_raw = edge_evidence
                    # Both footprint boundaries translate: do not treat a real
                    # acceleration/reversal as silhouette growth alone.
                    raw_delta = base_o - tr["p_raw"]
                    coherent_now = disp_raw >= .012 and extent_raw <= .25 * disp_raw
                    if self.guarded and coherent_now:
                        # Large changes perpendicular to motion also make
                        # translation ambiguous (T26-B, clipped ID 181).
                        old_axes = sorted(tr["raw_size"][:2])
                        new_axes = sorted(raw.size_mm[:2])
                        coherent_now = all(abs(a-b) <= max(10., .12*a)
                                           for a,b in zip(old_axes, new_axes))
                    coherent_motion = (coherent_now and previous_delta is not None
                                       and float(raw_delta @ previous_delta) >= .7 * disp_raw * float(np.linalg.norm(previous_delta)))
                    if self.recovery and coherent_now:
                        # Opposite displacements can cancel when a clipped
                        # centroid jumps and returns. Bound the velocity gain
                        # by the two-interval secant projected onto innovation.
                        # Keep position gain and the Joseph covariance below.
                        prior_dt = tr.get("edge_dt")
                        if (previous_delta is not None and prior_dt and y2 > 1e-12
                                and float(raw_delta @ previous_delta)
                                <= -.8 * disp_raw * float(np.linalg.norm(previous_delta))):
                            net = previous_delta + raw_delta
                            if np.linalg.norm(net) <= .5 * max(disp_raw, np.linalg.norm(previous_delta)):
                                secant = net / (prior_dt + dt_obs)
                                gain = float((secant - tr["v"]) @ y) / y2
                                velocity_gain = min(velocity_gain, max(0., gain))
                        tr["edge_dt"] = dt_obs
                    self.edge_coherent_updates += int(coherent_motion)
                    tr["coherent_delta"] = raw_delta.copy() if coherent_now else None
                else:
                    tr["coherent_delta"] = None
            elif self._coherent:
                tr["coherent_delta"] = None
            if (self.robust and not coherent_motion and raw.touches_edge and prev.touches_edge
                    and tr["seen"] >= self.confirm and not tr["miss"]
                    and not prev.occluded and nis > 16. and dt_obs <= .1):
                # T26: a first unconfirmed boundary jump gets at most
                # two sigma. Coherent displacement bypasses this guard.
                sigma = 2. if self.recovery and edge_evidence is not None else 4.
                velocity_gain *= sigma / math.sqrt(nis)
                limited = True
            if (self._edge_shape and not self._coherent and raw.touches_edge and prev.touches_edge
                    and tr["seen"] >= self.confirm and not tr["miss"] and not prev.occluded
                    and nis > 4. and dt_obs <= .1 and tr.get("raw_xy") is not None
                    and (near_frac is None or near_frac[oi] < self.contam_frac)):
                # A changed visible extent can shift the measured centroid without
                # equivalent translation. Keep position/box correction; the
                # Joseph update below accounts for the modified velocity gain.
                extent = math.dist(sorted(raw.size_mm[:2]), tr["raw_xy"]) * .0005
                if extent >= .008:
                    factor = max(.25, 1. - extent / math.sqrt(y2))
                    velocity_gain = min(velocity_gain, K1 * factor)
                    self.edge_shape_updates += 1
            if edge_evidence is not None and not coherent_motion and nis > 4.:
                disp_raw, extent_raw = edge_evidence
                # One stationary boundary is consistent with clipping. Do not
                # damp unrelated orthogonal motion merely due to sorted size change.
                if (extent_raw >= .008 and abs(disp_raw - extent_raw) <= max(.005, .4*disp_raw)
                        and abs(float((base_o-tr["p_raw"]) @ y)) >= .8 * disp_raw * math.sqrt(y2)):
                    factor = max(.25, 1. - extent_raw / math.sqrt(y2))
                    velocity_gain = min(velocity_gain, K1 * factor)
                    self.edge_shape_updates += 1
            if (self.guarded and raw.touches_edge and prev.touches_edge
                    and not prev.occluded and not coherent_motion
                    and tr["seen"] >= self.confirm and dt_obs <= .15 and y2 > 0.
                    and float((tr["v"] + velocity_gain*y) @ y) > 0.):
                # NIS can be small after a miss or a covariance inflation.
                # Limit a single unsupported velocity correction to two
                # measurement sigmas per nominal frame. Use the actual gain
                # in the Joseph update below. Do not clip position or speed.
                horizon = max(dt_obs, self.default_dt, 1e-3)
                bound = 2. * r_eff / (horizon * math.sqrt(y2))
                if abs(velocity_gain) > bound:
                    velocity_gain = math.copysign(bound, velocity_gain)
                    limited = True
            if limited:
                self.edge_updates += 1
            if self.adaptive:
                # Require consecutive clean full views for motion evidence.
                # Store a raw secant, never a predicted/held displacement.
                prior = tr.pop("interior_velocity", None)
                if (not raw.touches_edge and not prev.touches_edge and not prev.occluded
                        and not raw.occluded and not tr["miss"] and ti not in occ
                        and previous_update is not None and tr.get("raw_stamp") == previous_update
                        and .001 < t_now - previous_update <= .1
                        and (near_frac is None or near_frac[oi] < self.contam_frac)):
                    measured = (base_o - tr["p_raw"]) / dt_obs
                    stable = all(abs(a-b) <= max(10., .12*b) for a,b in zip(
                        (*sorted(raw.size_mm[:2]), raw.size_mm[2]),
                        (*sorted(tr["raw_size"][:2]), tr["raw_size"][2])))
                    consistent = (stable and prior is not None
                                  and float(prior @ measured) > 0.
                                  and math.dist(prior, measured) <= 3*r_eff/dt_obs)
                    if stable:
                        tr["interior_velocity"] = measured
                    if tr["seen"] >= self.confirm and not consistent and y2 > 0.:
                        # Preserve braking up to zero projected velocity.
                        # Limit only unsupported acceleration past that point.
                        norm = math.sqrt(y2)
                        braking = max(0., -float(tr["v"] @ y) / norm)
                        bound = (braking + 2*r_eff / max(dt_obs, self.default_dt)) / norm
                        if velocity_gain > bound:
                            velocity_gain = bound
                            self.interior_updates += 1
            p_new = p_pred + K0 * y
            v_new = tr["v"] + velocity_gain * y
            spd = float(np.linalg.norm(v_new))
            if spd > self.max_speed:
                v_new = v_new * (self.max_speed / spd)
                spd = self.max_speed

            p00_new = (r2 * p00_p) / S
            p01_new = (r2 * p01_p) / S
            det_p = max(p00_p * p11_p - p01_p * p01_p, 0.0)
            p11_new = max((det_p + r2 * p11_p) / S, 1e-8)

            # Joseph update for non-optimal velocity gain. With optimal
            # position gain the cross term is unchanged.
            p11_new += S * (velocity_gain - K1) ** 2
            sv_prev = tr["sv"]
            # Ngắt đà nhanh (dập cả v, p01 và sv) nếu vật đứng yên 2 khung liên tiếp
            raw_disp = float(np.linalg.norm(base_o - tr["p_raw"]))
            if tr["moving"] and raw_disp < 0.0025 and (raw_disp / dt_obs) < 0.5 * self.v_deadband:
                stop_streak = tr["stop_streak"] + 1
                if stop_streak >= 2:
                    v_new = v_new * 0.15
                    spd = float(np.linalg.norm(v_new))
                    p_new = 0.5 * base_o + 0.5 * p_new
                    p01_new *= 0.15
                    sv_prev = sv_prev * 0.15
            else:
                stop_streak = 0
            vel_std = math.sqrt(p11_new)

            # Mở góc 90° liên tục cho vật gần vuông + vùng chết góc < 1.5° khi đứng yên
            sz_prev = prev.size_mm
            sz_raw = np.asarray(raw.size_mm, float)
            dyaw = _wrap_half_pi(raw.yaw_rad - prev.yaw_rad)
            ratio_raw = max(sz_raw[0], sz_raw[1]) / max(min(sz_raw[0], sz_raw[1]), 1.0)
            ratio_prev = max(sz_prev[0], sz_prev[1]) / max(min(sz_prev[0], sz_prev[1]), 1.0)
            swap_fit = (
                abs(sz_raw[1] - sz_prev[0]) + abs(sz_raw[0] - sz_prev[1])
                < abs(sz_raw[0] - sz_prev[0]) + abs(sz_raw[1] - sz_prev[1]) + 2.0
            )
            swapped_90 = abs(dyaw) > math.pi / 4.0 and (min(ratio_raw, ratio_prev) < 1.35 or swap_fit)
            if swapped_90:
                sz_raw = sz_raw[[1, 0, 2]]
                dyaw = _wrap_half_pi(_wrap_half_pi(raw.yaw_rad + math.pi / 2.0) - prev.yaw_rad)

            if not tr["moving"] and abs(dyaw) < 0.026:
                a_yaw = 0.12
            elif not swapped_90 and ratio_raw >= 1.25:
                a_yaw = 0.45
            else:
                a_yaw = 0.30
            step_yaw = a_yaw * dyaw
            yaw_new = _wrap_half_pi(prev.yaw_rad + step_yaw)
            if not swapped_90 and ratio_raw >= 1.25:
                tr["omega"] = 0.35 * (dyaw / dt_obs) + 0.65 * tr["omega"]
            else:
                tr["omega"] *= 0.7

            # Lọc trung vị trượt đồng bộ cho L, W, H + vùng chết + EMA đối xứng
            for key, raw_v in (("l_hist", sz_raw[0]), ("w_hist", sz_raw[1]), ("h_hist", sz_raw[2])):
                dq = tr[key]
                if dq.maxlen != self.h_median_win:
                    dq = deque(dq, maxlen=self.h_median_win)
                    tr[key] = dq
                dq.append(float(raw_v))

            l_med = _small_median(tr["l_hist"])
            w_med = _small_median(tr["w_hist"])
            h_med = _small_median(tr["h_hist"])
            seen = tr["seen"] + 1

            if self.alpha >= 0.99:
                l_new, w_new, h_new = l_med, w_med, h_med
            else:
                fast_init = seen <= self.h_median_win
                l_new = self._smooth_dim(l_med, sz_prev[0], fast_init=fast_init, fast_grow=raw.touches_edge)
                w_new = self._smooth_dim(w_med, sz_prev[1], fast_init=fast_init, fast_grow=raw.touches_edge)
                h_new = self._smooth_dim(h_med, sz_prev[2], fast_init=fast_init)

            if (self.guarded and ((raw.touches_edge and prev.touches_edge) or
                                  (self.adaptive and not raw.touches_edge and not prev.touches_edge))
                    and not prev.occluded and not swapped_90 and tr["seen"] >= self.confirm):
                # A trailing median may still shrink the box when the
                # current silhouette has already expanded again. Require
                # support from both median and current frame for shrinkage.
                l_new = max(l_new, min(sz_prev[0], sz_raw[0]))
                w_new = max(w_new, min(sz_prev[1], sz_raw[1]))

            # Chuẩn hóa nguyên tử về L >= W (đồng bộ lịch sử, trung vị trước, vận tốc nở và góc yaw)
            l_med_prev, w_med_prev, h_med_prev = tr["l_med"], tr["w_med"], tr["h_med"]
            if w_new > l_new + 4.0:
                l_new, w_new = w_new, l_new
                l_med, w_med = w_med, l_med
                l_med_prev, w_med_prev = w_med_prev, l_med_prev
                tr["l_hist"], tr["w_hist"] = tr["w_hist"], tr["l_hist"]
                sv_prev = sv_prev[[1, 0, 2]]
                yaw_new = _wrap_half_pi(yaw_new + math.pi / 2.0)
                step_yaw += math.pi / 2.0
            sz_new = (l_new, w_new, h_new)

            # Dựng lại R_cam khớp tuyệt đối với yaw_new đã lọc
            if self.basis is not None:
                e1, e2, n = self.basis
                dl = math.cos(yaw_new) * e1 + math.sin(yaw_new) * e2
                ds = np.cross(n, dl)
                R_new = np.column_stack([dl, ds, n])
            else:
                R_new = _rot_around_n(prev.R_cam, step_yaw)

            # Tốc độ nở cạnh tính từ chuỗi trung vị đã lọc (không bị xung nhiễu 1 khung)
            dt_xy = (0.5 * dt_obs) if (len(tr["l_hist"]) == 2 and raw.touches_edge) else dt_obs
            ds_mps = np.array([
                (l_med - l_med_prev) / (1000.0 * dt_xy),
                (w_med - w_med_prev) / (1000.0 * dt_xy),
                (h_med - h_med_prev) / (1000.0 * dt_obs),
            ], dtype=float)
            sv_new = np.clip(0.45 * ds_mps + 0.55 * sv_prev, -self.max_speed, self.max_speed)
            edge_grow = max(0.0, float(max(sv_new[0], sv_new[1])) * 0.5) if raw.touches_edge else 0.0
            # A stationary centroid with a fluctuating silhouette is not
            # evidence of translation. Keep the geometry update independently.
            if self.reliable and raw_disp < .0025:
                edge_grow = 0.
            eff_spd = spd + edge_grow

            disp = float(np.linalg.norm(p_new - tr["p_anchor"]))
            # Cổng trạng thái động 2 nhánh + chống báo giả 1 khung trên vật đang tĩnh
            if tr["moving"]:
                moving = eff_spd >= 0.6 * self.v_deadband
                move_streak = 2 if moving else 0
            else:
                fast_ok = (eff_spd >= max(self.v_deadband, self.k_vel_sig * vel_std)) and (
                    disp >= self.move_disp or (raw.touches_edge and edge_grow >= self.v_deadband)
                )
                slow_ok = (eff_spd >= self.v_deadband) and (disp >= 2.0 * self.move_disp)
                cand_mov = fast_ok or slow_ok
                move_streak = (tr["move_streak"] + 1) if cand_mov else 0
                moving = (seen == 2 and cand_mov) or (seen > 2 and move_streak >= 2)
                if not moving and spd < 0.5 * self.v_deadband and move_streak == 0:
                    tr["p_anchor"] = 0.1 * p_new + 0.9 * tr["p_anchor"]
            if self.reliable:
                clean = near_frac is None or near_frac[oi] < self.contam_frac
                shock = self._shape_break(raw.size_mm, tr.get("last_size", prev.size_mm))
                tr.update(last_size=tuple(raw.size_mm), source="measured" if clean else "near_robot")
                tentative_restart = (self.lifecycle and not tr["confirmed"]
                                     and (not prior_streak or tr["miss"]
                                          or t_now - tr["t_obs"] > .100001))
                if shock or ti in recovered or tentative_restart:
                    # Neither a merge/split nor a reversal across missing
                    # frames establishes a current velocity.
                    # Keep the measured obstacle, discard inherited motion and support.
                    tr["source"] = ("shape_break" if shock else
                                    "tentative_reacquired" if tentative_restart else "reacquired")
                    p_new = base_o.copy()
                    tr["p_anchor"] = p_new.copy()
                    v_new, sv_new = np.zeros(3), np.zeros(3)
                    tr["omega"] = p01_new = 0.
                    p00_new, p11_new = self.r_pos ** 2, .16
                    vel_std = .4
                    moving, move_streak, stop_streak = False, 0, 0
                if self.lifecycle and (shock or ti in recovered or tentative_restart or moving or tr["obs"].touches_edge):
                    tr.pop("empty_baseline", None)
                if shock or ti in recovered or tentative_restart or (tr["moving"] and not moving) or tr.get("lost_motion"):
                    tr.pop("lost_motion", None)
                    self._forget_support(tr)
                if self.lifecycle:
                    consecutive = (prior_streak > 0 and not shock and ti not in recovered
                                   and not tr["miss"] and 0 < t_now - tr["t_obs"] <= .100001)
                    tr["hit_streak"] = prior_streak + 1 if consecutive else 1
                    needed = self.confirm_moving if moving and consecutive else self.confirm
                    if not tr["confirmed"] and tr["hit_streak"] >= needed:
                        tr["confirmed"] = tr["just_confirmed"] = True
                if (clean and not shock and occlusion is not None
                        and not self._shape_break(raw.size_mm, sz_new)
                        and self.occluded_fraction(raw, occlusion) < self.free_frac):
                    accepted.add(ti)
                elif not self._verified(tr):
                    self._forget_support(tr)
            if moving:
                tr["was_moving"] = True
                tr["p_anchor"] = p_new.copy()

            n_vec = R_new[:, 2]
            c_cam = p_new + n_vec * (h_new / 2000.0)
            t_cam = p_new + n_vec * (h_new / 1000.0)
            if tr.get("rel") and max(abs(max(sz_new[:2]) - max(sz_raw[:2])), abs(min(sz_new[:2]) - min(sz_raw[:2])),
                                     abs(sz_new[2] - sz_raw[2])) < 8.0:
                tr["rel"] = False                # đã co về đúng cỡ phát hiện: được phép giữ lại khi bị che
            o_new = Obstacle(
                c_cam, t_cam, sz_new, yaw_new, R_new, raw.area_px, raw.touches_edge,
                None if (self.K is not None and self.D is not None) else raw.poly_px,
                None if (self.K is not None and self.D is not None) else raw.foot_px,
                raw.kind,
                v_new.copy() if moving else np.zeros(3),
                vel_std,
                sv_new.copy() if moving else np.zeros(3),
                tr["omega"] if moving else 0.0,
                moving, max(0.0, t_now - tr["t0"]),
            )
            tr.update({
                "obs": o_new, "p": p_new, "p_raw": base_o.copy(), "v": v_new, "sv": sv_new,
                "raw_xy": tuple(sorted(raw.size_mm[:2])),
                **({"raw_R": raw.R_cam.copy(), "raw_size": tuple(raw.size_mm),
                    "raw_stamp": t_now} if self._coherent and
                    (near_frac is None or near_frac[oi] < self.contam_frac) else
                   ({"raw_stamp": None} if self._coherent else {})),
                "l_med": l_med, "w_med": w_med, "h_med": h_med,
                "p00": p00_new, "p01": p01_new, "p11": p11_new,
                "t": t_now, "t_obs": t_now, "seen": seen, "miss": 0,
                "moving": moving, "move_streak": move_streak, "stop_streak": stop_streak,
            })

        # 3b. Xác nhận tự do: thấy rõ (khớp phát hiện), có mặt nạ robot và khối bao gần như không chạm mặt nạ
        if occlusion is not None:
            for ti, tr in enumerate(self.tracks):
                if (ti in matched_tr and ti not in occ and cover.get(ti, 1.0) < self.free_frac
                        and (not self.reliable or ti in accepted)):
                    if tr.get("free", 0) > 0:
                        tr["free_t"] = tr.get("free_t", 0.0) + min(max(t_now - tr.get("t_free", t_now), 0.0), 0.2)
                    tr["free"] = tr.get("free", 0) + 1
                    tr["t_vis"] = tr["t_free"] = t_now
                    tr["sz_free"], tr["v_free"] = tuple(float(v) for v in tr["obs"].size_mm), tr["v"].copy()
                    if empty_fn is not None:
                        eh = tr.setdefault("e_hist", deque())
                        empty, area = self.empty_count(tr["obs"], occlusion, empty_fn)
                        eh.append((t_now, empty))
                        if self.lifecycle and area >= 40 and not tr["moving"] and not tr["obs"].touches_edge:
                            tr["empty_baseline"] = empty / area
                        while eh[0][0] < t_now - self.e0_win_s:
                            eh.popleft()
                        tr["e0"] = min(q[1] for q in eh)
                    tr["obs"].occluded = False

        # 4. Tạo track mới cho phát hiện chưa khớp (trừ mảnh vụn của vật đang bị che: gộp vào vật đó)
        held = [self.tracks[ti]["obs"] for ti in occ if ti < len(self.tracks) and self.tracks[ti]["obs"].occluded]
        absorb_m = self.occ_absorb_mm / 1000.0
        for oi, raw in enumerate(obs):
            if oi not in used_obs and held and any(self._inside_footprint(h, obs_bases[oi], absorb_m) for h in held):
                used_obs.add(oi)
        for oi, raw in enumerate(obs):
            if oi not in used_obs:
                base0 = obs_bases[oi]
                l0, w0, h0 = (float(v) for v in raw.size_mm)
                oc = Obstacle(
                    raw.center_cam.copy(), raw.top_center_cam.copy(), (l0, w0, h0), float(raw.yaw_rad),
                    raw.R_cam.copy(), int(raw.area_px), bool(raw.touches_edge),
                    raw.poly_px, raw.foot_px, raw.kind,
                    np.zeros(3), 0.4, np.zeros(3), 0.0, False, 0.0,
                )
                self.tracks.append({
                    "id": self.next_id, "obs": oc,
                    "p": base0.copy(), "p_anchor": base0.copy(), "p_raw": base0.copy(),
                    "raw_xy": tuple(sorted(raw.size_mm[:2])),
                    **({"raw_R": raw.R_cam.copy(), "raw_size": tuple(raw.size_mm),
                        "raw_stamp": t_now} if self._coherent and
                        (near_frac is None or near_frac[oi] < self.contam_frac) else {}),
                    "v": np.zeros(3), "sv": np.zeros(3),
                    "l_hist": deque([l0], maxlen=self.h_median_win),
                    "w_hist": deque([w0], maxlen=self.h_median_win),
                    "h_hist": deque([h0], maxlen=self.h_median_win),
                    "l_med": l0, "w_med": w0, "h_med": h0,
                    "p00": self.r_pos ** 2, "p01": 0.0, "p11": 0.16,
                    "t": t_now, "t_obs": t_now, "t0": t_now, "t_vis": t_now, "free": 0, "seen": 1, "miss": 0,
                    "moving": False, "move_streak": 0, "stop_streak": 0, "omega": 0.0,
                    **(dict(hit_streak=1, confirmed=self.confirm <= 1,
                            just_confirmed=self.confirm <= 1,
                            source="near_robot" if near_frac is not None and near_frac[oi] >= self.contam_frac
                            else "measured") if self.lifecycle else {}),
                })
                self.next_id += 1

        live, expired = [], []
        for tr in self.tracks:
            if self.reliable and tr.get("clear_count", 0) >= 2:
                self.clear_expired += 1
                expired.append(tr)
            elif tr["miss"] <= self.hold or t_now - tr["t_obs"] < self.hold_s - 1e-6:
                live.append(tr)
            else:
                expired.append(tr)
        self.tracks = live
        if self.lifecycle:
            self.tentative_suppressed = sum(not tr["confirmed"] for tr in live)
        if self.reassociate:
            self._restore_static_ids(expired, t_now)
        return self._published()


# ----------------------------------------------------------------------------- làn nhanh (ảnh giảm mẫu)
PX_LEN = ("open_px", "close_px", "edge_px", "trim_px", "guard_px", "resid_px")
PX_AREA = ("top_min_px", "edge_min_hole_px")
PX_KERNEL = ("open_px", "close_px")             # cỡ nhân (không phải bán kính 2·px + 1 như edge/trim/guard)


def scale_px(name, v, k):
    """Tham số tính bằng pixel HD -> pixel của ảnh giảm mẫu k lần (độ dài chia k, diện tích chia k²; ≥ 1 nếu ≥ 1)."""
    if k <= 1 or name not in PX_LEN + PX_AREA:
        return v
    if name in PX_KERNEL:            # cỡ nhân hình thái: phải LẺ (nhân chẵn lệch tâm làm co mặt nạ ~7 %, thử 17/12)
        return max(1, 2 * int(round((int(v) / k - 1) / 2)) + 1) if int(v) >= 1 else 0
    d = k * k if name in PX_AREA else k
    return max(1, int(round(int(v) / d))) if int(v) >= 1 else 0


def scale_detect_params(p, k):
    import copy
    q = copy.copy(p)
    for name in PX_LEN + PX_AREA:
        if hasattr(q, name):
            setattr(q, name, scale_px(name, getattr(q, name), k))
    return q


def background_decimated(bg, k):
    """Ảnh nền HD -> ảnh nền cho ảnh vào giảm mẫu k lần (cùng hệ ảnh màu): như depth_filter decimate (điểm gần nhất
    trong khối k×k), độ nhiễu lớn nhất trong khối, K co k lần, vùng làm việc co k lần."""
    import copy

    from .preprocess import decimate_min
    from .ros_utils import scale_K
    depth = decimate_min(bg.depth, k)
    h, w = depth.shape
    sig = bg.sigma[:h * k, :w * k].reshape(h, k, w, k).max(axis=(1, 3)).astype(np.float32)
    meta = copy.deepcopy(bg.meta)
    if meta.get("workspace_roi"):
        meta["workspace_roi"] = [int(v) // k for v in meta["workspace_roi"]]
    meta["decimated_from"] = list(bg.depth.shape[::-1])
    return Background(depth, sig, scale_K(bg.K, k), np.asarray(bg.D, float), bg.plane, meta)


def distinct_boxes(tracked, tracks, count, K=None, D=None, *, compact=False):
    """Coalesce redundant static volumes without changing the Kalman tracks.

    A fresh pair must have exact containment. For a held fragment we may
    expand the fresh box by <=5 mm per face in the legacy profile. T21
    uses an asymmetric union with bounded volume and per-face growth.
    Never shrink coverage, extrapolate motion or recursively grow a union.
    """
    states = {t["id"]: t for t in tracks}
    eligible = []
    for oid, box in tracked:
        t = states[oid]
        if ((t["miss"] or t.get("t") == t.get("t_obs")) and not t["moving"]
                and not t.get("move_streak") and not box.occluded
                and not box.is_moving and (compact or not box.touches_edge)
                and all(x > 0 and math.isfinite(x) for x in box.size_mm)):
            eligible.append((bool(t["miss"]), oid, box))
    parents, hidden, expanded = [], set(), {}
    for held, oid, box in sorted(eligible):
        half = np.asarray(box.size_mm) * .5
        for pid, parent, limit in parents:
            # Scene sync can ignore edge boxes. Never hide an interior box
            # inside an edge box. Two fresh edge fragments remain independent.
            if (parent.kind != box.kind or pid in expanded
                    or parent.touches_edge != box.touches_edge
                    or (box.touches_edge and not held)):
                continue
            axes = parent.R_cam.T
            offset = np.abs(axes @ (box.center_cam - parent.center_cam)) * 1000
            if not np.all(offset <= limit):
                continue
            required = offset + np.abs(axes @ box.R_cam) @ half
            if np.all(required <= limit + 1e-6):
                count("contained_static_samples")
            elif compact and held and K is not None and D is not None:
                # In parent axes the union contains all eight corners of
                # BOTH boxes. Move only protruding faces, never clip a corner.
                delta = axes @ (box.center_cam - parent.center_cam) * 1000
                radius = np.abs(axes @ box.R_cam) @ half
                lo = np.minimum(-limit, delta - radius)
                hi = np.maximum(limit, delta + radius)
                # JSON rounds centers to 0.1 mm and quaternion components
                # to 1e-5. Allow for projected center error (sqrt(3)*0.05)
                # and rotation rounding, then round the extent OUTWARD.
                # Charge this allowance against both expansion limits.
                raw_span = hi - lo
                margin = .09 + .00003 * np.linalg.norm(raw_span)
                span = np.ceil((raw_span + 2 * margin) * 10.) / 10.
                growth = np.maximum(-limit - lo, hi - limit) + (span - raw_span) / 2.
                if (not np.all(growth <= 15.)
                        or not np.prod(span) <= 1.2 * np.prod(2 * limit)):
                    continue
                center = parent.center_cam + parent.R_cam @ (hi + lo) / 2000.
                top = center + parent.R_cam[:, 2] * span[2] / 2000.
                poly, foot = _project_box_px(center, parent.R_cam, span, K, D)
                expanded[pid] = replace(parent, center_cam=center, top_center_cam=top,
                                        size_mm=tuple(span), poly_px=poly, foot_px=foot,
                                        vel_std_mps=max(parent.vel_std_mps, box.vel_std_mps))
                count("covered_held_samples")
            elif held and K is not None and D is not None and np.all(required <= limit + 5.):
                size = tuple(2 * np.maximum(required, limit))
                top = parent.center_cam + parent.R_cam[:, 2] * size[2] / 2000
                poly, foot = _project_box_px(parent.center_cam, parent.R_cam, size, K, D)
                expanded[pid] = replace(parent, size_mm=size, top_center_cam=top,
                                        poly_px=poly, foot_px=foot,
                                        vel_std_mps=max(parent.vel_std_mps, box.vel_std_mps))
                count("covered_held_samples")
            else:
                continue
            hidden.add(oid)
            break
        else:
            if not held:
                parents.append((oid, box, half))
    return [(oid, expanded.get(oid, box)) for oid, box in tracked if oid not in hidden]
