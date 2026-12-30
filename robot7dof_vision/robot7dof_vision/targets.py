"""Vật gắp: mặt nạ YOLO-seg + ảnh độ sâu đã lọc -> tâm 3D, chiều cao, góc xoay, bề rộng chỗ kẹp (hệ camera).

Phần lõi không phụ thuộc ROS và ultralytics (để kiểm thử). Node ROS: yolo_detector.py.

Cải tiến v4:
  1. Đo trên ROI cục bộ quanh đa giác (nhanh hơn ~5–10x), cache sẵn plane_basis và kernel OpenCV.
  2. Xói mòn lùi bậc (_erode_core) xét giao với mặt nạ có độ sâu (z > 0), tránh lỗi rỗng khi có lỗ độ sâu.
  3. Bảo vệ sau trim_edge() (n_trim >= 5) và trước cv2.minAreaRect() (len(Pm) >= 3) cho hộp hẹp 28x28 mm.
  4. Tắt kiểm tra tròn khi round_circ >= 1.0 (giữ nguyên góc yaw cho hộp vuông 28x28x92 mm).
  5. TargetSmoother: luôn tính grasp_width theo min(L, W) và không phát trùng mục ok=False tại track đang giữ.
"""
from collections import deque
import dataclasses
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

from .board_ref import OffsetEstimator, background_reference, shift_depth, shift_plane
from .color_pose import nominal_faces
from .pose_symmetry import square_yaw, square_delta
from .obstacles import largest_blob, local_height, plane_basis, trim_edge


def _wrap_half_pi(ang):
    """Đưa hiệu góc của hình hộp đối xứng 180° về [-pi/2, pi/2)."""
    return (ang + math.pi / 2.0) % math.pi - math.pi / 2.0


def _small_median(seq):
    s = sorted(seq)
    n = len(s)
    mid = n >> 1
    return float(s[mid]) if (n & 1) else 0.5 * float(s[mid - 1] + s[mid])


def _rot_around_n(R_cam, d_rad):
    c, s = math.cos(d_rad), math.sin(d_rad)
    dl = c * R_cam[:, 0] + s * R_cam[:, 1]
    ds = -s * R_cam[:, 0] + c * R_cam[:, 1]
    return np.column_stack([dl, ds, R_cam[:, 2]])


def _poly_centroid(poly):
    """Tâm hình học (u, v) của đa giác trên ảnh màu; trả về None nếu rỗng."""
    if poly is None or len(poly) == 0:
        return None
    arr = np.asarray(poly, np.float32).reshape(-1, 2)
    return arr.mean(axis=0) if len(arr) else None


@dataclass
class TargetParams:
    erode_px: int = 3             # co mặt nạ trước khi lấy độ sâu (lùi bậc 3 -> 1 -> 0 nếu vật nhỏ)
    min_points: int = 40          # ít điểm có độ sâu hơn thì không đo
    top_percentile: float = 92.0  # phân vị đỉnh: giữ trên mặt phẳng đỉnh ngay cả khi hộp cao ở mép ảnh
    top_tol_mm: float = 4.0       # mặt trên: điểm cao hơn (đỉnh − top_tol) ...
    top_tol_rel: float = 0.05     # ... hoặc (1 − 5 %) chiều cao, lấy cái lớn hơn
    top_tol_max_mm: float = 6.0   # ... nhưng không quá 6 mm
    trim_px: int = 1              # co mặt trên 1 điểm ảnh rồi bù lại (bỏ điểm lẫn ở mép)
    round_circ: float = 0.80      # >= 1.0: tắt nhận dạng trụ tròn (giữ nguyên yaw cho hộp vuông 28x28)
    ring_in_px: int = 8           # vành khớp mặt ván tại chỗ (khi không có ảnh nền)
    ring_out_px: int = 30
    max_grip_mm: float = 50.0     # bề rộng chỗ kẹp tối đa (tay kẹp mở 60, chừa 10)
    min_grip_mm: float = 12.0     # tay kẹp khép tối thiểu 10, chừa 2
    grow_px: int = 4              # nở mặt nạ YOLO trước khi lấy MẶT TRÊN: viền YOLO hụt 2 px làm đo thiếu ~4 mm; phần nở thừa
                                  # rơi xuống mặt ván nên bị loại theo độ cao (vật bên cạnh thì trừ theo mặt nạ của nó)


@dataclass
class Target:
    cls: int
    name: str
    conf: float
    ok: bool                                      # đo được (đủ điểm có độ sâu, có mặt ván)
    reason: str = ""                              # vì sao không đo được / không gắp được
    top_center_cam: np.ndarray = None             # tâm mặt trên, hệ quang học ảnh màu, m
    center_cam: np.ndarray = None                 # tâm khối (giữa đáy và đỉnh), m
    size_mm: tuple = (0.0, 0.0, 0.0)              # (dài, rộng, cao)
    yaw_rad: float = 0.0                          # góc cạnh dài so với e1 của mặt ván, [-90°, 90°)
    R_cam: np.ndarray = None                      # cột: cạnh dài, cạnh ngắn, pháp tuyến ván (lên)
    round: bool = False
    graspable: bool = False
    valid_pct: float = 0.0                        # % điểm trong mặt nạ (đã co) có độ sâu
    poly_px: list = field(default_factory=list)   # viền mặt nạ YOLO trên ảnh màu
    area_px: int = 0
    stable: bool = False                          # True khi đã qua lọc ổn định đủ khung cho pick_place
    square_sym: bool = False                      # confirmed equal nominal face edges only
    observed: bool = True                         # false for held, unobserved track
    pose_src: str = "depth"                       # tâm ngang + góc lấy từ: "color" (cạnh trên ảnh màu, color_pose.py) | "depth"

    def to_dict(self):
        d = {
            "cls": self.cls,
            "name": self.name,
            "conf": round(float(self.conf), 3),
            "ok": self.ok,
            "reason": self.reason,
            "valid_pct": round(float(self.valid_pct), 1),
            "area_px": int(self.area_px),
            "poly_px": [[int(round(u)), int(round(v))] for u, v in self.poly_px],
            "stable": bool(self.stable),
            "observed": bool(self.observed),
            "square_sym": bool(self.square_sym),
        }
        if self.ok:
            d.update({
                "top_center_cam_m": [round(float(v), 4) for v in self.top_center_cam],
                "center_cam_m": [round(float(v), 4) for v in self.center_cam],
                "size_mm": [round(float(v), 1) for v in self.size_mm],
                "grasp_width_mm": round(float(min(self.size_mm[0], self.size_mm[1])), 1),
                "yaw_deg": round(float(np.degrees(self.yaw_rad)), 1),
                "R_cam": [[round(float(v), 5) for v in r] for r in self.R_cam],
                "round": self.round,
                "graspable": self.graspable,
                "pose_src": self.pose_src,
            })
        return d


def refine_by_color(t: Target, fitter, bgr, nominal_mm, min_grip_mm=12.0, max_grip_mm=50.0) -> bool:
    """Thay tâm ngang, góc xoay và cạnh của t bằng kết quả khớp cạnh mặt trên trên ảnh màu; độ cao giữ theo độ sâu.
    False (t giữ nguyên) nếu vật không đúng cỡ danh định hoặc không khớp được đủ rõ."""
    if not t.ok or t.R_cam is None:
        return False
    lw = nominal_faces(t.size_mm, nominal_mm)
    f = None if lw is None else fitter.fit(bgr, t.top_center_cam, t.R_cam, lw, t.size_mm[2], t.poly_px)
    if f is None:
        return False
    R = t.R_cam
    t.top_center_cam = t.top_center_cam + (f.dx_mm * R[:, 0] + f.dy_mm * R[:, 1]) / 1000.0
    t.center_cam = t.top_center_cam - R[:, 2] * (t.size_mm[2] / 2000.0)
    # Exact equal nominal sides really are 90-degree symmetric. Preserve
    # rectangular orientations; rotate R together with the chosen yaw.
    t.square_sym = math.isclose(lw[0], lw[1], rel_tol=0.0, abs_tol=1e-6)
    raw_yaw = t.yaw_rad + f.dyaw_rad
    canonical = square_yaw(raw_yaw) if t.square_sym else _wrap_half_pi(raw_yaw)
    t.R_cam = _rot_around_n(R, f.dyaw_rad + canonical - raw_yaw)
    t.yaw_rad = canonical
    t.size_mm = (float(lw[0]), float(lw[1]), t.size_mm[2])
    t.round = False
    t.graspable = min_grip_mm <= lw[1] <= max_grip_mm
    if t.graspable:
        t.reason = ""
    t.pose_src = "color"
    return True


def rasterize(poly_px, shape):
    """Đa giác (N x 2, điểm ảnh) -> mặt nạ bool."""
    m = np.zeros(shape, np.uint8)
    p = np.asarray(poly_px, np.float32).reshape(-1, 2)
    if len(p) >= 3:
        cv2.fillPoly(m, [np.round(p).astype(np.int32)], 1)
    return m.astype(bool)


def _robust_plane(P, iters=3, thr_m=0.004):
    """Khớp mặt phẳng bền vững (bỏ điểm xa). Trả về [nx, ny, nz, d], n hướng về camera."""
    keep = np.ones(len(P), bool)
    for t in [0.02] + [thr_m] * iters:
        c = P[keep].mean(0)
        _, _, vt = np.linalg.svd(P[keep] - c, full_matrices=False)
        n = vt[2]
        dist = (P - c) @ n
        med = np.median(dist[keep])
        keep = np.abs(dist - med) < t
        if keep.sum() < 20:
            return None
    c = P[keep].mean(0)
    _, _, vt = np.linalg.svd(P[keep] - c, full_matrices=False)
    n = vt[2]
    if n @ (-c) < 0:
        n = -n
    return np.array([n[0], n[1], n[2], -n @ c])


class TargetMeasurer:
    """Đo vật gắp từ mặt nạ YOLO-seg (v4: ROI cục bộ, cache basis, xói mòn xét độ sâu)."""

    def __init__(self, K, D, rays, plane=None, params: TargetParams = None, bg_depth=None):
        self.bg_depth = bg_depth
        self.K = np.asarray(K, float)
        self.D = np.asarray(D, float)
        self.rx, self.ry = rays
        self.plane = None if plane is None else np.asarray(plane, float)
        self._basis = plane_basis(self.plane) if self.plane is not None else None
        self.p = params or TargetParams()
        self._ker_cache = {}
        if self.plane is not None and self.bg_depth is not None:
            # chỗ robot / đồ vật che mặt ván lúc chụp nền: nền ở đó không phải mặt ván -> bỏ, đo theo mặt phẳng ván
            n, d0 = self.plane[:3], float(self.plane[3])
            zp = (-d0 * 1000.0) / (self.rx * n[0] + self.ry * n[1] + n[2])
            self.bg_depth = np.where(self.bg_depth.astype(np.float32) < zp - 15.0, 0, self.bg_depth).astype(np.uint16)
        self._base = (self.plane, self.bg_depth)      # nền lúc chụp, chưa dịch
        self._align = None
        self.shift = 0.0

    def track_background(self, depth16):
        """So mặt ván đang thấy với ảnh nền, dịch ảnh nền theo độ trôi độ sâu (gọi ~1 lần/giây). True nếu vừa đổi."""
        if self._base[0] is None or self._base[1] is None:
            return False
        if self._align is None:
            ref = background_reference(self._base[1], self._base[0], (self.rx, self.ry))
            self._align = OffsetEstimator(ref, max_abs=0.025, max_step=0.01) if ref is not None else False
        if not self._align:
            return False
        v = self._align.update(np.asarray(depth16, np.uint16))
        if v is None or abs(v - self.shift) < 0.0008:
            return False
        self.shift = float(v)
        self.plane = shift_plane(self._base[0], self.shift)
        self.bg_depth = shift_depth(self._base[1], self.shift)
        self._basis = plane_basis(self.plane)
        return True

    def _get_ker(self, key, fn):
        k = self._ker_cache.get(key)
        if k is None:
            k = fn()
            self._ker_cache[key] = k
        return k

    @staticmethod
    def _points(mask, z, rx, ry):
        ok = mask & (z > 0)
        zk = z[ok]
        return np.stack([rx[ok] * zk, ry[ok] * zk, zk], 1).astype(np.float64), ok

    @staticmethod
    def _height(P, ok, z, bgz, n, d0):
        if bgz is None:
            return (P @ n + d0) * 1000.0
        return local_height(P, z[ok], bgz[ok], n, d0)

    def _erode_core(self, m_u8, m_bool, z_valid):
        """Xói mòn lùi bậc (erode_px -> 1 -> 0) kiểm tra trên số điểm THỰC SỰ CÓ ĐỘ SÂU."""
        p = self.p
        if p.erode_px <= 0:
            return m_bool
        steps = [p.erode_px] if p.erode_px == 1 else [p.erode_px, 1]
        for r in steps:
            ke = self._get_ker(("rect", r), lambda r_=r: np.ones((2 * r + 1,) * 2, np.uint8))
            er = cv2.erode(m_u8, ke) > 0
            if int(np.count_nonzero(er & z_valid)) >= p.min_points:
                return er
        return m_bool

    def local_plane(self, mask_u8, z, rx, ry):
        p = self.p
        ko = self._get_ker(
            ("ell", p.ring_out_px),
            lambda: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * p.ring_out_px + 1,) * 2),
        )
        ki = self._get_ker(
            ("ell", p.ring_in_px),
            lambda: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * p.ring_in_px + 1,) * 2),
        )
        ring = (cv2.dilate(mask_u8, ko) > 0) & (cv2.dilate(mask_u8, ki) == 0)
        P, _ = self._points(ring, z, rx, ry)
        return None if len(P) < 100 else _robust_plane(P)

    def measure(self, cls, name, conf, poly_px, depth16, other_masks=None):
        p = self.p
        z_all = np.asarray(depth16, np.uint16)
        H, W = z_all.shape
        poly = np.asarray(poly_px, np.float32).reshape(-1, 2)
        t = Target(int(cls), str(name), float(conf), False, poly_px=poly.tolist(), area_px=0)
        if len(poly) < 3 or not np.all(np.isfinite(poly)):
            t.reason = "mặt nạ rỗng"
            return t

        pad = (p.ring_out_px + 2) if self.plane is None else (max(p.erode_px, p.grow_px) + 4)
        x0 = max(int(math.floor(float(poly[:, 0].min()))) - pad, 0)
        y0 = max(int(math.floor(float(poly[:, 1].min()))) - pad, 0)
        x1 = min(int(math.ceil(float(poly[:, 0].max()))) + pad + 1, W)
        y1 = min(int(math.ceil(float(poly[:, 1].max()))) + pad + 1, H)
        if x1 <= x0 or y1 <= y0:
            t.reason = "mặt nạ ngoài khung hình"
            return t

        m_u8 = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillPoly(m_u8, [np.rint(poly - np.array([x0, y0], np.float32)).astype(np.int32)], 1)
        t.area_px = int(cv2.countNonZero(m_u8))
        if t.area_px == 0:
            t.reason = "mặt nạ rỗng"
            return t

        sl = (slice(y0, y1), slice(x0, x1))
        m = m_u8.astype(bool)
        z = z_all[sl].astype(np.float32) * 0.001
        rx, ry = self.rx[sl], self.ry[sl]
        bgz = None if (self.bg_depth is None or self.plane is None) else self.bg_depth[sl]

        core = self._erode_core(m_u8, m, z > 0)
        P, ok = self._points(core, z, rx, ry)
        t.valid_pct = 100.0 * int(np.count_nonzero(ok)) / max(int(np.count_nonzero(core)), 1)
        if len(P) < p.min_points:
            t.reason = f"ít điểm có độ sâu ({len(P)})"
            return t

        plane = self.plane
        if plane is None:
            zz = z.copy()
            if other_masks is not None:
                zz[other_masks[sl]] = 0
            plane = self.local_plane(m_u8, zz, rx, ry)
            if plane is None:
                t.reason = "không có mặt ván (thiếu ảnh nền và vành quanh vật thiếu độ sâu)"
                return t
            e1, e2, n = plane_basis(plane)
        else:
            e1, e2, n = self._basis
        d0 = float(plane[3])

        hgt = self._height(P, ok, z, bgz, n, d0)
        top = float(np.percentile(hgt, float(p.top_percentile) if len(P) >= 60 else 90.0))
        if top < 3.0:
            t.reason = f"không cao hơn mặt ván ({top:.1f} mm)"
            return t

        tol = max(p.top_tol_mm, min(p.top_tol_rel * top, p.top_tol_max_mm))
        mg = m
        if p.grow_px > 0:
            g = int(p.grow_px)
            mg = cv2.dilate(m_u8, self._get_ker(("rect", g), lambda: np.ones((2 * g + 1,) * 2, np.uint8))) > 0
            if other_masks is not None:
                mg &= ~other_masks[sl] | m
        Pf, okf = self._points(mg, z, rx, ry)
        hf = self._height(Pf, okf, z, bgz, n, d0)
        sel = largest_blob(okf, (hf > top - tol) & (hf < top + tol))
        pad_mm = 0.0
        n_sel = int(np.count_nonzero(sel))
        if n_sel >= 15:
            sel_t = trim_edge(okf, sel, p.trim_px)
            n_trim = int(np.count_nonzero(sel_t))
            if n_trim >= 5:
                if n_trim < n_sel:
                    pad_mm = 2.0 * p.trim_px * float(np.median(Pf[sel, 2])) / self.K[0, 0] * 1000.0
                Pm = Pf[sel_t]
                top = float(np.median(hf[sel_t]))
            else:
                Pm = Pf[sel]
                top = float(np.median(hf[sel]))
        else:
            cand = P[hgt > top - tol]
            Pm = cand if len(cand) >= 5 else P

        if top < 3.0 or len(Pm) < 3:
            t.reason = f"mặt trên không đủ điểm ({len(Pm)}, h={top:.1f} mm)"
            return t

        uv = (np.column_stack([Pm @ e1, Pm @ e2]) * 1000.0).astype(np.float32)
        (cx, cy), (a, b), ang = cv2.minAreaRect(uv)
        L, W = (a, b) if a >= b else (b, a)
        yaw = _wrap_half_pi(math.radians(ang if a >= b else ang + 90.0))

        if p.round_circ >= 1.0:
            t.round = False
            L, W = L + pad_mm, W + pad_mm
        else:
            hull = cv2.convexHull(uv)
            hull_area = float(cv2.contourArea(hull))
            (_, _), r = cv2.minEnclosingCircle(uv)
            circ = hull_area / max(math.pi * r * r, 1e-6)
            t.round = bool(circ >= p.round_circ and (L - W) / max(L, 1e-6) < 0.15)
            if t.round:
                L = W = 2.0 * math.sqrt(hull_area / math.pi) + pad_mm
                yaw = 0.0
            else:
                L, W = L + pad_mm, W + pad_mm

        dl = math.cos(yaw) * e1 + math.sin(yaw) * e2
        ds = np.cross(n, dl)
        t.top_center_cam = cx / 1000.0 * e1 + cy / 1000.0 * e2 + float(np.median(Pm @ n)) * n
        t.center_cam = t.top_center_cam - n * (top / 2000.0)
        t.size_mm = (float(L), float(W), float(top))
        t.yaw_rad = float(yaw)
        t.R_cam = np.column_stack([dl, ds, n])
        t.ok = True
        if W > p.max_grip_mm:
            t.reason = f"rộng {W:.0f} mm > {p.max_grip_mm:.0f} mm, tay kẹp không ôm được"
        elif W < p.min_grip_mm:
            t.reason = f"rộng {W:.0f} mm < {p.min_grip_mm:.0f} mm, tay kẹp không kẹp chặt được"
        else:
            t.graspable = True
        return t


class TargetSmoother:
    """Làm mượt tọa độ 3D, kích thước và góc xoay vật gắp theo thời gian (phục vụ pick_place ổn định).

    - Ghép theo cùng lớp (`cls`) và khoảng cách tâm mặt trên (< match_m), không tạo ID đếm số lượng.
    - Phát ngay ở khung đầu tiên để obstacle_detector loại trừ vật gắp tức thì; gắn cờ `stable=True`
      khi đã quan sát liên tục >= `confirm_stable` khung.
    - Giữ ngắn `hold` khung khi YOLO rớt thoáng qua và không phát trùng bản ghi ok=False tại cùng vị trí.
    """

    def __init__(self, match_m=0.025, hold=3, confirm_stable=3, median_win=3,
                 alpha_pos=0.35, alpha_dim=0.30, pos_deadband_m=0.002,
                 dim_deadband_mm=2.0, yaw_deadband_deg=1.5,
                 min_grip_mm=12.0, max_grip_mm=50.0, basis=None):
        self.match_m = float(match_m)
        self.hold = max(0, int(hold))
        self.confirm_stable = max(1, int(confirm_stable))
        self.median_win = max(1, int(median_win))
        self.alpha_pos = float(alpha_pos)
        self.alpha_dim = float(alpha_dim)
        self.pos_deadband_m = float(pos_deadband_m)
        self.dim_deadband_mm = float(dim_deadband_mm)
        self.yaw_deadband_rad = math.radians(float(yaw_deadband_deg))
        self.min_grip_mm = float(min_grip_mm)
        self.max_grip_mm = float(max_grip_mm)
        self.basis = basis
        self.tracks = []
        self.color_hold = 15      # số khung giữ kết quả ảnh màu khi khung mới chỉ có độ sâu (thoáng che, chưa tới lượt khớp)

    def set_basis(self, basis):
        self.basis = None if basis is None else tuple(np.asarray(v, float) for v in basis)

    def set_grip_limits(self, min_grip_mm, max_grip_mm):
        self.min_grip_mm = float(min_grip_mm)
        self.max_grip_mm = float(max_grip_mm)

    def reset(self):
        self.tracks.clear()

    def _eval_graspable(self, w_mm):
        if w_mm > self.max_grip_mm:
            return False, f"rộng {w_mm:.0f} mm > {self.max_grip_mm:.0f} mm, tay kẹp không ôm được"
        if w_mm < self.min_grip_mm:
            return False, f"rộng {w_mm:.0f} mm < {self.min_grip_mm:.0f} mm, tay kẹp không kẹp chặt được"
        return True, ""

    def _smooth_dim(self, med_v, prev_v, fast_init=False):
        dv = abs(med_v - prev_v)
        if fast_init:
            a = 0.65
        elif dv <= self.dim_deadband_mm:
            a = 0.10
        elif dv > 12.0:
            a = 0.60
        else:
            a = self.alpha_dim
        return float(a * med_v + (1.0 - a) * prev_v)

    def update(self, targets):
        ok_list = [t for t in targets if t.ok and t.top_center_cam is not None and t.R_cam is not None]
        bad_list = [t for t in targets if not (t.ok and t.top_center_cam is not None and t.R_cam is not None)]

        pairs = []
        for ti, tr in enumerate(self.tracks):
            p_tr = tr["top"]
            cls_tr = tr["t"].cls
            for oi, o in enumerate(ok_list):
                if o.cls != cls_tr:
                    continue
                dd = float(np.linalg.norm(o.top_center_cam - p_tr))
                if dd < self.match_m:
                    pairs.append((dd, ti, oi))
        pairs.sort(key=lambda x: x[0])

        matched_tr = {}
        used_obs = set()
        for _, ti, oi in pairs:
            if ti in matched_tr or oi in used_obs:
                continue
            matched_tr[ti] = oi
            used_obs.add(oi)

        for ti, tr in enumerate(self.tracks):
            if ti not in matched_tr:
                tr["miss"] += 1
                tr["seen"] = 0  # reconfirm after a missed observation
                continue

            raw = ok_list[matched_tr[ti]]
            prev = tr["t"]
            seen = tr["seen"] + 1

            dp = float(np.linalg.norm(raw.top_center_cam - tr["top"]))
            color, was_color = raw.pose_src == "color", prev.pose_src == "color"
            tr["blind"] = 0 if color else tr.get("blind", 0) + 1
            if was_color and not color and dp < 0.010 and tr["blind"] <= self.color_hold:
                # khung này chỉ có độ sâu và vật chưa dời: giữ tâm, góc, cạnh từ ảnh màu, không kéo về số đo độ sâu lệch vài mm
                raw = dataclasses.replace(raw, top_center_cam=tr["top"].copy(), yaw_rad=prev.yaw_rad, size_mm=tuple(prev.size_mm[:2]) + (raw.size_mm[2],),
                                          round=False, pose_src="color", square_sym=prev.square_sym)
                dp = 0.0
            snap = raw.pose_src != prev.pose_src                 # đổi nguồn: nhận ngay, không trộn dần hai số đo lệch nhau
            ap = 0.12 if dp <= self.pos_deadband_m else (0.75 if dp > 0.010 else self.alpha_pos)
            ap = 1.0 if snap else ap
            top_new = ap * raw.top_center_cam + (1.0 - ap) * tr["top"]

            sz_raw = [float(v) for v in raw.size_mm]
            sz_prev = prev.size_mm
            is_round = bool(raw.round)
            if is_round:
                yaw_new = 0.0
                step_yaw = -prev.yaw_rad
            else:
                dyaw = _wrap_half_pi(raw.yaw_rad - prev.yaw_rad)
                ratio_raw = max(sz_raw[0], sz_raw[1]) / max(min(sz_raw[0], sz_raw[1]), 1.0)
                ratio_prev = max(sz_prev[0], sz_prev[1]) / max(min(sz_prev[0], sz_prev[1]), 1.0)
                if raw.square_sym and prev.square_sym:
                    # The raw canonical representative may cross +/-45 deg.
                    # Track the closest of the four equivalent directions.
                    dyaw = square_delta(raw.yaw_rad, prev.yaw_rad)
                elif not raw.square_sym and abs(dyaw) > math.pi / 4.0 and min(ratio_raw, ratio_prev) < 1.30:
                    sz_raw[0], sz_raw[1] = sz_raw[1], sz_raw[0]
                    dyaw = _wrap_half_pi(_wrap_half_pi(raw.yaw_rad + math.pi / 2.0) - prev.yaw_rad)
                ay = 0.12 if abs(dyaw) <= self.yaw_deadband_rad else 0.40
                step_yaw = (1.0 if snap else ay) * dyaw
                yaw_new = _wrap_half_pi(prev.yaw_rad + step_yaw)

            if snap:
                for key in ("l_hist", "w_hist"):
                    tr[key].clear()
                sz_prev = (sz_raw[0], sz_raw[1], sz_prev[2])
            for key, rv in (("l_hist", sz_raw[0]), ("w_hist", sz_raw[1]), ("h_hist", sz_raw[2])):
                dq = tr[key]
                if dq.maxlen != self.median_win:
                    dq = deque(dq, maxlen=self.median_win)
                    tr[key] = dq
                dq.append(rv)
            fast_init = seen <= self.median_win
            l_new = self._smooth_dim(_small_median(tr["l_hist"]), sz_prev[0], fast_init)
            w_new = self._smooth_dim(_small_median(tr["w_hist"]), sz_prev[1], fast_init)
            h_new = self._smooth_dim(_small_median(tr["h_hist"]), sz_prev[2], fast_init)
            if not is_round and w_new > l_new + 3.0:
                l_new, w_new = w_new, l_new
                tr["l_hist"], tr["w_hist"] = tr["w_hist"], tr["l_hist"]
                yaw_new = _wrap_half_pi(yaw_new + math.pi / 2.0)
                step_yaw += math.pi / 2.0
            elif is_round:
                l_new = w_new = 0.5 * (l_new + w_new)

            if self.basis is not None:
                e1, e2, n = self.basis
                dl = math.cos(yaw_new) * e1 + math.sin(yaw_new) * e2
                ds = np.cross(n, dl)
                R_new = np.column_stack([dl, ds, n])
            else:
                R_new = _rot_around_n(prev.R_cam, yaw_new - prev.yaw_rad)
            n_vec = R_new[:, 2]
            center_new = top_new - n_vec * (h_new / 2000.0)
            graspable, reason = self._eval_graspable(min(l_new, w_new))

            t_out = Target(
                cls=raw.cls,
                name=raw.name,
                conf=float(0.5 * raw.conf + 0.5 * prev.conf),
                ok=True,
                reason=reason,
                top_center_cam=top_new,
                center_cam=center_new,
                size_mm=(l_new, w_new, h_new),
                yaw_rad=yaw_new,
                R_cam=R_new,
                round=is_round,
                graspable=graspable,
                valid_pct=raw.valid_pct,
                poly_px=raw.poly_px,
                area_px=raw.area_px,
                stable=(seen >= self.confirm_stable),
                pose_src=raw.pose_src, square_sym=raw.square_sym,
            )
            tr.update({"t": t_out, "top": top_new, "seen": seen, "miss": 0})

        for oi, raw in enumerate(ok_list):
            if oi not in used_obs:
                l0, w0, h0 = (float(v) for v in raw.size_mm)
                t0 = Target(
                    cls=raw.cls, name=raw.name, conf=raw.conf, ok=True, reason=raw.reason,
                    top_center_cam=raw.top_center_cam.copy(), center_cam=raw.center_cam.copy(),
                    size_mm=(l0, w0, h0), yaw_rad=float(raw.yaw_rad), R_cam=raw.R_cam.copy(),
                    round=bool(raw.round), graspable=bool(raw.graspable), valid_pct=raw.valid_pct,
                    poly_px=list(raw.poly_px), area_px=int(raw.area_px),
                    stable=(self.confirm_stable <= 1), pose_src=raw.pose_src, square_sym=raw.square_sym,
                )
                self.tracks.append({
                    "t": t0, "top": t0.top_center_cam.copy(), "seen": 1, "miss": 0,
                    "l_hist": deque([l0], maxlen=self.median_win),
                    "w_hist": deque([w0], maxlen=self.median_win),
                    "h_hist": deque([h0], maxlen=self.median_win),
                })

        self.tracks = [tr for tr in self.tracks if tr["miss"] <= self.hold]

        tr_anchors = [
            (tr["t"].cls, c)
            for tr in self.tracks
            for c in (_poly_centroid(tr["t"].poly_px),)
            if c is not None
        ]
        filtered_bad = []
        for b in bad_list:
            bc = _poly_centroid(b.poly_px)
            if bc is not None and any(
                b.cls == cls_t and float(np.linalg.norm(bc - tc)) < 25.0
                for cls_t, tc in tr_anchors
            ):
                continue
            filtered_bad.append(b)

        # Held tracks remain visible for diagnostics, never advertise old
        # geometry as a freshly observed/graspable target.
        out = [dataclasses.replace(tr["t"], stable=False, graspable=False, observed=False)
               if tr["miss"] else tr["t"] for tr in self.tracks] + filtered_bad
        out.sort(key=lambda t: (not t.graspable, not t.stable, -t.conf))
        return out


def exclusion_mask(polys, shape, dilate_px=6):
    """Mặt nạ (bool) phủ các vật gắp, nở thêm dilate_px điểm ảnh: obstacle_detector bỏ qua vùng này."""
    m = np.zeros(shape, np.uint8)
    for poly in polys:
        p = np.asarray(poly, np.float32).reshape(-1, 2)
        if len(p) >= 3:
            cv2.fillPoly(m, [np.round(p).astype(np.int32)], 1)
    if dilate_px > 0 and m.any():
        m = cv2.dilate(m, np.ones((2 * dilate_px + 1,) * 2, np.uint8))
    return m.astype(bool)


# ----------------------------------------------------------------------------- nhãn YOLO-seg
def read_yolo_seg(path, w, h):
    """File nhãn YOLO-seg -> [(cls, đa giác N x 2 điểm ảnh)]. Dòng lỗi trả về cls = -1."""
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            s = line.split()
            if not s:
                continue
            try:
                c = int(s[0])
                v = np.array([float(x) for x in s[1:]], float)
            except ValueError:
                out.append((-1, np.zeros((0, 2))))
                continue
            if len(v) % 2:
                out.append((-1, np.zeros((0, 2))))
                continue
            out.append((c, v.reshape(-1, 2) * [w, h]))
    return out


def write_yolo_seg(path, items, w, h):
    """[(cls, đa giác N x 2 điểm ảnh)] -> file nhãn YOLO-seg (tọa độ chuẩn hóa 0–1, 6 chữ số)."""
    with open(path, "w", encoding="utf-8") as f:
        for c, poly in items:
            p = np.clip(np.asarray(poly, float).reshape(-1, 2) / [w, h], 0.0, 1.0)
            if len(p) < 3:
                continue
            f.write(f"{int(c)} " + " ".join(f"{x:.6f}" for x in p.ravel()) + "\n")


def read_xlabel_json(path, names):
    """Nhãn X-AnyLabeling (.json cạnh ảnh) -> ([(cls, đa giác N x 2 điểm ảnh)], [mô tả lỗi]). names: tên lớp theo đúng thứ tự số lớp."""
    import json
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    items, bad = [], []
    for s in d.get("shapes") or []:
        lb, kind = str(s.get("label", "")).strip(), s.get("shape_type", "polygon")
        if kind != "polygon":
            bad.append(f"vật '{lb}' vẽ kiểu {kind}, phải là đa giác (polygon)")
        elif lb not in names:
            bad.append(f"tên lớp '{lb}' không có trong danh sách {list(names)}")
        else:
            items.append((list(names).index(lb), np.asarray(s.get("points") or [], float).reshape(-1, 2)))
    return items, bad


def write_xlabel_json(path, items, names, w, h, image_name):
    """[(cls, đa giác điểm ảnh)] -> file nhãn X-AnyLabeling: mở thư mục ảnh là thấy và sửa được ngay, không phải nhập (import)."""
    import json
    shapes = [{"label": str(names[int(c)]), "score": None, "points": [[round(float(x), 2), round(float(y), 2)] for x, y in poly],
               "group_id": None, "description": "", "difficult": False, "shape_type": "polygon", "flags": {}, "attributes": {},
               "kie_linking": []} for c, poly in items if len(poly) >= 3]
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"version": "4.0.0", "flags": {}, "checked": False, "shapes": shapes, "imagePath": image_name, "imageData": None,
                   "imageHeight": int(h), "imageWidth": int(w)}, f, ensure_ascii=False, indent=2)


def simplify_poly(poly, eps_px=1.0):
    """Bớt đỉnh đa giác (Douglas–Peucker) để file nhãn gọn mà viền vẫn sát."""
    p = np.asarray(poly, np.float32).reshape(-1, 1, 2)
    if len(p) <= 8:
        return p.reshape(-1, 2)
    return cv2.approxPolyDP(p, eps_px, True).reshape(-1, 2)

def rejection(t, nominal):
    """T20 known-box profile. Check the depth measurement before any fitting."""
    if not t.observed:
        return "held"
    if not t.ok:
        return "unmeasured"
    if t.name != "hop":
        return "class"
    for value, shape in ((t.size_mm, (3,)), (t.center_cam, (3,)),
                         (t.top_center_cam, (3,)), (t.R_cam, (3, 3))):
        if np.shape(value) != shape or not np.isfinite(value).all():
            return "invalid"
    if (not math.isfinite(t.yaw_rad) or not 0 <= t.conf <= 1
            or min(t.size_mm) <= 0 or min(t.center_cam[2], t.top_center_cam[2]) <= 0
            or not np.allclose(t.R_cam.T @ t.R_cam, np.eye(3), atol=1e-4)
            or np.linalg.det(t.R_cam) <= 0):
        return "invalid"
    if nominal_faces(t.size_mm, nominal) is None:
        return "size"
    return None


def validated(targets, nominal, count, *, final=False):
    out = []
    for t in targets:
        reason = rejection(t, nominal)
        if reason:
            count(("target_output_" if final else "target_raw_") + reason)
        elif final and not t.stable:
            out.append(dataclasses.replace(t, graspable=False))
        else:
            out.append(t)
    return out
