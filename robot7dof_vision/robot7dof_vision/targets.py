"""Vật gắp: mặt nạ YOLO-seg + ảnh độ sâu đã lọc -> tâm 3D, chiều cao, góc xoay, bề rộng chỗ kẹp (hệ camera).

Phần lõi không phụ thuộc ROS và ultralytics (để kiểm thử). Node ROS: yolo_detector.py.

Ý tưởng
  1. Mặt nạ YOLO (vẽ ở độ phân giải ảnh màu, cùng lưới với ảnh độ sâu đã căn) được co lại vài điểm ảnh để tính
     chiều cao (ở mép, độ sâu lẫn giữa mặt vật và mặt ván); kích thước thì lấy trên mặt nạ đầy đủ.
  2. Mặt phẳng ván: lấy từ ảnh nền (capture_background) nếu có; nếu không, khớp tại chỗ trên một vành
     quanh vật (bỏ những điểm cao bất thường như vật bên cạnh).
  3. Chiều cao từng điểm = khoảng cách tới mặt ván. Chiều cao vật = phân vị 90. Mặt trên = điểm cao gần
     bằng đỉnh (như obstacles.py).
  4. Chiếu mặt trên xuống mặt ván -> khung chữ nhật nhỏ nhất: dài, rộng, góc cạnh dài. Tay kẹp khép theo
     cạnh ngắn, nên bề rộng chỗ kẹp = cạnh ngắn; góc kẹp = góc cạnh dài (hai ngón song song cạnh dài).
     Vật gần tròn (độ tròn cao, hai cạnh gần bằng nhau): góc xoay không có nghĩa, đặt 0.
  5. Tâm gắp = tâm khung trên mặt ván, nâng lên đúng chiều cao mặt trên.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from .obstacles import largest_blob, local_height, plane_basis, trim_edge


@dataclass
class TargetParams:
    erode_px: int = 3                # co mặt nạ trước khi lấy độ sâu (bỏ mép lẫn)
    min_points: int = 40             # ít điểm có độ sâu hơn thì không đo
    top_tol_mm: float = 4.0          # mặt trên: điểm cao hơn (đỉnh − top_tol) ...
    top_tol_rel: float = 0.05        # ... hoặc (1 − 5 %) chiều cao, lấy cái lớn hơn
    top_tol_max_mm: float = 6.0      # ... nhưng không quá 6 mm (điểm lẫn ở mép làm vật phình ra)
    trim_px: int = 1                 # co mặt trên 1 điểm ảnh rồi bù lại (bỏ điểm lẫn ở mép)
    round_circ: float = 0.80         # độ tròn từ đây trở lên + hai cạnh gần bằng: coi là tròn
    ring_in_px: int = 8              # vành khớp mặt ván tại chỗ (khi không có ảnh nền)
    ring_out_px: int = 30
    max_grip_mm: float = 50.0        # bề rộng chỗ kẹp tối đa (tay kẹp mở 60, chừa 10)
    min_grip_mm: float = 12.0        # tay kẹp khép tối thiểu 10, chừa 2


@dataclass
class Target:
    cls: int
    name: str
    conf: float
    ok: bool                          # đo được (đủ điểm có độ sâu, có mặt ván)
    reason: str = ""                  # vì sao không đo được / không gắp được
    top_center_cam: np.ndarray = None  # tâm mặt trên, hệ quang học ảnh màu, m
    center_cam: np.ndarray = None      # tâm khối (giữa đáy và đỉnh), m
    size_mm: tuple = (0.0, 0.0, 0.0)  # (dài, rộng, cao)
    yaw_rad: float = 0.0              # góc cạnh dài so với e1 của mặt ván, [-90°, 90°)
    R_cam: np.ndarray = None          # cột: cạnh dài, cạnh ngắn, pháp tuyến ván (lên)
    round: bool = False
    graspable: bool = False
    valid_pct: float = 0.0            # % điểm trong mặt nạ (đã co) có độ sâu
    poly_px: list = field(default_factory=list)   # viền mặt nạ YOLO trên ảnh màu
    area_px: int = 0

    def to_dict(self):
        d = {"cls": self.cls, "name": self.name, "conf": round(float(self.conf), 3), "ok": self.ok,
             "reason": self.reason, "valid_pct": round(float(self.valid_pct), 1), "area_px": int(self.area_px),
             "poly_px": [[int(round(u)), int(round(v))] for u, v in self.poly_px]}
        if self.ok:
            d.update({"top_center_cam_m": [round(float(v), 4) for v in self.top_center_cam],
                      "center_cam_m": [round(float(v), 4) for v in self.center_cam],
                      "size_mm": [round(float(v), 1) for v in self.size_mm],
                      "yaw_deg": round(float(np.degrees(self.yaw_rad)), 1),
                      "R_cam": [[round(float(v), 5) for v in r] for r in self.R_cam],
                      "round": self.round, "graspable": self.graspable})
        return d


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
    """Đo vật gắp từ mặt nạ. rx, ry: tia đã khử méo của mọi điểm ảnh (obstacles.pixel_rays)."""

    def __init__(self, K, D, rays, plane=None, params: TargetParams = None, bg_depth=None):
        """bg_depth: độ sâu ảnh nền (uint16 mm) để đo chiều cao so với ván ngay dưới vật; None = dùng mặt phẳng."""
        self.bg_depth = bg_depth
        self.K = np.asarray(K, float)
        self.D = np.asarray(D, float)
        self.rx, self.ry = rays
        self.plane = None if plane is None else np.asarray(plane, float)
        self.p = params or TargetParams()

    def _points(self, mask, z):
        ok = mask & (z > 0)
        return np.stack([self.rx[ok] * z[ok], self.ry[ok] * z[ok], z[ok]], 1).astype(np.float64), ok

    def _height(self, P, ok, z, bgz, n, d0):
        if bgz is None:
            return (P @ n + d0) * 1000.0
        return local_height(P, z[ok], bgz[ok], n, d0)

    def local_plane(self, mask, z):
        """Mặt ván khớp trên vành quanh vật (khi không có ảnh nền)."""
        p = self.p
        m8 = mask.astype(np.uint8)
        outer = cv2.dilate(m8, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * p.ring_out_px + 1,) * 2))
        inner = cv2.dilate(m8, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * p.ring_in_px + 1,) * 2))
        ring = (outer > 0) & (inner == 0)
        P, _ = self._points(ring, z)
        if len(P) < 100:
            return None
        # điểm vành phần lớn là mặt ván; vật bên cạnh nằm gần camera hơn -> bị loại như điểm ngoại lai
        return _robust_plane(P)

    def measure(self, cls, name, conf, poly_px, depth16, other_masks=None):
        p = self.p
        z_all = np.asarray(depth16, np.uint16)
        shape = z_all.shape
        mask = rasterize(poly_px, shape)
        t = Target(int(cls), str(name), float(conf), False, poly_px=[list(map(float, q)) for q in
                                                                      np.asarray(poly_px).reshape(-1, 2)],
                   area_px=int(mask.sum()))
        if t.area_px == 0:
            t.reason = "mặt nạ rỗng"
            return t
        # chỉ xử lý trong khung bao (nhanh)
        ys, xs = np.nonzero(mask)
        pad = p.ring_out_px + 2
        y0, y1 = max(ys.min() - pad, 0), min(ys.max() + pad + 1, shape[0])
        x0, x1 = max(xs.min() - pad, 0), min(xs.max() + pad + 1, shape[1])
        sl = (slice(y0, y1), slice(x0, x1))
        m = mask[sl]
        z = z_all[sl].astype(np.float32) / 1000.0
        rx, ry = self.rx[sl], self.ry[sl]
        bgz = None if (self.bg_depth is None or self.plane is None) else self.bg_depth[sl]
        saved = self.rx, self.ry
        self.rx, self.ry = rx, ry
        try:
            core = m
            if p.erode_px > 0:
                er = cv2.erode(m.astype(np.uint8), np.ones((2 * p.erode_px + 1,) * 2, np.uint8)) > 0
                if er.sum() >= p.min_points:
                    core = er
            P, ok = self._points(core, z)
            t.valid_pct = 100.0 * ok.sum() / max(core.sum(), 1)
            if len(P) < p.min_points:
                t.reason = f"ít điểm có độ sâu ({len(P)})"
                return t
            plane = self.plane
            if plane is None:
                zz = z.copy()
                if other_masks is not None:          # vật khác trong vành không được dùng làm mặt ván
                    zz[other_masks[sl]] = 0
                plane = self.local_plane(m, zz)
            if plane is None:
                t.reason = "không có mặt ván (thiếu ảnh nền và vành quanh vật thiếu độ sâu)"
                return t
            e1, e2, n = plane_basis(plane)
            d0 = float(plane[3])
            hgt = self._height(P, ok, z, bgz, n, d0)
            top = float(np.percentile(hgt, 90))
            if top < 3.0:
                t.reason = f"không cao hơn mặt ván ({top:.1f} mm)"
                return t
            # mặt trên: lấy trên mặt nạ ĐẦY ĐỦ (không co) để không hụt kích thước; điểm mép lẫn và mặt ván
            # thấp hơn nên tự bị loại bởi ngưỡng chiều cao
            tol = max(p.top_tol_mm, min(p.top_tol_rel * top, p.top_tol_max_mm))
            Pf, okf = self._points(m, z)
            hf = self._height(Pf, okf, z, bgz, n, d0)
            sel = largest_blob(okf, (hf > top - tol) & (hf < top + tol))
            pad = 0.0
            if sel.sum() >= 15:
                Pt = Pf[sel]
                sel_t = trim_edge(okf, sel, p.trim_px)
                if sel_t.sum() < sel.sum():
                    pad = 2.0 * p.trim_px * float(np.median(Pt[:, 2])) / self.K[0, 0] * 1000.0
                Pm = Pf[sel_t]
            else:
                Pt = Pm = P[hgt > top - tol]
            uv = (np.column_stack([Pm @ e1, Pm @ e2]) * 1000.0).astype(np.float32)
            if sel.sum() >= 15:                  # chiều cao = trung vị phần lõi mặt trên (không phải phân vị 90)
                top = float(np.median(hf[sel_t]))
            (cx, cy), (a, b), ang = cv2.minAreaRect(uv)
            hull = cv2.convexHull(uv)
            hull_area = float(cv2.contourArea(hull))
            (_, _), r = cv2.minEnclosingCircle(uv)
            L, W = (a, b) if a >= b else (b, a)
            yaw = np.radians(ang if a >= b else ang + 90.0)
            yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2
            circ = hull_area / max(np.pi * r * r, 1e-6)
            t.round = bool(circ >= p.round_circ and (L - W) / max(L, 1e-6) < 0.15)
            if t.round:
                L = W = 2.0 * np.sqrt(hull_area / np.pi) + pad
                yaw = 0.0
            else:
                L, W = L + pad, W + pad
            dl = np.cos(yaw) * e1 + np.sin(yaw) * e2
            ds = np.cross(n, dl)
            t.top_center_cam = cx / 1000.0 * e1 + cy / 1000.0 * e2 + float(np.median(Pt @ n)) * n
            t.center_cam = t.top_center_cam - n * (top / 2000.0)
            t.size_mm = (float(L), float(W), top)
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
        finally:
            self.rx, self.ry = saved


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


def simplify_poly(poly, eps_px=1.0):
    """Bớt đỉnh đa giác (Douglas–Peucker) để file nhãn gọn mà viền vẫn sát."""
    p = np.asarray(poly, np.float32).reshape(-1, 1, 2)
    if len(p) <= 8:
        return p.reshape(-1, 2)
    return cv2.approxPolyDP(p, eps_px, True).reshape(-1, 2)
