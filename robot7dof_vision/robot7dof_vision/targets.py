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
  5. TargetSmoother: lọc trung vị 3 khung + vùng chết + EMA cho tâm gắp, kích thước và góc xoay; giữ ngắn
     khi rớt 1–2 khung và gắn cờ `stable` sau khi đủ số khung khóa để pick_place đọc tư thế đã ổn định.
"""
from collections import deque
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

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


@dataclass
class TargetParams:
    erode_px: int = 3           # co mặt nạ trước khi lấy độ sâu (bỏ mép lẫn)
    min_points: int = 40        # ít điểm có độ sâu hơn thì không đo
    top_tol_mm: float = 4.0     # mặt trên: điểm cao hơn (đỉnh − top_tol) ...
    top_tol_rel: float = 0.05   # ... hoặc (1 − 5 %) chiều cao, lấy cái lớn hơn
    top_tol_max_mm: float = 6.0 # ... nhưng không quá 6 mm (điểm lẫn ở mép làm vật phình ra)
    trim_px: int = 1            # co mặt trên 1 điểm ảnh rồi bù lại (bỏ điểm lẫn ở mép)
    round_circ: float = 0.80    # độ tròn từ đây trở lên + hai cạnh gần bằng: coi là tròn
    ring_in_px: int = 8         # vành khớp mặt ván tại chỗ (khi không có ảnh nền)
    ring_out_px: int = 30
    max_grip_mm: float = 50.0   # bề rộng chỗ kẹp tối đa (tay kẹp mở 60, chừa 10)
    min_grip_mm: float = 12.0   # tay kẹp khép tối thiểu 10, chừa 2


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
        }
        if self.ok:
            d.update({
                "top_center_cam_m": [round(float(v), 4) for v in self.top_center_cam],
                "center_cam_m": [round(float(v), 4) for v in self.center_cam],
                "size_mm": [round(float(v), 1) for v in self.size_mm],
                "grasp_width_mm": round(float(self.size_mm[1]), 1),
                "yaw_deg": round(float(np.degrees(self.yaw_rad)), 1),
                "R_cam": [[round(float(v), 5) for v in r] for r in self.R_cam],
                "round": self.round,
                "graspable": self.graspable,
            })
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
        return _robust_plane(P)

    def measure(self, cls, name, conf, poly_px, depth16, other_masks=None):
        p = self.p
        z_all = np.asarray(depth16, np.uint16)
        shape = z_all.shape
        mask = rasterize(poly_px, shape)
        t = Target(
            int(cls), str(name), float(conf), False,
            poly_px=[list(map(float, q)) for q in np.asarray(poly_px).reshape(-1, 2)],
            area_px=int(mask.sum()),
        )
        if t.area_px == 0:
            t.reason = "mặt nạ rỗng"
            return t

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
                if other_masks is not None:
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

            tol = max(p.top_tol_mm, min(p.top_tol_rel * top, p.top_tol_max_mm))
            Pf, okf = self._points(m, z)
            hf = self._height(Pf, okf, z, bgz, n, d0)
            sel = largest_blob(okf, (hf > top - tol) & (hf < top + tol))
            pad_mm = 0.0
            if sel.sum() >= 15:
                sel_t = trim_edge(okf, sel, p.trim_px)
                if sel_t.sum() < sel.sum():
                    pad_mm = 2.0 * p.trim_px * float(np.median(Pf[sel, 2])) / self.K[0, 0] * 1000.0
                Pm = Pf[sel_t]
                top = float(np.median(hf[sel_t]))
            else:
                cand = P[hgt > top - tol]
                Pm = cand if len(cand) >= 5 else P

            if top < 3.0:
                t.reason = f"không cao hơn mặt ván ({top:.1f} mm)"
                return t

            uv = (np.column_stack([Pm @ e1, Pm @ e2]) * 1000.0).astype(np.float32)
            (cx, cy), (a, b), ang = cv2.minAreaRect(uv)
            hull = cv2.convexHull(uv)
            hull_area = float(cv2.contourArea(hull))
            (_, _), r = cv2.minEnclosingCircle(uv)
            L, W = (a, b) if a >= b else (b, a)
            yaw = math.radians(ang if a >= b else ang + 90.0)
            yaw = _wrap_half_pi(yaw)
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
        finally:
            self.rx, self.ry = saved


class TargetSmoother:
    """Làm mượt tọa độ 3D, kích thước và góc xoay vật gắp theo thời gian (phục vụ pick_place ổn định).

    - Ghép theo cùng lớp (`cls`) và khoảng cách tâm mặt trên (< match_m), không tạo ID đếm số lượng.
    - Phát ngay ở khung đầu tiên để obstacle_detector loại trừ vật gắp tức thì; gắn cờ `stable=True`
      khi đã quan sát liên tục >= `confirm_stable` khung.
    - Giữ ngắn `hold` khung khi YOLO rớt thoáng qua 1–2 khung để tránh bật ngược vật cản giả.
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
                tr["t"].stable = (tr["seen"] >= self.confirm_stable) and (tr["miss"] <= 1)
                continue

            raw = ok_list[matched_tr[ti]]
            prev = tr["t"]
            seen = tr["seen"] + 1

            # 1. Làm mượt tâm mặt trên (bám nhanh khi vật vừa xê dịch > 10 mm, ghìm rung khi đứng yên)
            dp = float(np.linalg.norm(raw.top_center_cam - tr["top"]))
            ap = 0.12 if dp <= self.pos_deadband_m else (0.75 if dp > 0.010 else self.alpha_pos)
            top_new = ap * raw.top_center_cam + (1.0 - ap) * tr["top"]

            # 2. Mở góc xoay 90° liên tục cho vật gần vuông, bỏ qua góc với vật tròn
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
                if abs(dyaw) > math.pi / 4.0 and min(ratio_raw, ratio_prev) < 1.30:
                    sz_raw[0], sz_raw[1] = sz_raw[1], sz_raw[0]
                    dyaw = _wrap_half_pi(_wrap_half_pi(raw.yaw_rad + math.pi / 2.0) - prev.yaw_rad)
                ay = 0.12 if abs(dyaw) <= self.yaw_deadband_rad else 0.40
                step_yaw = ay * dyaw
                yaw_new = _wrap_half_pi(prev.yaw_rad + step_yaw)

            # 3. Lọc trung vị trượt + vùng chết cho L, W, H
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

            # 4. Dựng lại R_cam và center_cam đồng bộ với yaw_new & h_new
            if self.basis is not None:
                e1, e2, n = self.basis
                dl = math.cos(yaw_new) * e1 + math.sin(yaw_new) * e2
                ds = np.cross(n, dl)
                R_new = np.column_stack([dl, ds, n])
            else:
                R_new = _rot_around_n(prev.R_cam, step_yaw)
            n_vec = R_new[:, 2]
            center_new = top_new - n_vec * (h_new / 2000.0)
            graspable, reason = self._eval_graspable(w_new)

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
                    stable=(self.confirm_stable <= 1),
                )
                self.tracks.append({
                    "t": t0, "top": t0.top_center_cam.copy(), "seen": 1, "miss": 0,
                    "l_hist": deque([l0], maxlen=self.median_win),
                    "w_hist": deque([w0], maxlen=self.median_win),
                    "h_hist": deque([h0], maxlen=self.median_win),
                })

        self.tracks = [tr for tr in self.tracks if tr["miss"] <= self.hold]
        out = [tr["t"] for tr in self.tracks] + bad_list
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


def simplify_poly(poly, eps_px=1.0):
    """Bớt đỉnh đa giác (Douglas–Peucker) để file nhãn gọn mà viền vẫn sát."""
    p = np.asarray(poly, np.float32).reshape(-1, 1, 2)
    if len(p) <= 8:
        return p.reshape(-1, 2)
    return cv2.approxPolyDP(p, eps_px, True).reshape(-1, 2)