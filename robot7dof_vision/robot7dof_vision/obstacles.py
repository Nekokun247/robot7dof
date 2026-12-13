"""Phát hiện vật cản từ ảnh độ sâu (hệ camera): ảnh nền, tách vật, ước lượng hình dạng và kích thước.

Phần lõi không phụ thuộc ROS (để kiểm thử). Node ROS: obstacle_detector.py; chụp ảnh nền: capture_background.py.

Ý tưởng
  1. Ảnh nền: độ sâu của mặt ván trống (trung vị nhiều khung) + độ nhiễu từng điểm. Mọi thứ cố định lúc chụp
     (cột gá, đế robot ở tư thế đỗ, dây điện) thuộc về nền nên tự bị loại; chỗ ván cong vênh cũng vậy.
  2. Ứng viên: điểm cao hơn nền tại đúng vị trí đó quá ngưỡng max(min_height_mm, k_sigma * nhiễu).
     Lọc hình thái (mở rồi đóng) bỏ nhiễu lẻ, rồi gom thành các cụm liền nhau.
  3. Loại: cụm có diện tích chân nhỏ hơn min_area_mm2, cụm thấp hơn min_height_mm; cụm chạm mép vùng có độ
     sâu được đánh dấu "chạm mép" (chỉ thấy một phần).
  4. Hình dạng: lấy mặt trên của cụm (điểm cao gần bằng đỉnh), đổi sang 3D, chiếu xuống mặt phẳng ván.
     Vật thành đứng (hộp, trụ) có mặt trên trùng với chân đế, nên khung chữ nhật nhỏ nhất bao mặt trên cho dài,
     rộng, góc xoay. Độ tròn = diện tích bao lồi / diện tích đường tròn ngoại tiếp; độ chữ nhật = diện tích bao
     lồi / diện tích khung. Trụ: tròn và hai cạnh gần bằng nhau; hộp: chữ nhật; còn lại: "khác" (dùng khung
     chữ nhật bao ngoài, an toàn khi tránh va chạm).
  Chiều cao = khoảng cách từ mặt trên tới mặt phẳng ván (khớp từ ảnh nền), lấy phân vị 90 để bỏ mép nhiễu.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np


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
        np.savez_compressed(path, depth=self.depth, sigma=self.sigma.astype(np.float16), K=self.K, D=self.D,
                            plane=self.plane if self.plane is not None else np.zeros(4),
                            meta=np.array([repr(self.meta)]))

    @staticmethod
    def load(path):
        z = np.load(path, allow_pickle=False)
        import ast
        meta = ast.literal_eval(str(z["meta"][0])) if "meta" in z else {}
        pl = z["plane"]
        return Background(z["depth"], z["sigma"].astype(np.float32), z["K"], z["D"],
                          pl if np.any(pl) else None, meta)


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
    bg.meta = {"frames": len(frames), "valid_pct": float(100 * ok.mean()),
               "sigma_median_mm": float(np.median(sigma[ok])) if ok.any() else None}
    return bg


# ----------------------------------------------------------------------------- hình học
def pixel_rays(shape, K, D):
    """Tia (x_n, y_n) đã khử méo cho mọi pixel."""
    h, w = shape
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float32)
    n = cv2.undistortPoints(np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2), K, D).reshape(h, w, 2)
    return n[..., 0], n[..., 1]


def fit_plane(depth16, K, D, step=4, outlier_mm=15.0):
    """Mặt phẳng ván từ ảnh nền (bỏ cột gá, đế robot... như điểm ngoại lai). Trả về [nx, ny, nz, d] (m)."""
    d = depth16[::step, ::step].astype(np.float64) / 1000.0
    h, w = depth16.shape
    vv, uu = np.mgrid[0:h:step, 0:w:step]
    m = d > 0
    if m.sum() < 100:
        return None
    pts = cv2.undistortPoints(np.stack([uu[m], vv[m]], 1).astype(np.float32).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    z = d[m]
    P = np.column_stack([pts[:, 0] * z, pts[:, 1] * z, z])
    keep = np.ones(len(P), bool)
    for thr in (0.05, 0.03, outlier_mm / 1000.0, outlier_mm / 1000.0):
        c = P[keep].mean(0)
        _, _, vt = np.linalg.svd(P[keep] - c, full_matrices=False)
        n = vt[2]
        dist = (P - c) @ n
        # nền chủ yếu là mặt ván: giữ dải quanh mặt phẳng chiếm đa số
        med = np.median(dist[keep])
        keep = np.abs(dist - med) < thr
    c = P[keep].mean(0)
    _, _, vt = np.linalg.svd(P[keep] - c, full_matrices=False)
    n = vt[2]
    if n @ (-c) < 0:                       # hướng về camera (gốc tọa độ)
        n = -n
    return np.array([n[0], n[1], n[2], -n @ c])


def plane_basis(plane):
    """Hệ trục trên mặt ván: e1 theo hướng x của ảnh (chiếu lên mặt ván), e2 = n × e1, n hướng lên camera."""
    n = plane[:3] / np.linalg.norm(plane[:3])
    e1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2, n


# ----------------------------------------------------------------------------- phát hiện
@dataclass
class DetectParams:
    min_height_mm: float = 8.0       # thấp hơn thì không coi là vật cản
    k_sigma: float = 5.0             # ngưỡng theo độ nhiễu từng điểm
    min_area_mm2: float = 150.0      # diện tích mặt trên nhỏ nhất (≈ 12 x 12 mm)
    open_px: int = 3
    close_px: int = 7
    top_tol_mm: float = 6.0          # mặt trên: điểm cao hơn (đỉnh − top_tol)
    top_tol_rel: float = 0.15        # ... hoặc (1 − 15 %) chiều cao, lấy cái lớn hơn
    circ_min: float = 0.80           # độ tròn tối thiểu để là trụ
    rect_min: float = 0.82           # độ chữ nhật tối thiểu để là hộp
    edge_px: int = 4                 # cụm cách vùng không có độ sâu ít hơn số này: "chạm mép"


@dataclass
class Obstacle:
    kind: str                         # "hop" | "tru" | "khac"
    center_cam: np.ndarray            # tâm khối (giữa đáy và đỉnh), hệ quang học ảnh màu, m
    top_center_cam: np.ndarray        # tâm mặt trên, m
    size_mm: tuple                    # (dài, rộng, cao) — trụ: (đường kính, đường kính, cao)
    yaw_rad: float                    # góc cạnh dài so với trục e1 của mặt ván
    R_cam: np.ndarray                 # cột: cạnh dài, cạnh ngắn, pháp tuyến ván (hướng lên)
    circularity: float
    rectangularity: float
    area_px: int
    touches_edge: bool
    poly_px: list                     # 4 góc (hoặc 16 điểm cho trụ) của mặt trên, chiếu lên ảnh màu

    def to_dict(self):
        return {"kind": self.kind, "center_cam_m": [round(float(v), 4) for v in self.center_cam],
                "top_center_cam_m": [round(float(v), 4) for v in self.top_center_cam],
                "size_mm": [round(float(v), 1) for v in self.size_mm], "yaw_deg": round(float(np.degrees(self.yaw_rad)), 1),
                "R_cam": [[round(float(v), 5) for v in r] for r in self.R_cam],
                "circularity": round(self.circularity, 3), "rectangularity": round(self.rectangularity, 3),
                "area_px": self.area_px, "touches_edge": self.touches_edge,
                "poly_px": [[int(round(u)), int(round(v))] for u, v in self.poly_px]}


class ObstacleDetector:
    def __init__(self, bg: Background, params: DetectParams = None, workspace_mask=None):
        self.bg = bg
        self.p = params or DetectParams()
        self.rx, self.ry = pixel_rays(bg.depth.shape, bg.K, bg.D)
        if bg.plane is None:
            raise ValueError("ảnh nền chưa có mặt phẳng ván")
        self.e1, self.e2, self.n = plane_basis(bg.plane)
        self.d0 = float(bg.plane[3])
        bgv = bg.depth > 0
        self.base_valid = bgv if workspace_mask is None else (bgv & workspace_mask)
        # vùng "mép": cạnh vùng có độ sâu của nền
        inv = (~self.base_valid).astype(np.uint8)
        self.edge_zone = cv2.dilate(inv, np.ones((2 * self.p.edge_px + 1,) * 2, np.uint8)).astype(bool)
        self.last_mask = None

    def candidates(self, depth16, exclude=None):
        bg = self.bg.depth.astype(np.int32)
        d = depth16.astype(np.int32)
        h = (bg - d).astype(np.float32)                          # mm, dương = cao hơn nền
        thr = np.maximum(self.p.min_height_mm, self.p.k_sigma * self.bg.sigma)
        cand = (d > 0) & self.base_valid & (h > thr)
        if exclude is not None:                                  # vùng vật gắp (YOLO): không phải vật cản
            cand &= ~exclude
        m = cand.astype(np.uint8) * 255
        if self.p.open_px > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((self.p.open_px,) * 2, np.uint8))
        if self.p.close_px > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((self.p.close_px,) * 2, np.uint8))
        return m, h

    def detect(self, depth16, exclude=None):
        """exclude: mặt nạ bool (cùng cỡ) các vùng bỏ qua, ví dụ vật gắp do YOLO tìm (targets.exclusion_mask)."""
        depth16 = np.asarray(depth16, np.uint16)
        mask, hmap = self.candidates(depth16, exclude)
        self.last_mask = mask
        n_lab, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        out = []
        z_all = depth16.astype(np.float32) / 1000.0
        for i in range(1, n_lab):
            x, y, w, hh, area = stats[i]
            if area < 30:
                continue
            sl = (slice(y, y + hh), slice(x, x + w))
            comp = lab[sl] == i
            z = z_all[sl]
            ok = comp & (z > 0)
            if ok.sum() < 30:
                continue
            P = np.stack([self.rx[sl][ok] * z[ok], self.ry[sl][ok] * z[ok], z[ok]], 1).astype(np.float64)
            hgt = (P @ self.n + self.d0) * 1000.0                # mm trên mặt ván
            top = float(np.percentile(hgt, 90))
            if top < self.p.min_height_mm:
                continue
            tol = max(self.p.top_tol_mm, self.p.top_tol_rel * top)
            sel = hgt > top - tol
            Pt = P[sel]
            if len(Pt) < 20:
                continue
            uv = np.column_stack([Pt @ self.e1, Pt @ self.e2]) * 1000.0     # mm trên mặt ván
            hull = cv2.convexHull(uv.astype(np.float32))
            hull_area = float(cv2.contourArea(hull))
            if hull_area < self.p.min_area_mm2:
                continue
            (cx, cy), (a, b), ang = cv2.minAreaRect(uv.astype(np.float32))
            (_, _), r = cv2.minEnclosingCircle(uv.astype(np.float32))
            L, W = (a, b) if a >= b else (b, a)
            yaw = np.radians(ang if a >= b else ang + 90.0)
            yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2          # cạnh dài: góc trong [-90°, 90°)
            circ = hull_area / max(np.pi * r * r, 1e-6)
            rect = hull_area / max(L * W, 1e-6)
            if circ >= self.p.circ_min and (L - W) / max(L, 1e-6) < 0.15:
                kind, dia = "tru", 2.0 * np.sqrt(hull_area / np.pi)
                L = W = dia
                yaw = 0.0                                        # trụ tròn: góc xoay không có nghĩa
            elif rect >= self.p.rect_min:
                kind = "hop"
            else:
                kind = "khac"
            dl = np.cos(yaw) * self.e1 + np.sin(yaw) * self.e2
            ds = np.cross(self.n, dl)
            # tâm trên mặt ván (điểm có n·P + d0 = 0) rồi nâng lên nửa chiều cao / đỉnh
            q = cx / 1000.0 * self.e1 + cy / 1000.0 * self.e2
            base = q - (q @ self.n + self.d0) * self.n
            center = base + self.n * (top / 2000.0)
            top_c = base + self.n * (top / 1000.0)
            # đa giác mặt trên chiếu lên ảnh
            if kind == "tru":
                t = np.linspace(0, 2 * np.pi, 16, endpoint=False)
                pts3 = [top_c + (L / 2000.0) * (np.cos(a_) * self.e1 + np.sin(a_) * self.e2) for a_ in t]
            else:
                pts3 = [top_c + sx * (L / 2000.0) * dl + sy * (W / 2000.0) * ds
                        for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
            pix, _ = cv2.projectPoints(np.array(pts3).reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.bg.K, self.bg.D)
            touches = bool(self.edge_zone[sl][comp].any())
            out.append(Obstacle(kind, center, top_c, (float(L), float(W), top), float(yaw),
                                np.column_stack([dl, ds, self.n]), float(circ), float(rect), int(area), touches,
                                pix.reshape(-1, 2).tolist()))
        out.sort(key=lambda o: -o.area_px)
        return out


# ----------------------------------------------------------------------------- ổn định theo thời gian
class Tracker:
    """Ghép vật giữa các khung theo tâm (m); chỉ công bố vật thấy liên tục >= confirm khung, giữ thêm
    hold khung khi tạm mất (bị tay che, nhiễu). Kích thước làm mượt trung bình trượt."""

    def __init__(self, match_m=0.03, confirm=3, hold=5, alpha=0.3):
        self.match, self.confirm, self.hold, self.alpha = match_m, confirm, hold, alpha
        self.tracks = []
        self.next_id = 1

    def update(self, obs):
        used = set()
        for tr in self.tracks:
            best, bd = None, self.match
            for j, o in enumerate(obs):
                if j in used:
                    continue
                dd = np.linalg.norm(o.center_cam - tr["obs"].center_cam)
                if dd < bd:
                    best, bd = j, dd
            if best is None:
                tr["miss"] += 1
                continue
            used.add(best)
            o, a = obs[best], self.alpha
            prev = tr["obs"]
            o.size_mm = tuple(a * np.array(o.size_mm) + (1 - a) * np.array(prev.size_mm))
            if o.kind == prev.kind:
                o.center_cam = a * o.center_cam + (1 - a) * prev.center_cam
            tr["obs"], tr["seen"], tr["miss"] = o, tr["seen"] + 1, 0
        for j, o in enumerate(obs):
            if j not in used:
                self.tracks.append({"id": self.next_id, "obs": o, "seen": 1, "miss": 0})
                self.next_id += 1
        self.tracks = [t for t in self.tracks if t["miss"] <= self.hold]
        return [(t["id"], t["obs"]) for t in self.tracks if t["seen"] >= self.confirm]
