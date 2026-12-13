"""Phát hiện vật cản từ ảnh độ sâu (hệ camera): ảnh nền, tách vật, ước lượng hình dạng và kích thước.

Phần lõi không phụ thuộc ROS (để kiểm thử). Node ROS: obstacle_detector.py; chụp ảnh nền: capture_background.py.

Ý tưởng
  1. Ảnh nền: độ sâu của mặt ván trống (trung vị nhiều khung) + độ nhiễu từng điểm. Mọi thứ cố định lúc chụp
     (cột gá, đế robot ở tư thế đỗ, dây điện) thuộc về nền nên tự bị loại; chỗ ván cong vênh cũng vậy.
  2. Ứng viên: điểm cao hơn nền tại đúng vị trí đó quá ngưỡng max(min_height_mm, k_sigma * nhiễu).
     Lọc hình thái (mở rồi đóng) bỏ nhiễu lẻ, rồi gom thành các cụm liền nhau.
  3. Loại: cụm có diện tích chân nhỏ hơn min_area_mm2, cụm thấp hơn min_height_mm; cụm chạm mép vùng có độ
     sâu được đánh dấu "chạm mép" (chỉ thấy một phần).
  4. Khối bao: vật cản là mọi thứ không phải vật gắp và không có trong ảnh nền, nên không cần biết nó là gì.
     Mỗi cụm thành một khối hộp xoay theo mặt ván: đáy = khung chữ nhật nhỏ nhất bao MỌI điểm của cụm chiếu
     xuống ván, cao = phân vị 98 độ cao. Vật hình gì (hộp, trụ, bàn tay nghiêng) cũng nằm gọn trong khối.
  Độ cao đo so với mặt ván ngay dưới từng điểm (từ ảnh nền), nên ván cong vài mm không ảnh hưởng.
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
        bg = Background(z["depth"], z["sigma"].astype(np.float32), z["K"], z["D"], pl if np.any(pl) else None, meta)
        if meta.get("plane_version", 1) < PLANE_VERSION:      # ảnh nền cũ: khớp lại mặt ván theo cách mới
            bg.plane = fit_plane(bg.depth, bg.K, bg.D)
            bg.meta["plane_version"] = PLANE_VERSION
            bg.meta["plane_refit"] = True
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
    bg.meta = {"plane_version": PLANE_VERSION, "frames": len(frames), "valid_pct": float(100 * ok.mean()),
               "sigma_median_mm": float(np.median(sigma[ok])) if ok.any() else None}
    return bg


# ----------------------------------------------------------------------------- hình học
def pixel_rays(shape, K, D):
    """Tia (x_n, y_n) đã khử méo cho mọi pixel."""
    h, w = shape
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float32)
    n = cv2.undistortPoints(np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2), K, D).reshape(h, w, 2)
    return n[..., 0], n[..., 1]


PLANE_VERSION = 2      # 2: chọn mặt phẳng lớn GẦN camera nhất (ván), không lấy mặt chiếm nhiều điểm nhất (có thể là sàn)


def _svd_plane(P):
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    n = vt[2]
    if n @ (-c) < 0:                       # hướng về camera (gốc tọa độ)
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
        if abs(nrm[2]) < 0.8:              # mặt ván/sàn gần vuông góc trục camera
            continue
        inl = np.abs((P - q[0]) @ nrm) < thr
        k = int(inl.sum())
        if k > best_n:
            best, best_n = inl, k
    return best


def plane_layers(depth16, K, D, step=4, band_mm=2.0, min_frac=0.12, max_layers=3, seed=0):
    """Các mặt phẳng lớn trong ảnh nền (ván, sàn quanh ván ...), tìm lần lượt bằng RANSAC, sắp từ gần camera ra xa.
    Trả về (n của lớp đầu, [(khoảng cách tới camera theo pháp tuyến m, tỉ lệ điểm, mặt nạ điểm)], P)."""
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
        for _ in range(2):                 # tinh chỉnh bằng SVD trên các điểm thuộc mặt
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
    """Mặt phẳng ván từ ảnh nền. Trả về [nx, ny, nz, d] (m), n hướng về camera.

    Ván thường đặt trên sàn hoặc bàn rộng hơn nó, nên trong ảnh có hai mặt phẳng song song cách nhau đúng
    bề dày ván. Tìm lần lượt các mặt lớn bằng RANSAC (ngưỡng ±2 mm: rộng hơn thì một mặt nghiêng có thể ăn nửa ván nửa sàn), lấy mặt GẦN camera nhất mà còn chiếm
    >= 12 % số điểm (cột gá, đế robot nhỏ hơn thế)."""
    n, layers, P = plane_layers(depth16, K, D, step)
    if not layers:
        return None
    nn, c = _svd_plane(P[layers[0][2]])
    return np.array([nn[0], nn[1], nn[2], -nn @ c])


def plane_basis(plane):
    """Hệ trục trên mặt ván: e1 theo hướng x của ảnh (chiếu lên mặt ván), e2 = n × e1, n hướng lên camera."""
    n = plane[:3] / np.linalg.norm(plane[:3])
    e1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2, n


def local_height(P, z_m, bg_mm, n, d0):
    """Chiều cao (mm) từng điểm so với mặt ván NGAY DƯỚI nó, lấy từ ảnh nền: điểm ván cùng tia nhìn ở độ sâu zb
    nên cao = (zb − z)·(−n·r), r = P/z. Ván cong vài mm hay mặt phẳng toàn cục lệch vài mm không ảnh hưởng.
    Điểm mà ảnh nền không có độ sâu: dùng mặt phẳng toàn cục."""
    zb = np.asarray(bg_mm, np.float64) / 1000.0
    r = P / np.asarray(z_m, np.float64)[:, None]
    h = (zb - z_m) * (-(r @ n)) * 1000.0
    glob = (P @ n + d0) * 1000.0
    return np.where(zb > 0, h, glob)


def smooth_points(grid_mask, hgt, max_spread_mm, k=5):
    """Điểm nằm trên bề mặt liền: trong lân cận k x k (chỉ tính các điểm của vật), cao nhất − thấp nhất <
    max_spread_mm. Mặt trên phẳng, mặt nghiêng trơn (cánh tay) đạt; điểm lẫn ở mép (độ sâu lửng lơ giữa mặt trên
    và ván, khi chiếu xuống ván lệch ra xa vật tới Δh·tan(góc nhìn)) và thành đứng thì không."""
    hi = np.full(grid_mask.shape, -1e6, np.float32)
    lo = np.full(grid_mask.shape, 1e6, np.float32)
    hi[grid_mask] = hgt
    lo[grid_mask] = hgt
    ker = np.ones((k, k), np.uint8)
    spread = cv2.dilate(hi, ker) - cv2.erode(lo, ker)
    return spread[grid_mask] < max_spread_mm


def trim_edge(grid_mask, sel, px=1):
    """Co cụm mặt trên px điểm ảnh trên lưới ảnh (bỏ lớp viền: điểm lẫn ở mép có độ sâu trùng mặt trên thì
    không ngưỡng chiều cao nào loại được). Người gọi bù lại px điểm ảnh vào kích thước. Cụm quá nhỏ: giữ nguyên."""
    if px <= 0:
        return sel
    img = np.zeros(grid_mask.shape, np.uint8)
    img[grid_mask] = sel.astype(np.uint8)
    er = cv2.erode(img, np.ones((2 * px + 1,) * 2, np.uint8))
    out = er[grid_mask].astype(bool) & sel
    return out if out.sum() >= 0.5 * sel.sum() else sel


def largest_blob(grid_mask, sel):
    """sel: chọn trên các điểm True của grid_mask (theo thứ tự quét). Giữ lại cụm liền lớn nhất của các điểm được
    chọn, tính trên lưới ảnh: điểm lẻ ở thành bên tối/xiên (độ sâu nhiễu, trông như cao bằng mặt trên) bị bỏ,
    không kéo khung chữ nhật phình ra."""
    img = np.zeros(grid_mask.shape, np.uint8)
    img[grid_mask] = sel.astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(img, connectivity=8)
    if n <= 2:
        return sel
    big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return (lab[grid_mask] == big) & sel


# ----------------------------------------------------------------------------- phát hiện
@dataclass
class DetectParams:
    min_height_mm: float = 8.0       # thấp hơn thì không coi là vật cản
    k_sigma: float = 5.0             # ngưỡng theo độ nhiễu từng điểm
    min_area_mm2: float = 150.0      # diện tích mặt trên nhỏ nhất (≈ 12 x 12 mm)
    open_px: int = 3
    close_px: int = 7
    top_tol_mm: float = 4.0          # mặt trên: điểm cao hơn (đỉnh − top_tol)
    top_tol_rel: float = 0.05        # ... hoặc (1 − 5 %) chiều cao, lấy cái lớn hơn
    top_tol_max_mm: float = 6.0      # ... nhưng không quá 6 mm: điểm lẫn ở mép (độ sâu nằm giữa mặt trên và
                                     # mặt ván) lệch ngang Δh·tan(góc nhìn) ~ 0.37Δh ở mép ảnh, làm vật phình ra
    top_support: float = 0.005       # chiều cao = mức mà ít nhất 0.5 % số điểm (và >= top_min_px điểm) cao hơn hoặc bằng:
    top_min_px: int = 40             # một mảng nhỏ điểm cao bất thường (độ sâu cũ còn sót, nhiễu) không kéo được lên
    smooth_mm: float = 15.0          # điểm "liền": độ cao chênh với lân cận 5x5 không quá số này (bỏ điểm lẫn ở mép)
    edge_px: int = 4                 # cụm cách vùng không có độ sâu ít hơn số này: "chạm mép"
    trim_px: int = 1                 # co mặt trên 1 điểm ảnh rồi bù lại (bỏ điểm lẫn ở mép)
    edge_min_hole_px: int = 1500     # lỗ không có độ sâu nhỏ hơn số điểm này (chấm trên ván) không tính là "mép"


@dataclass
class Obstacle:
    """Vật cản không cần biết là gì: một khối hộp bao xoay theo mặt ván, chứa trọn vật (an toàn khi tránh va chạm)."""
    center_cam: np.ndarray            # tâm khối (giữa đáy và đỉnh), hệ quang học ảnh màu, m
    top_center_cam: np.ndarray        # tâm mặt trên của khối, m
    size_mm: tuple                    # (dài, rộng, cao) của khối bao
    yaw_rad: float                    # góc cạnh dài so với trục e1 của mặt ván
    R_cam: np.ndarray                 # cột: cạnh dài, cạnh ngắn, pháp tuyến ván (hướng lên)
    area_px: int
    touches_edge: bool                # chạm mép vùng có độ sâu: có thể chỉ thấy một phần vật
    poly_px: list                     # 4 góc mặt trên của khối, chiếu lên ảnh màu
    foot_px: list = None              # 4 góc mặt đáy (trên mặt ván), chiếu lên ảnh màu
    kind: str = "vat_can"

    def to_dict(self):
        return {"kind": self.kind, "center_cam_m": [round(float(v), 4) for v in self.center_cam],
                "top_center_cam_m": [round(float(v), 4) for v in self.top_center_cam],
                "size_mm": [round(float(v), 1) for v in self.size_mm], "yaw_deg": round(float(np.degrees(self.yaw_rad)), 1),
                "R_cam": [[round(float(v), 5) for v in r] for r in self.R_cam],
                "area_px": self.area_px, "touches_edge": self.touches_edge,
                "poly_px": [[int(round(u)), int(round(v))] for u, v in self.poly_px],
                "foot_px": [[int(round(u)), int(round(v))] for u, v in (self.foot_px or [])]}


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
        n_h, lab_h, st_h, _ = cv2.connectedComponentsWithStats(inv, connectivity=8)
        small = np.nonzero(st_h[:, cv2.CC_STAT_AREA] < self.p.edge_min_hole_px)[0]
        small = small[small > 0]
        if len(small):
            inv[np.isin(lab_h, small)] = 0                       # chấm nhỏ trên ván: không phải mép vùng nhìn thấy
        inv[0, :] = inv[-1, :] = inv[:, 0] = inv[:, -1] = 1          # khung ảnh: vật chạm khung chỉ thấy một phần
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
            hgt = local_height(P, z[ok], self.bg.depth[sl][ok], self.n, self.d0)
            if float(np.percentile(hgt, 90)) < self.p.min_height_mm:
                continue
            # đáy khối = MỌI điểm của vật chiếu xuống mặt ván (không chỉ mặt trên): vật hình gì cũng nằm gọn trong
            # khối, kể cả vật nghiêng như bàn tay, cánh tay. Bỏ điểm thấp sát ván, điểm không nằm trên bề mặt liền
            # (điểm lẫn ở mép, thành đứng: đỉnh thành đứng trùng mép mặt trên nên đáy không hụt) và lớp viền 1 px.
            keep = (hgt > max(self.p.min_height_mm * 0.5, 3.0)) & smooth_points(ok, hgt, self.p.smooth_mm)
            if keep.sum() < 20:
                continue
            # cao = gần điểm cao nhất của bề mặt liền. Vật nghiêng như cánh tay có ít điểm ở phần cao nhất, nên lấy
            # mức mà 0.5 % số điểm (>= 40 điểm) cao hơn, rồi trung vị dải trên cùng (mặt trên phẳng: không cộng nhiễu).
            hk = np.sort(hgt[keep])[::-1]
            Hmax = float(hk[min(len(hk) - 1, max(self.p.top_min_px, int(self.p.top_support * len(hk))))])
            band = keep & (hgt > Hmax - max(self.p.top_tol_mm, min(self.p.top_tol_rel * Hmax, self.p.top_tol_max_mm)))
            H = float(np.median(hgt[band])) if band.sum() >= 10 else Hmax   # mặt trên phẳng: không cộng nhiễu
            sel = trim_edge(ok, keep, self.p.trim_px)
            pad = 0.0
            if sel.sum() < keep.sum():
                pad = 2.0 * self.p.trim_px * float(np.median(P[sel, 2])) / self.bg.K[0, 0] * 1000.0
            uv = (np.column_stack([P[sel] @ self.e1, P[sel] @ self.e2]) * 1000.0).astype(np.float32)
            (cx, cy), (a, b), ang = cv2.minAreaRect(uv)
            L, W = (a, b) if a >= b else (b, a)
            L, W = L + pad, W + pad
            if L * W < self.p.min_area_mm2:
                continue
            yaw = np.radians(ang if a >= b else ang + 90.0)
            yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2          # cạnh dài: góc trong [-90°, 90°)
            dl = np.cos(yaw) * self.e1 + np.sin(yaw) * self.e2
            ds = np.cross(self.n, dl)
            # mức mặt ván ngay dưới vật (theo pháp tuyến) = mức từng điểm trừ độ cao của nó
            s0 = float(np.median(P[sel] @ self.n - hgt[sel] / 1000.0))
            base = cx / 1000.0 * self.e1 + cy / 1000.0 * self.e2 + s0 * self.n
            center = base + self.n * (H / 2000.0)
            top_c = base + self.n * (H / 1000.0)
            corners = [sx * (L / 2000.0) * dl + sy * (W / 2000.0) * ds for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
            pts3 = np.array([top_c + c for c in corners] + [base + c for c in corners])
            pix, _ = cv2.projectPoints(pts3.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.bg.K, self.bg.D)
            pix = pix.reshape(-1, 2).tolist()
            touches = bool(self.edge_zone[sl][comp].any())
            out.append(Obstacle(center, top_c, (float(L), float(W), H), float(yaw), np.column_stack([dl, ds, self.n]),
                                int(area), touches, pix[:4], pix[4:]))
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
            o.center_cam = a * o.center_cam + (1 - a) * prev.center_cam
            tr["obs"], tr["seen"], tr["miss"] = o, tr["seen"] + 1, 0
        for j, o in enumerate(obs):
            if j not in used:
                self.tracks.append({"id": self.next_id, "obs": o, "seen": 1, "miss": 0})
                self.next_id += 1
        self.tracks = [t for t in self.tracks if t["miss"] <= self.hold]
        return [(t["id"], t["obs"]) for t in self.tracks if t["seen"] >= self.confirm]
