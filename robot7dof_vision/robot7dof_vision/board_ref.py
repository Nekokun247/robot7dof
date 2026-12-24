"""Tự bù trôi độ sâu theo mặt ván (v0.3.1). Thuần numpy, không cần ROS.

Camera stereo sai lệch theo kiểu 1/z_đo = 1/z_đúng + o, và o ĐỔI theo thời gian (nhiệt độ, mỗi lần khởi động) dù camera đứng
yên: ván đo 13/12 cần o = 0.089, 14/12 cần 0.077, 16/12 vẫn dùng 0.077 thì mặt ván ra z = -8..-9 mm trong hệ world. Mặt ván luôn
nằm trong khung hình và vị trí thật của nó đã biết, nên dùng chính nó làm chuẩn để đo lại o liên tục.

  board_reference()       1/z mong đợi của mặt ván tại từng điểm ảnh, từ TF world <- camera (hiệu chuẩn Phần B): chuẩn TUYỆT ĐỐI,
                          depth_filter dùng để sửa độ sâu.
  background_reference()  1/z của ảnh nền tại các điểm nằm trên mặt ván: chuẩn TƯƠNG ĐỐI, obstacle_detector / yolo_detector dùng để
                          dịch ảnh nền (chụp lúc khác, độ trôi khác) cho khớp ảnh đang chạy.
  OffsetEstimator         ước lượng o bền vững khi trên ván có robot, vật, tay người: lấy cụm đông nhất rồi trung bình có trọng số quanh cụm đó.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class BoardRef:
    inv_ref: np.ndarray      # 1/m, chỉ tại các điểm được chọn (mảng 1 chiều)
    vs: np.ndarray           # hàng, cột của các điểm đó trên ảnh
    us: np.ndarray
    shape: tuple

    @property
    def n(self):
        return int(self.vs.size)


def _grid(shape, step):
    h, w = shape
    vv, uu = np.mgrid[step // 2:h:step, step // 2:w:step]
    return vv, uu


def board_reference(shape, K, D, T_wo, rect_mm=(0.0, 0.0, 600.0, 500.0), z_mm=0.0, margin_mm=25.0,
                    exclude_mm=((70.0, 250.0, 120.0),), max_points=12000):
    """T_wo: 4x4, world <- hệ quang học ảnh màu (m). rect_mm: hình chữ nhật mặt ván (x0, y0, x1, y1) trong world.
    exclude_mm: các hình tròn (x, y, r) bỏ qua (đế robot). Trả về BoardRef, hoặc None nếu ván nằm ngoài khung hình."""
    import cv2
    h, w = shape
    step = max(1, int(round(np.sqrt(h * w / float(4 * max_points)))))
    vv, uu = _grid(shape, step)
    pts = np.stack([uu.ravel(), vv.ravel()], 1).astype(np.float32).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, np.asarray(K, float), np.asarray(D, float)).reshape(-1, 2)
    R, o = np.asarray(T_wo, float)[:3, :3], np.asarray(T_wo, float)[:3, 3]
    d = np.column_stack([n, np.ones(len(n))]) @ R.T            # tia trong world; thành phần z hệ camera = 1 -> s = z camera
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (z_mm / 1000.0 - o[2]) / d[:, 2]
    ok = np.isfinite(s) & (s > 0.05) & (s < 10.0)
    P = (o + s[:, None] * d) * 1000.0
    x0, y0, x1, y1 = rect_mm
    with np.errstate(invalid="ignore"):
        ok &= (P[:, 0] > x0 + margin_mm) & (P[:, 0] < x1 - margin_mm)
        ok &= (P[:, 1] > y0 + margin_mm) & (P[:, 1] < y1 - margin_mm)
        for cx, cy, r in exclude_mm:
            ok &= (P[:, 0] - cx) ** 2 + (P[:, 1] - cy) ** 2 > r * r
    if int(ok.sum()) < 200:
        return None
    return BoardRef(1.0 / s[ok], vv.ravel()[ok], uu.ravel()[ok], (h, w))


def background_reference(depth16, plane, rays, mask=None, tol_mm=4.0, max_points=12000):
    """Điểm của ảnh nền nằm sát mặt phẳng ván (bỏ sàn, đồ cố định, robot lúc chụp nền)."""
    h, w = depth16.shape
    step = max(1, int(round(np.sqrt(h * w / float(2 * max_points)))))
    vv, uu = _grid((h, w), step)
    vs, us = vv.ravel(), uu.ravel()
    z = depth16[vs, us].astype(np.float64) / 1000.0
    n, d0 = np.asarray(plane[:3], float), float(plane[3])
    hgt = (z * (rays[0][vs, us] * n[0] + rays[1][vs, us] * n[1] + n[2]) + d0) * 1000.0
    ok = (z > 0) & (np.abs(hgt) < tol_mm)
    if mask is not None:
        ok &= mask[vs, us]
    if int(ok.sum()) < 200:
        return None
    return BoardRef(1.0 / z[ok], vs[ok], us[ok], (h, w))


def shift_depth(depth16, o):
    """Ảnh độ sâu uint16 mm -> 1/z' = 1/z + o (o theo 1/m). 0 giữ nguyên 0."""
    if o == 0.0:
        return depth16
    lut = np.zeros(65536, np.float64)
    z = np.arange(1, 65536, dtype=np.float64)
    den = 1000.0 / z + o
    lut[1:] = np.where(den > 1e-3, 1000.0 / np.maximum(den, 1e-3), 0.0)
    return np.clip(np.rint(lut), 0, 65535).astype(np.uint16)[depth16]


def shift_plane(plane, o):
    """Mặt phẳng n·P + d = 0 sau phép 1/z' = 1/z + o vẫn là mặt phẳng: 1/z = -(n·r)/d, chỉ số hạng hằng tăng thêm o."""
    p = np.asarray(plane, float)
    a = -p[:3] / p[3]
    a = a + np.array([0.0, 0.0, o])
    ln = np.linalg.norm(a)
    n, d = -a / ln, 1.0 / ln
    return np.array([n[0], n[1], n[2], d]) if p[3] > 0 else np.array([-n[0], -n[1], -n[2], -d])


class OffsetEstimator:
    """Ước lượng o (1/m) sao cho 1/z_ảnh = 1/z_chuẩn + o, mượt theo thời gian.

    Mỗi lần đo: lấy hiệu 1/z tại các điểm chuẩn, tìm cửa sổ rộng 2·band đông điểm nhất (mặt ván trống luôn đông nhất; robot, vật,
    tay rải ra nhiều độ cao), rồi lấy trung bình có trọng số quanh trung vị của cửa sổ. Chỉ nhận khi cửa sổ có >= min_share số điểm có độ sâu.
    Giá trị dùng (value) nhận ngay lần đo đầu; sau đó trung bình trượt alpha và không đổi quá max_step mỗi lần (trôi nhiệt chậm,
    còn lệch đột ngột một lần thường là do cảnh). Lệch hơn snap mà snap_n lần liền cho cùng một số thì nhận ngay."""

    def __init__(self, ref: BoardRef, band=0.008, max_abs=0.04, min_share=0.30, min_points=300, alpha=0.3, max_step=0.002,
                 snap=0.004, snap_n=3):
        self.ref = ref
        self.band, self.max_abs = float(band), float(max_abs)
        self.min_share, self.min_points = float(min_share), int(min_points)
        self.alpha, self.max_step = float(alpha), float(max_step)
        self.snap, self.snap_n = float(snap), int(snap_n)
        self._far = []
        self._quick = None
        self.value = None
        self.last = None          # lần đo gần nhất (chưa lọc)
        self.share = 0.0
        self.n_ok = 0
        self.n_bad = 0

    def measure(self, depth16):
        """-> o (1/m) hoặc None nếu không đủ tin."""
        if depth16.shape != self.ref.shape:
            return None
        z = depth16[self.ref.vs, self.ref.us]
        v = z > 0
        nv = int(np.count_nonzero(v))
        self.share = 0.0
        if nv < self.min_points:
            return None
        d = 1000.0 / z[v].astype(np.float64) - self.ref.inv_ref[v]
        lim = self.max_abs + self.band
        nb = 2 * int(round(lim / 0.0005))
        h, edges = np.histogram(d, bins=nb, range=(-lim, lim))
        k = max(1, int(round(2 * self.band / 0.0005)))
        cum = np.concatenate([[0], np.cumsum(h)])
        win = cum[k:] - cum[:-k]
        best = int(win.max())
        # nhiều cửa sổ cùng chứa trọn cụm: lấy cửa sổ giữa để cụm nằm cân
        idx = np.flatnonzero(win == best)
        i = int(idx[len(idx) // 2])
        self.share = best / nv
        if best < self.min_points or self.share < self.min_share:
            return None
        sel = d[(d >= edges[i]) & (d <= edges[i + k])]
        o = float(np.median(sel))
        # Độ sâu làm tròn 1 mm nên trung vị "dính" vào nấc nguyên (sai tới ~0.8 mm). Lấy trung bình có trọng số giảm dần về mép
        # cửa sổ (Tukey) và lặp lại quanh chính nó: không còn phụ thuộc nấc, vật cao vài mm trên ván ảnh hưởng ít.
        for _ in range(6):
            w = 1.0 - ((d - o) / self.band) ** 2
            w = np.where(w > 0.0, w * w, 0.0)
            o = float(np.dot(w, d) / w.sum())
        return o if abs(o) <= self.max_abs else None

    def moved(self, depth16):
        """Phép thử rất nhanh (~0.05 ms, gọi được mỗi khung): mặt ván có vẻ đã lệch hơn snap so với value không."""
        if self.value is None:
            return True
        if self._quick is None:
            k = max(1, self.ref.n // 800)
            self._quick = (self.ref.vs[::k], self.ref.us[::k], self.ref.inv_ref[::k])
        vs, us, inv = self._quick
        z = depth16[vs, us]
        v = z > 0
        if int(np.count_nonzero(v)) < 50:
            return False
        return abs(float(np.median(1000.0 / z[v] - inv[v])) - self.value) > self.snap

    def update(self, depth16, applied=0.0):
        """applied: phần bù đã áp vào ảnh này (1/z_ảnh = 1/z_gốc − applied). Trả về value (tổng cần bù) hoặc None."""
        m = self.measure(depth16)
        if m is None:
            self.n_bad += 1
            return self.value
        self.n_bad = 0
        self.n_ok += 1
        self.last = m + float(applied)
        if self.value is None:
            self.value = self.last
        else:
            self._far = (self._far + [self.last])[-self.snap_n:] if abs(self.last - self.value) > self.snap else []
            if len(self._far) >= self.snap_n and max(self._far) - min(self._far) < 0.5 * self.snap:
                self.value, self._far = self.last, []
                return self.value
            step = self.alpha * (self.last - self.value)
            self.value += float(np.clip(step, -self.max_step, self.max_step))
        return self.value


def offset_to_mm(o, z_mm):
    """Độ lệch độ sâu (mm) ở cự ly z_mm ứng với o (1/m); dương = đo gần hơn thật."""
    return float(z_mm - 1000.0 / (1000.0 / z_mm + o))
