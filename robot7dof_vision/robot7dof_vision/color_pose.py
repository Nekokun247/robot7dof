"""Tâm ngang và góc xoay của vật hộp lấy từ CẠNH MẶT TRÊN trên ảnh màu; chiều cao vẫn lấy từ độ sâu.

Vì sao: camera độ sâu bo tròn góc và ăn mòn không đều mép mặt trên. Với hộp 28x28 mm (~40 điểm ảnh) phần còn lại gần như hình tròn, nên
cv2.minAreaRect cho góc trôi và tâm lệch dù hộp đứng yên. Ảnh thật 27/12/2026, 10 khung: độ sâu lệch 5-16 độ và 3.5-4.7 mm so với
cạnh trên ảnh màu; cạnh trên ảnh màu lặp lại trong 1.6 độ và 0.5 mm.

Cách làm: biết kích thước hộp (nominal) và độ cao mặt trên, dò hình chữ nhật đúng cỡ (x, y, góc) sao cho gradient vuông góc với 4 cạnh lớn
nhất VÀ bóng của cả hộp (mặt trên + đáy) trùng viền mặt nạ YOLO (thiếu điều kiện sau thì dễ bám nhầm viền nắp in trên hộp). Không đủ 4 cạnh rõ (bị che, tối, vật khác cỡ) thì trả None và nơi gọi giữ kết quả độ sâu.
Không phụ thuộc ROS."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class ColorFit:
    dx_mm: float            # dời tâm dọc trục dài / trục ngắn (hệ R_cam ban đầu)
    dy_mm: float
    dyaw_rad: float         # xoay thêm quanh pháp tuyến ván
    score: float            # 0..1: trung bình 4 cạnh
    weakest: float          # 0..1: cạnh yếu nhất
    mask_px: float          # lệch trung bình giữa bóng hộp và viền mặt nạ (điểm ảnh)
    margin: float           # điểm hơn nghiệm tốt nhì ở góc khác (> 8 độ)


def nominal_faces(size_mm, nominal, tol_mm=10.0, tol_h_mm=8.0):
    """(dài, rộng) danh định của mặt trên ứng với cỡ đo (dài, rộng, cao), hoặc None nếu không giống vật danh định ở tư thế nào."""
    d = [float(v) for v in nominal]
    if len(d) != 3 or min(d) <= 0:
        return None
    lm, wm = max(size_mm[0], size_mm[1]), min(size_mm[0], size_mm[1])
    best = None
    for k in range(3):
        w, l_ = sorted(d[j] for j in range(3) if j != k)
        e = (abs(size_mm[2] - d[k]), abs(lm - l_), abs(wm - w))
        if e[0] <= tol_h_mm and max(e[1:]) <= tol_mm and (best is None or sum(e) < best[0]):
            best = (sum(e), l_, w)
    return None if best is None else best[1:]


class TopFaceFitter:
    """fit(bgr, tâm mặt trên (m, hệ camera), R_cam, (dài, rộng) mm, cao mm, viền mặt nạ px) -> ColorFit | None."""
    N = 15                       # số điểm lấy mẫu mỗi cạnh
    W_MASK = 0.10                # trừ mỗi điểm ảnh lệch viền mặt nạ
    CAP_PX = 4.0                 # một phần mặt nạ bị che / thừa không kéo cả nghiệm

    def __init__(self, K, D, search_mm=7.0, min_score=0.40, min_edge=0.12, max_mask_px=2.5, min_margin=0.02):
        self.K, self.D = np.asarray(K, float), np.asarray(D, float)
        self.search, self.min_score, self.min_edge = float(search_mm), float(min_score), float(min_edge)
        self.max_mask, self.min_margin = float(max_mask_px), float(min_margin)
        t = np.linspace(-0.42, 0.42, self.N)
        o = np.full(self.N, 0.5)
        # 4 cạnh trong hệ mặt trên, đơn vị = cạnh: (điểm mẫu, pháp tuyến)
        self._e = np.stack([np.column_stack(v) for v in ((t, -o), (o, t), (t, o), (-o, t))])          # 4 x N x 2
        self._n = np.array([(0.0, 1.0), (1.0, 0.0), (0.0, 1.0), (1.0, 0.0)])
        self._c = np.array([(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)])
        a = np.arange(24) * (2 * math.pi / 24)
        self._dir = np.column_stack([np.cos(a), np.sin(a)])                                            # 24 hướng đo bóng

    def _affine(self, P, R):
        """Điểm P (mm) và hệ R -> (điểm ảnh, ma trận 2x2 px/mm). Mặt phẳng gần song song ảnh nên affine quanh tâm là đủ."""
        q = cv2.projectPoints(np.array([P, P + 10 * R[:, 0], P + 10 * R[:, 1]], float), np.zeros(3), np.zeros(3), self.K, self.D)[0].reshape(-1, 2)
        return q[0], np.column_stack([(q[1] - q[0]) / 10, (q[2] - q[0]) / 10])

    @staticmethod
    def _rot(Q):
        c, s = np.cos(Q[:, 2]), np.sin(Q[:, 2])
        return np.stack([np.stack([c, -s], 1), np.stack([s, c], 1)], 1)                                # M x 2 x 2

    def _edges(self, Q, k):
        """Q: M x 4 (x, y mm; góc rad; phình mm) -> M x 4 điểm mỗi cạnh, 0..1."""
        R, M = self._rot(Q), len(Q)
        dim = k["lw"][None] + Q[:, 3:4]
        w = np.einsum("mij,menj->meni", R, self._e[None] * dim[:, None, None]) + Q[:, None, None, :2]
        uv = (w @ k["J"].T + k["p0"]).astype(np.float32)
        n = np.einsum("mij,ej->mei", R, self._n) @ k["Jn"].T                                           # pháp tuyến trên ảnh
        n /= np.linalg.norm(n, axis=2, keepdims=True)
        g = cv2.remap(k["g"], uv[..., 0].reshape(M, -1), uv[..., 1].reshape(M, -1), cv2.INTER_LINEAR,
                      borderMode=cv2.BORDER_CONSTANT).reshape(M, 4, self.N, 6)
        d = g[..., :3] * n[:, :, None, None, 0] + g[..., 3:] * n[:, :, None, None, 1]
        return np.minimum(np.sqrt((d * d).sum(-1)) / k["clip"], 1.0).mean(-1)

    def _mask_px(self, Q, k):
        """Lệch (px) giữa bóng hộp và viền mặt nạ, đo bằng hàm tựa theo 24 hướng."""
        c = np.einsum("mij,cj->mci", self._rot(Q), self._c * k["lw"]) + Q[:, None, :2]                 # M x 4 x 2 (mm)
        h = np.maximum((c @ k["J"].T + k["p0"]) @ self._dir.T, (c @ k["Jb"].T + k["pb"]) @ self._dir.T).max(1)
        return np.minimum(np.abs(h - k["hm"]), self.CAP_PX).mean(1)

    def _score(self, Q, k):
        E, m = self._edges(Q, k), self._mask_px(Q, k)
        return (E.sum(1) + 1.5 * E.min(1)) / 5.5 - self.W_MASK * m - 0.004 * np.abs(Q[:, 3]), E, m

    def fit(self, bgr, top_m, R_cam, lw_mm, h_mm, poly_px):
        top, R = np.asarray(top_m, float) * 1000.0, np.asarray(R_cam, float)
        lw = np.array([max(lw_mm), min(lw_mm)], float)
        poly = np.asarray(poly_px, float).reshape(-1, 2)
        if top[2] < 100.0 or len(poly) < 3:
            return None
        p0, J = self._affine(top, R)
        pb, Jb = self._affine(top - R[:, 2] * float(h_mm), R)
        rad = int(math.ceil((0.5 * math.hypot(*lw) + self.search + 3.0) * np.linalg.norm(J, 2))) + 4
        H, W = bgr.shape[:2]
        o = np.array([int(p0[0]) - rad, int(p0[1]) - rad])
        x1, y1 = o + 2 * rad + 1
        if o.min() < 0 or x1 > W or y1 > H:
            return None
        g = cv2.GaussianBlur(bgr[o[1]:y1, o[0]:x1], (0, 0), 1.0).astype(np.float32)
        gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3) / 8, cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3) / 8
        mag = np.sqrt((gx * gx + gy * gy).sum(-1))
        k = dict(lw=lw, g=np.dstack([gx, gy]), p0=p0 - o, J=J, Jn=np.linalg.inv(J).T, pb=pb - o, Jb=Jb,
                 clip=float(np.clip(np.percentile(mag, 92), 4.0, 25.0)),      # theo tương phản tại chỗ: ảnh tối vẫn dò được
                 hm=((poly - o) @ self._dir.T).max(0))

        square = lw[0] <= 1.15 * lw[1]
        yaws = np.radians(np.arange(-45.0, 45.0, 3.0) if square else np.arange(-21.0, 21.1, 3.0))      # hộp dài: độ sâu đã cho góc gần đúng
        sh = np.arange(-self.search, self.search + 0.1, 1.4)
        # Viền mặt nạ loại trước phần lớn ứng viên (rẻ): hàm tựa = dời tâm . hướng + phần chỉ phụ thuộc góc
        c = np.einsum("mij,cj->mci", self._rot(np.column_stack([yaws * 0, yaws * 0, yaws])), self._c * lw)
        U = np.array(np.meshgrid(sh, sh, indexing="ij")).reshape(2, -1).T
        J2 = 0.5 * (J + Jb)
        h0 = np.maximum((c @ J.T + k["p0"]) @ self._dir.T, (c @ Jb.T + k["pb"]) @ self._dir.T).max(1)      # góc x 24
        r = np.abs(((U @ J2.T) @ self._dir.T)[:, None] + (h0 - k["hm"])[None])                             # dời x góc x 24
        m = np.minimum(r, self.CAP_PX).mean(2).ravel()
        i = np.argpartition(m, 240)[:240]
        iu, ia = np.divmod(i, len(yaws))
        G = np.column_stack([U[iu], yaws[ia], yaws[ia] * 0.0])
        S = self._score(G, k)[0]
        # tinh chỉnh 3 đỉnh ở 3 góc khác nhau, để không chọn nhầm vì lưới thô
        left, peaks = np.ones(len(G), bool), []
        per = math.pi / 2 if square else math.pi
        diff = lambda u, v: np.abs((u - v + per / 2) % per - per / 2)  # noqa: E731
        for _ in range(3):
            if not left.any():
                break
            i = int(np.argmax(np.where(left, S, -9.0)))
            peaks.append(self._polish(G[i].copy(), k))
            left &= diff(G[:, 2], G[i, 2]) > math.radians(8.0)
        peaks.sort(key=lambda r: -r[0])
        s, Q, E, m = peaks[0]
        other = [r[0] for r in peaks[1:] if diff(r[1][2], Q[2]) > math.radians(8.0)]
        margin = s - max(other) if other else 1.0
        if (s < self.min_score or E.min() < self.min_edge or m > self.max_mask or margin < self.min_margin
                or max(abs(Q[0]), abs(Q[1])) > self.search + 1.0):
            return None
        yaw = (Q[2] + per / 2) % per - per / 2
        return ColorFit(float(Q[0]), float(Q[1]), float(yaw), float(s), float(E.min()), float(m), float(margin))

    def _polish(self, Q, k):
        st = np.array([0.7, 0.7, math.radians(1.5), 0.7])
        off = np.vstack([np.zeros(4), np.eye(4), -np.eye(4), [[a, b, c, 0] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]])
        s, E, m = -9.0, None, 0.0
        for _ in range(30):
            C = Q + off * st
            C[:, 3] = np.clip(C[:, 3], -1.5, 1.5)                      # sai cỡ ±1.5 mm: giấy hộp phồng, độ cao đo lệch
            t, e, mm = self._score(C, k)
            i = int(np.argmax(t))
            s, Q, E, m = float(t[i]), C[i], e[i], float(mm[i])
            if i == 0:
                st = st / 2
                if st[0] < 0.08:
                    break
        return s, Q, E, m
