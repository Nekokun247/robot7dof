"""Tối ưu HÌNH DẠNG đường đi xa với ràng buộc hàm chắn (25/12/2026). Không phụ thuộc ROS, không ngẫu nhiên.

Đường tìm được (ba tầng CBF-QP hoặc OMPL) an toàn nhưng gồm vài đoạn thẳng nối bằng cung bo: robot phải hãm ở từng cung. Ở đây cả đường
được viết bằng MỘT đường cong trơn q(s) = Σ B_k(s) c_k (B-spline bậc 3 kẹp hai đầu, vài điểm điều khiển c_k ∈ R⁷) rồi chỉnh các c_k:
    min  ∫ ‖x''‖² ds + w ∫ ‖x'‖² ds            (x = q / v_max: đo theo thời gian của từng khớp)
    s.t. h_j(q(s_i)) ≥ 0  tại mọi điểm lấy mẫu s_i, mọi cặp j   (h_j = d_j − d_s, cùng hàm chắn với cbf_qp)
Mỗi vòng tuyến tính hoá h_j bằng đúng gradient a_j = nᵀJ_p của CBF-QP; hàng nào dự báo bị vi phạm thì phạt bình phương (Gauss–Newton),
nên chỉ phải giải một hệ tuyến tính nhỏ. Kết quả chỉ được NHẬN khi cả đường nội suy dày còn hợp lệ và chạy nhanh hơn đường cũ."""
from __future__ import annotations

import math
import time

import numpy as np

from robot7dof_bridge import cbf_qp, kin, smooth

N_CTRL = 7                      # điểm điều khiển, gồm hai đầu
N_S = 30                        # điểm lấy mẫu ràng buộc
RHO = 4e4                       # phạt vi phạm (1/m²)
STAGES = ((5.0, 0.015), (5.0, 0.004), (30.0, 0.004))   # (w, biên thêm ngoài d_s): đi rộng 15 mm nếu gần như không tốn thêm thời gian
GAIN = 0.03                     # mức biên hẹp hơn phải nhanh hơn chừng này mới được chọn
RAMP = 0.15                     # đầu / đích đã sát vật hơn mức đòi: tăng dần lên mức đó trong 15 % đường
LIM = math.radians(2.0)         # điểm điều khiển cách giới hạn khớp ít nhất chừng này
STEP = math.radians(5.0)        # bước tin cậy mỗi khớp mỗi vòng


def _basis(n, u, der=0):
    """Ma trận B-spline bậc 3 kẹp hai đầu (len(u) × n), đạo hàm bậc der theo u ∈ [0, 1]."""
    p = 3
    kn = np.r_[np.zeros(p), np.linspace(0.0, 1.0, n - p + 1), np.ones(p)]

    def b(i, k, x):
        if k == 0:
            last = (kn[i + 1] == 1.0) & (kn[i] < 1.0)
            return ((x >= kn[i]) & ((x < kn[i + 1]) | (last & (x <= 1.0)))).astype(float)
        out = np.zeros_like(x)
        if kn[i + k] > kn[i]:
            out += (x - kn[i]) / (kn[i + k] - kn[i]) * b(i, k - 1, x)
        if kn[i + k + 1] > kn[i + 1]:
            out += (kn[i + k + 1] - x) / (kn[i + k + 1] - kn[i + 1]) * b(i + 1, k - 1, x)
        return out

    def db(i, k, m, x):
        if m == 0:
            return b(i, k, x)
        out = np.zeros_like(x)
        if kn[i + k] > kn[i]:
            out += k / (kn[i + k] - kn[i]) * db(i, k - 1, m - 1, x)
        if kn[i + k + 1] > kn[i + 1]:
            out -= k / (kn[i + k + 1] - kn[i + 1]) * db(i + 1, k - 1, m - 1, x)
        return out
    u = np.asarray(u, float)
    return np.stack([db(i, p, der, u) for i in range(n)], axis=1)


_U = np.linspace(0.0, 1.0, N_S)
_B = _basis(N_CTRL, _U)
_G = np.linspace(0.0, 1.0, 201)
_K1 = (lambda D: D.T @ D / len(_G))(_basis(N_CTRL, _G, 1))
_K2 = (lambda D: D.T @ D / len(_G))(_basis(N_CTRL, _G, 2))
_DENSE = _basis(N_CTRL, np.linspace(0.0, 1.0, 241))


def _resample(qs, n):
    s = np.r_[0.0, np.cumsum(np.max(np.abs(np.diff(qs, axis=0)) / cbf_qp.QD_MAX, axis=1))]
    k = np.r_[True, np.diff(s) > 1e-12]
    u = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(u, s[k], qs[k, j]) for j in range(qs.shape[1])], axis=1)


def fit(qs):
    """Điểm điều khiển của B-spline gần đường qs nhất (bình phương tối thiểu), hai đầu trùng."""
    P = _resample(np.asarray(qs, float), 121)
    B = _basis(N_CTRL, np.linspace(0.0, 1.0, 121))
    C = np.zeros((N_CTRL, P.shape[1]))
    C[0], C[-1] = P[0], P[-1]
    C[1:-1] = np.linalg.lstsq(B[:, 1:-1], P - B[:, [0, -1]] @ C[[0, -1]], rcond=None)[0]
    return C


def curve(C):
    return _DENSE @ C


def ramp(s, need, d0, d1, w=RAMP):
    """Khoảng cách đòi hỏi tại s ∈ [0, 1]: need, riêng gần hai đầu bắt đầu từ mức chính tư thế đầu / đích đang có (robot vừa dừng sát vật)."""
    a = np.minimum(need, d0 - 5e-4 + np.maximum(need - d0, 0.0) * np.minimum(np.asarray(s) / w, 1.0))
    b = np.minimum(need, d1 - 5e-4 + np.maximum(need - d1, 0.0) * np.minimum((1.0 - np.asarray(s)) / w, 1.0))
    return np.minimum(np.where(d0 < need, a, need), np.where(d1 < need, b, need))


def optimise(qs, dist_fn, cbf: cbf_qp.CBFParams, path_ok, cost, *, valid=True, bound=0.0, stages=STAGES, n_iter=14, t_max=1.2):
    """qs: đường ban đầu (N×7, rad), có thể chỉ là đường gấp khúc qua một điểm vòng. path_ok(đường) -> bool; cost(đường) -> thời gian chạy (s).
    valid: qs tự nó đã an toàn; khi đó đường trả về không bao giờ chậm hơn qs. valid=False: chỉ dùng qs làm điểm xuất phát.
    bound: thời gian của đường thẳng (không cần an toàn), không đường nào nhanh hơn; đạt gần mức này thì thôi.
    stages: [(w, biên thêm m)], từ biên rộng tới hẹp; mức hẹp chỉ thắng khi nhanh hơn ≥ GAIN. Trả về (đường | None, thông tin)."""
    t0 = time.perf_counter()
    qs = np.asarray(qs, float)
    best, c_best = (qs, cost(qs)) if valid else (None, math.inf)
    info = {"cost_in": c_best, "cost_out": c_best, "iters": 0, "used": False, "log": []}

    def done():
        info.update(cost_out=c_best, used=best is not None and best is not qs, t_s=time.perf_counter() - t0)
        return best, info
    if valid and (np.max(np.abs(qs[-1] - qs[0])) < math.radians(5.0) or smooth.turn_deg(qs) < 5.0):
        return done()                                              # đường đã thẳng: không còn gì để tối ưu
    n, m = N_CTRL - 2, kin.N
    W2 = 1.0 / cbf_qp.QD_MAX ** 2
    lo = np.minimum(kin.Q_MIN + LIM, np.minimum(qs[0], qs[-1]))    # B-spline nằm trong bao lồi của điểm điều khiển: chặn các điểm này là
    hi = np.maximum(kin.Q_MAX - LIM, np.maximum(qs[0], qs[-1]))    # cả đường ở trong giới hạn khớp (hai đầu vốn sát giới hạn thì theo hai đầu)
    C = np.clip(fit(qs), lo, hi)
    d0, d1 = (min((x.d for x in dist_fn(q)), default=math.inf) for q in (qs[0], qs[-1]))
    for w, margin in stages:
        need = ramp(_U, cbf.d_safe + margin, d0, d1)
        K = _K2 / 50.0 + w * _K1
        H = np.kron(K[1:-1, 1:-1], np.diag(W2)) + 1e-6 * np.eye(n * m)
        for _ in range(n_iter):
            A, r = _rows(C, dist_fn, need)
            f = -((K @ C)[1:-1] * W2).ravel()
            d = _solve(H, f, A, r)
            big = float(np.max(np.abs(d)))
            if big > STEP:
                d *= STEP / big
            C[1:-1] = np.clip(C[1:-1] + d.reshape(n, m), lo, hi)
            info["iters"] += 1
            if big < math.radians(0.15) or time.perf_counter() - t0 > t_max:
                break
        cand = curve(C)
        cand[0], cand[-1] = qs[0], qs[-1]
        c = cost(cand)
        ok = c < c_best * (1.0 - GAIN) and path_ok(cand)
        info["log"].append((w, margin, round(float(c), 2), ok))
        if ok:
            best, c_best = cand, c
        if c_best <= bound * 1.03 or time.perf_counter() - t0 > t_max:
            break
    return done()


def _rows(C, dist_fn, need):
    """Hàng tuyến tính hoá A δ + r ≥ 0 của mọi hàm chắn gần biên, theo bước δ của các điểm điều khiển giữa. need: mức đòi tại từng _U."""
    m = kin.N
    Q = np.clip(_B @ C, kin.Q_MIN, kin.Q_MAX)
    rows, res = [], []
    for i in range(1, N_S - 1):
        prox = [x for x in dist_fn(Q[i]) if x.d < need[i] + 0.03]
        if not prox:
            continue
        F = kin.fk_frames(Q[i])
        for x in prox:
            a = x.n @ kin.jacobian(F, upto=x.k, point=x.p)[:3] if x.k > 0 else np.zeros(m)
            if x.is_self and x.k2 > 0:
                a = a - x.n @ kin.jacobian(F, upto=x.k2, point=x.p2)[:3]
            rows.append(np.kron(_B[i, 1:-1], a))
            res.append(x.d - need[i])
    return np.array(rows).reshape(-1, (N_CTRL - 2) * m), np.array(res)


def _solve(H, f, A, r, n_set=6):
    """min ½δᵀHδ − fᵀδ + ½ρ Σ min(0, A δ + r)²: thêm dần hàng bị vi phạm vào tập phạt (2–4 lần là đứng yên)."""
    if len(A) == 0:
        return np.linalg.solve(H, f)
    act = r < 0
    d = np.zeros(len(f))
    for _ in range(n_set):
        Aa = A[act]
        d = np.linalg.solve(H + RHO * Aa.T @ Aa, f - RHO * Aa.T @ r[act])
        new = act | (A @ d + r < 0)
        if np.array_equal(new, act):
            break
        act = new
    return d
