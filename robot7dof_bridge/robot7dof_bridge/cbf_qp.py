"""Giai đoạn 5 — tránh vật cản ở mức vận tốc khớp cho tay máy 7 bậc dư (numpy thuần, không phụ thuộc ROS).

D. CBF-QP (thuật toán đề xuất): mỗi chu kỳ Δt giải một QP 7 biến q̇
      min ½‖J q̇ − v_ref‖²_W + ½λ‖q̇‖² + ½μ‖q̇ − q̇_phụ‖²,   v_ref = ẋ_d + K e
      s.t.  nⱼᵀ J_pⱼ q̇ ≥ −α (dⱼ − d_s)                      mỗi cặp khâu–vật cản có dⱼ < d_act
            n_ABᵀ (J_A − J_B) q̇ ≥ −α (d_AB − d_s)            mỗi cặp tự va chạm có d_AB < d_act
            q̇_min ≤ q̇ ≤ q̇_max  (vận tốc khớp + khoảng cách tới giới hạn vị trí trong một chu kỳ)
   h = d − d_s là hàm chắn: ràng buộc ⇔ ḣ ≥ −α h ⇒ h(t) ≥ h(0) e^{−αt} ≥ 0 (tập an toàn bất biến).
   Bù trễ: trễ τ giữa lệnh và chuyển động ⇒ chọn α ≤ 1/(e·τ) (điều kiện không dao động của ḣ = −α h(t − τ)).
   Nhiệm vụ bám là mục tiêu MỀM (trong hàm mục tiêu), an toàn là ràng buộc CỨNG ⇒ QP luôn khả thi (q̇ = 0 thỏa mọi
   ràng buộc khi h ≥ 0), khi xung đột thì robot lệch quỹ đạo chứ không chạm.

C. Luật tầng cao của bài báo đối chứng (Nguyen, Tran, Le, Dang — ICMT2025), mở rộng cho 7 bậc:
   sai số 6D, khoảng cách FCL từ ĐIỂM GẦN NHẤT trên khâu (thay vì tâm khớp – tâm vật cản tròn), nghịch đảo giả có
   trọng số A⁺_K = K Aᵀ/(A K Aᵀ + ε) (để V̇ = −η A K Aᵀ ≤ 0 đúng khi K ≠ I) và giới hạn vận tốc khớp.

Bộ giải QP: phương pháp tập hoạt động nguyên thủy cho QP lồi chặt (Nocedal & Wright, Numerical Optimization,
Thuật toán 16.3), xuất phát từ q̇ = 0 (luôn khả thi). 7 biến, vài chục ràng buộc: vài lần lặp.
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field
from typing import NamedTuple

import numpy as np

from robot7dof_bridge import kin

# vận tốc khớp lớn nhất của robot thật (rad/s, URDF / joint_limits.yaml)
QD_MAX = np.array([0.6981, 0.6981, 0.8727, 1.0472, 1.5708, 1.5708, 1.5708])


# ---------------------------------------------------------------- bộ giải QP
QP_EPS = 2e-10                   # m/s, rad/s: nới mỗi hàng một lượng khác nhau cỡ này


def solve_qp(H, f, A, b, x0=None, max_iter=100, tol=1e-10):
    """min ½xᵀHx + fᵀx  s.t.  A x ≥ b  (H đối xứng xác định dương). Phương pháp tập hoạt động nguyên thủy.
    x0 phải khả thi (mặc định 0, cần b ≤ 0). Trả về (x, λ, số lần lặp, tập hoạt động).

    Suy biến: nhiều hàng cùng chạm một lúc (đúng ở biên an toàn thì b = 0 nên MỌI hàng đều hoạt động tại x = 0; hai mặt tách trùng nhau;
    khớp sát giới hạn) làm KKT kỳ dị, nhân tử không duy nhất: bộ giải bỏ nhầm hàng rồi quay vòng tới hết max_iter, trả về x = 0 (robot tưởng
    kẹt) hoặc lấn hàng 4e-3 m/s. Nới mỗi hàng một lượng rất nhỏ và KHÁC NHAU thì không còn hai hàng chạm cùng lúc."""
    n = H.shape[0]
    x = np.zeros(n) if x0 is None else np.asarray(x0, float).copy()
    m = A.shape[0]
    b = b - QP_EPS * (1.0 + (0.6180339887498949 * np.arange(1, m + 1)) % 1.0)
    W = [i for i in range(m) if abs(A[i] @ x - b[i]) <= 1e-12]
    lam, full = np.zeros(m), False
    for it in range(max_iter):
        g = H @ x + f
        Aw = A[W] if W else np.zeros((0, n))
        k = len(W)
        # KKT của bài toán con đẳng thức: H p − A_Wᵀ μ = −g,  A_W p = 0
        K = np.zeros((n + k, n + k))
        K[:n, :n], K[:n, n:], K[n:, :n] = H, -Aw.T, Aw
        rhs = np.concatenate([-g, np.zeros(k)])
        try:                                                    # KKT thường khả nghịch: giải trực tiếp (nhanh)
            sol = np.linalg.solve(K, rhs)
            if not np.all(np.isfinite(sol)):
                raise np.linalg.LinAlgError
        except np.linalg.LinAlgError:                          # ràng buộc hoạt động phụ thuộc tuyến tính
            sol = np.linalg.lstsq(K, rhs, rcond=None)[0]
        p, mu = sol[:n], sol[n:]
        # Đã ở nghiệm của bài toán con: p = 0, hoặc vừa đi trọn bước tới đó mà tập hoạt động không đổi. Chỉ xét p = 0 thì không đủ: trọng số
        # chênh nhau 1e6 làm p dao động quanh 1e-10, hết max_iter mà trả về nghiệm sai (28/12/2026: gia tốc lệnh vượt trần 10 lần).
        if full or np.linalg.norm(p) <= 1e-12 * max(1.0, np.linalg.norm(x)) + 1e-14:
            full = False
            lam[:] = 0.0
            if k == 0:
                return x, lam, it, W
            j = int(np.argmin(mu))
            if mu[j] >= -tol:                                   # mọi nhân tử ≥ 0: tối ưu (KKT)
                lam[W] = mu
                return x, lam, it, W
            W.pop(j)                                            # bỏ ràng buộc có nhân tử âm nhất
            continue
        # bước dài nhất giữ khả thi
        step, block = 1.0, -1
        ap_all = A @ p
        cand = ap_all < -1e-14
        if W:
            cand[W] = False
        if np.any(cand):
            idx = np.flatnonzero(cand)
            s_all = (b[idx] - A[idx] @ x) / ap_all[idx]
            j = int(np.argmin(s_all))                          # chỉ số nhỏ nhất khi bằng nhau, như vòng lặp cũ
            if s_all[j] < step:
                step, block = max(float(s_all[j]), 0.0), int(idx[j])
        x = x + step * p
        if block >= 0:
            W.append(block)
        full = block < 0
    return x, lam, max_iter, W


# ---------------------------------------------------------------- tham số
@dataclass
class CBFParams:
    alpha: float = 2.0           # 1/s: tốc độ cho phép tiến lại gần biên an toàn (ḣ ≥ −α h)
    d0: float = 0.008            # m: khoảng an toàn danh định
    e_track: float = 0.002       # m: biên bù sai số bám của cơ cấu chấp hành (đo trên robot thật)
    tau: float = 0.0             # s: trễ lệnh → chuyển động; > 0 ⇒ α_hiệu dụng ≤ 1/(e τ)
    d_act: float = 0.06          # m: chỉ thêm ràng buộc cho cặp gần hơn mức này
    cache_s: float = float("inf")  # s: thời gian giữ mặt phẳng tách đã gặp (inf = cả đoạn thẳng, 0 = tắt)
    plane_keep: float = 0.010    # m: bỏ mặt phẳng nhớ khi cặp (khâu, vật cản) đã cách xa hơn d_s + plane_keep
    k_pos: float = 4.0           # 1/s: phản hồi sai số vị trí
    k_rot: float = 4.0           # 1/s: phản hồi sai số hướng
    w_rot: float = 0.10          # m/rad: quy đổi sai số hướng về độ dài trong W
    lam: float = 1e-5            # tắt dần: H luôn xác định dương, không suy biến
    mu: float = 2e-3             # trọng số mục tiêu phụ (gradient H(q) của giai đoạn 4)
    k_lim: float = 0.5           # mỗi chu kỳ chỉ đi tối đa k_lim × khoảng còn lại tới giới hạn vị trí
    qd_scale: float = 0.5        # tỉ lệ vận tốc khớp lớn nhất được dùng
    qd_max: np.ndarray = field(default_factory=lambda: QD_MAX.copy())
    tight: dict = field(default_factory=dict)   # tên cặp -> d_s riêng (m) của cặp vốn đã sát nhau hơn d_s ở tư thế đích

    @property
    def d_safe(self):
        """d_s = d₀ + biên sai số bám."""
        return self.d0 + self.e_track

    def ds(self, name):
        """Biên an toàn của một cặp (Proximity.name)."""
        return min(self.d_safe, self.tight.get(name, math.inf))

    @property
    def alpha_eff(self):
        """α hiệu dụng: thỏa α τ ≤ 1/e khi có trễ."""
        return self.alpha if self.tau <= 0 else min(self.alpha, 1.0 / (math.e * self.tau))


def _weights(p: CBFParams):
    return np.array([1.0, 1.0, 1.0, p.w_rot ** 2, p.w_rot ** 2, p.w_rot ** 2])


def _moving(x):
    """Cặp có ít nhất một phía chuyển động theo q (cặp tự va chạm có thể có phía thân là base_link, k = 0)."""
    return x.k > 0 or (x.is_self and x.k2 > 0)


class Plane(NamedTuple):
    """Một mặt phẳng tách đã nhớ giữa khâu k và vật cản `name` (xem update_planes)."""
    step: int              # chu kỳ gặp lần cuối
    k: int                 # khâu
    loc: np.ndarray        # điểm trên khâu, hệ {k}
    p_o: np.ndarray        # điểm gần nhất trên vật cản, hệ base
    n: np.ndarray          # pháp tuyến đơn vị, từ vật cản sang khâu
    name: str              # tên cặp


def barrier_rows(q, F, prox, p: CBFParams, planes=()):
    """Các hàng ràng buộc CBF  a q̇ ≥ b  cho mọi cặp có d < d_act, cộng các mặt phẳng tách đã lưu (planes: [Plane]).
    Cặp (khâu, vật cản) đã có mặt phẳng thì không lấy lại từ prox: điểm gần nhất hiện tại của nó đã nằm trong planes.
    Trả về (A, b, h) với h = d − d_s từng hàng."""
    rows, rhs, hs = [], [], []
    al = p.alpha_eff
    covered = {(c.k, c.name) for c in planes}
    for _, k, p_loc, p_o, n, name in planes:
        # vật cản lồi O, mặt phẳng tách qua p_O pháp tuyến n: dist(p, O) ≥ nᵀ(p − p_O) với mọi p ⇒ ràng buộc trên
        # khoảng cách tới mặt phẳng là bảo thủ (an toàn); p gắn cứng trên khâu k (p_loc trong hệ {k})
        pw = F[k][:3, :3] @ p_loc + F[k][:3, 3]
        ds = p.ds(name)
        h = float(n @ (pw - p_o)) - ds
        if h + ds >= p.d_act:
            continue
        a = n @ kin.jacobian(F, upto=k, point=pw)[:3]
        if np.linalg.norm(a) < 1e-9:
            continue
        rows.append(a)
        rhs.append(min(-al * h, 0.0))
        hs.append(h)
    for x in prox:
        if x.d >= p.d_act or not _moving(x) or (not x.is_self and (x.k, x.name) in covered):
            continue
        a = x.n @ kin.jacobian(F, upto=x.k, point=x.p)[:3]
        if x.is_self:
            a = a - x.n @ kin.jacobian(F, upto=x.k2, point=x.p2)[:3]
        if np.linalg.norm(a) < 1e-9:                    # cặp không đổi khoảng cách theo q (vd. hai phần cùng khâu)
            continue
        h = x.d - p.ds(x.name)
        rows.append(a)
        # đã ở trong biên (h < 0, chỉ xảy ra nếu bắt đầu ở đó): không cho lại gần thêm (ḣ ≥ 0) để q̇ = 0 vẫn khả thi
        rhs.append(min(-al * h, 0.0))
        hs.append(h)
    if not rows:
        return np.zeros((0, kin.N)), np.zeros(0), np.zeros(0)
    return np.array(rows), np.array(rhs), np.array(hs)


def velocity_bounds(q, dt, p: CBFParams, acc=None):
    """q̇_min, q̇_max theo vận tốc lớn nhất và quãng còn lại tới giới hạn vị trí.
    Lập đường ngoại tuyến (acc = None): mỗi chu kỳ đi tối đa k_lim phần quãng còn lại; luật thời gian đặt sau.
    Trực tuyến (acc, rad/s²): phải còn đủ quãng để hãm với gia tốc acc, v²/(2·acc) + v·dt/2 ≤ quãng còn lại. Quy tắc k_lim không dùng
    được ở đây: nó đòi hãm nhanh hơn acc nhiều lần ngay sát giới hạn."""
    vmax = p.qd_max * p.qd_scale

    def cap(room):
        room = np.maximum(room, 0.0)
        if acc is None:
            return np.minimum(vmax, p.k_lim * room / dt)
        return np.minimum(vmax, acc * (np.sqrt(dt * dt / 4.0 + 2.0 * room / acc) - dt / 2.0))
    return -cap(q - kin.Q_MIN), cap(kin.Q_MAX - q)


def cbf_step(q, F, e, xd_dot, prox, dt, p: CBFParams, qd_sec=None, planes=(), lock=(), one_way=None):
    """Một chu kỳ CBF-QP. e = [p_d − p; log(R_d Rᵀ)] (kin.pose_error), xd_dot = vận tốc tham chiếu 6D.
    lock: chỉ số các khớp phải đứng yên. one_way = {khớp: ±1}: khớp chỉ được quay theo chiều đó. Trả về (q̇, info)."""
    lock = list(lock)
    J = kin.jacobian(F)
    J[:, lock] = 0.0                                    # khớp khoá không đóng góp gì -> nghiệm QP của nó đúng bằng 0
    Wd = _weights(p)
    v_ref = xd_dot + np.concatenate([p.k_pos * e[:3], p.k_rot * e[3:]])
    JW = J.T * Wd
    H = JW @ J + p.lam * np.eye(kin.N)
    f = -JW @ v_ref
    if qd_sec is not None:                              # ½μ‖q̇ − q̇_phụ‖²: chỉ khi có mục tiêu phụ
        # chiếu vào null-space của J: q̇_phụ ∈ N(J) ⇒ (JᵀWJ + μI) q̇_phụ = μ q̇_phụ, nên số hạng phụ cộng thêm đúng
        # q̇_phụ vào nghiệm mà không làm lệch vận tốc đầu công cụ (không gây sai số dừng của nhiệm vụ bám)
        qd_sec = np.array(qd_sec, float)
        qd_sec[lock] = 0.0
        qd_sec = qd_sec - np.linalg.pinv(J) @ (J @ qd_sec)
        H += p.mu * np.eye(kin.N)
        f -= p.mu * qd_sec
    Ab, bb, hs = barrier_rows(q, F, prox, p, planes)
    lo, hi = velocity_bounds(q, dt, p)
    if one_way:
        lo, hi = np.array(lo, float), np.array(hi, float)
        for j, sgn in one_way.items():
            lo[j], hi[j] = (max(lo[j], 0.0), max(hi[j], 0.0)) if sgn > 0 else (min(lo[j], 0.0), min(hi[j], 0.0))
    if lock:
        Ab = np.array(Ab, float)
        Ab[:, lock] = 0.0
        lo, hi = np.array(lo, float), np.array(hi, float)
        lo[lock], hi[lock] = -1.0, 1.0                  # không để giới hạn khớp đẩy khớp đang khoá
    A = np.vstack([Ab, np.eye(kin.N), -np.eye(kin.N)])
    b = np.concatenate([bb, lo, -hi])
    t0 = time.perf_counter()
    qd, lam, it, act = solve_qp(H, f, A, b)
    t_qp = time.perf_counter() - t0
    n_cbf = len(bb)
    info = {"t_qp": t_qp, "iters": it, "n_cbf": n_cbf,
            "n_cbf_active": sum(1 for i in act if i < n_cbf),
            "h_min": float(hs.min()) if len(hs) else None,
            "task_res": float(np.linalg.norm((J @ qd - v_ref) * np.sqrt(Wd)))}
    return qd, info


# ---------------------------------------------------------------- luật đối chứng: tầng cao bài báo ICMT2025
@dataclass
class PaperParams:
    gamma: float = 1.0
    eta: float = 200.0           # hệ số giảm V (quét η ∈ {60, 200, 600} × w_rot ∈ {0.1, 0.3, 0.5} không vật cản: chọn cặp tốt nhất)
    K: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.0, 1.5, 1.0, 1.0, 1.0, 1.0]))
    a: float = 7.0               # biên độ thế đẩy (bài báo: a₁ = a₂ = 7)
    mu_s: float = 10.0           # độ dốc sigmoid μ (bài báo: 10)
    beta: float = 0.8            # α_p = e^{−(R₂² − R₁²)}/β (bài báo: β = 0.8)
    R1: float = 0.0              # m: bán kính vật cản (khoảng cách FCL đã tính tới bề mặt -> 0)
    R2: float = 0.03             # m: khoảng an toàn mong muốn
    ell: float = 0.03            # m: thang độ dài chuẩn hóa khoảng cách (bài báo dùng m với khâu 1 m)
    lam_g: float = 1.0           # độ dốc hàm đổi biến khớp g
    eps: float = 1e-6            # nghịch đảo giả tắt dần
    w_rot: float = 0.30          # trọng số hướng trong V (chỉnh cùng η, xem trên)
    d_act: float = 0.10
    qd_scale: float = 0.5
    qd_max: np.ndarray = field(default_factory=lambda: QD_MAX.copy())


_QV_MAX = 25.0     # |λ q_v| ≤ 25: σ ∈ [1.4e-11, 1 − 1.4e-11], θ luôn nằm TRONG giới hạn, không tràn số


def _sig(z):
    return 1.0 / (1.0 + np.exp(-np.clip(z, -_QV_MAX, _QV_MAX)))


def _g(qv, lam):
    """θ = g(q_v) = (θ_max − θ_min) σ(λ q_v) + θ_min (bài báo, công thức (6))."""
    return (kin.Q_MAX - kin.Q_MIN) * _sig(lam * qv) + kin.Q_MIN


def _g_inv(th, lam):
    r = np.clip((th - kin.Q_MIN) / (kin.Q_MAX - kin.Q_MIN), _sig(-_QV_MAX), _sig(_QV_MAX))
    return -np.log(1.0 / r - 1.0) / lam


def paper_step(q, F, e, xd_dot, prox, p: PaperParams):
    """θ̇_d = K(−η Aᵀ − A⁺_K B),  A = γ ẽᵀ W J + Σ c_j n_jᵀ J_pj,  B = −γ ẽᵀ W ẋ_d,  ẽ = x − x_d = −e.
    Thế đẩy Φ_j = a/(1 + e^{−μ(φ_j − α_p)}), φ_j = e^{−(d_j² − R₁²)/ℓ²} (bài báo: φ = e^{−(‖x_i − x_obs‖² − R₁²)})."""
    J = kin.jacobian(F)
    Wd = _weights(p)
    et = -e
    A = p.gamma * (et * Wd) @ J
    B = -p.gamma * (et * Wd) @ xd_dot
    alpha_p = math.exp(-(p.R2 ** 2 - p.R1 ** 2) / p.ell ** 2) / p.beta
    n_pairs = 0
    for x in prox:
        if x.d >= p.d_act or not _moving(x):
            continue
        a = x.n @ kin.jacobian(F, upto=x.k, point=x.p)[:3]
        if x.is_self:
            a = a - x.n @ kin.jacobian(F, upto=x.k2, point=x.p2)[:3]
        phi = math.exp(-(x.d ** 2 - p.R1 ** 2) / p.ell ** 2)
        z = math.exp(-p.mu_s * (phi - alpha_p))
        dsig = p.a * p.mu_s * z / (1.0 + z) ** 2                  # dΦ/dφ
        dphi = -2.0 * x.d / p.ell ** 2 * phi                       # dφ/dd
        A = A + dsig * dphi * a                                    # dΦ/dt = (dΦ/dφ)(dφ/dd) ḋ,  ḋ = a θ̇
        n_pairs += 1
    AK = A * p.K
    th_d = -p.eta * AK - AK * (B / (AK @ A + p.eps))               # K(−ηAᵀ − A⁺_K B)
    vmax = p.qd_max * p.qd_scale
    s = float(np.max(np.abs(th_d) / vmax))
    if s > 1.0:                                                    # giới hạn vận tốc (bài báo không có)
        th_d = th_d / s
    return th_d, {"n_pairs": n_pairs, "V_dot": float(A @ th_d + B)}


# ---------------------------------------------------------------- bám đoạn thẳng
def _stuck_reason(q, n_cbf_active):
    if n_cbf_active > 0:
        return "bị chặn: ràng buộc an toàn giữ robot lại, không tới được đích"
    at = [i + 1 for i in range(kin.N) if min(q[i] - kin.Q_MIN[i], kin.Q_MAX[i] - q[i]) < math.radians(0.5)]
    if at:
        return f"chạm giới hạn khớp J{', J'.join(map(str, at))}: đích ngoài tầm với theo đường thẳng"
    return "không hội tụ về đích trong thời gian cho phép"



def update_planes(cache, prox, F, k, dt, params: CBFParams):
    """Bộ nhớ mặt phẳng tách (mục 6 tài liệu lý thuyết). Điểm gần nhất trên mesh không lồi có thể NHẢY giữa các vùng
    của khâu: chỉ ràng buộc điểm hiện tại thì vùng kia lén tiến vào. Giữ các điểm gần nhất đã gặp (gắn cứng vào khâu)
    cùng mặt phẳng tách của chúng và ràng buộc tất cả. cache: [Plane], sửa tại chỗ; trả về danh sách còn hiệu lực."""
    if params.cache_s <= 0:
        return []
    for x in prox:
        if x.is_self or x.k <= 0 or x.d >= params.d_act:
            continue
        Rk, tk = F[x.k][:3, :3], F[x.k][:3, 3]
        loc = Rk.T @ (x.p - tk)
        new = Plane(k, x.k, loc, x.p - x.d * x.n, x.n.copy(), x.name)
        hit = [i for i, c in enumerate(cache) if c.k == x.k and c.name == x.name and np.linalg.norm(c.loc - loc) < 0.002]
        if hit:                                             # gặp lại: cập nhật mặt phẳng và làm mới thời điểm
            cache[hit[0]] = new
        else:
            cache.append(new)
    # Mặt phẳng tách chỉ là cận dưới BẢO THỦ. Khi khâu đã đi vòng qua vật cản, mặt phẳng cũ có thể chặn chuyển động
    # hợp lệ dù khâu đang ở xa. Khoảng cách FCL hiện tại của cặp (khâu, vật cản) là min trên CẢ khâu, nên nếu nó
    # ≥ d_s + plane_keep thì mọi điểm của khâu (kể cả vùng chưa từng là điểm gần nhất) đều đang an toàn: bỏ mặt phẳng.
    pair_d = {}
    for x in prox:
        if not x.is_self:
            pair_d[(x.k, x.name)] = min(pair_d.get((x.k, x.name), math.inf), x.d)
    lim = params.d_safe + params.plane_keep
    return [c for c in cache if (k - c.step) * dt <= params.cache_s and pair_d.get((c.k, c.name), math.inf) < lim]


def joint_step(q, F, v_ref, prox, dt, p: CBFParams, planes=()):
    """Một chu kỳ CBF-QP bám tham chiếu trong KHÔNG GIAN KHỚP: min ½‖q̇ − v_ref‖² + λ/2‖q̇‖² với cùng ràng buộc CBF
    và giới hạn khớp như cbf_step. Nghiệm = hình chiếu của v_ref lên tập vận tốc an toàn (bộ lọc an toàn)."""
    H = (1.0 + p.lam) * np.eye(kin.N)
    f = -np.asarray(v_ref, float)
    Ab, bb, hs = barrier_rows(q, F, prox, p, planes)
    lo, hi = velocity_bounds(q, dt, p)
    A = np.vstack([Ab, np.eye(kin.N), -np.eye(kin.N)])
    b = np.concatenate([bb, lo, -hi])
    qd, lam, it, act = solve_qp(H, f, A, b)
    n_cbf = len(bb)
    return qd, {"n_cbf": n_cbf, "n_cbf_active": sum(1 for i in act if i < n_cbf),
                "h_min": float(hs.min()) if len(hs) else None}


def _thin(Q, max_gap=math.radians(1.0)):
    """Bỏ bớt điểm sao cho hai điểm giữ lại liên tiếp lệch nhau ≤ max_gap ở mọi khớp (giữ hình học đường)."""
    keep = [0]
    for i in range(1, len(Q) - 1):
        if np.max(np.abs(Q[i + 1] - Q[keep[-1]])) > max_gap:
            keep.append(i)
    keep.append(len(Q) - 1)
    return Q[keep]


def follow_path(path, dist_fn, params: CBFParams | None = None, *, dt=0.02, v_path=0.4, k_q=4.0,
                e_lag=math.radians(3.0), e_max=math.radians(20.0), sigma_min=0.25, tol=1e-3, settle_s=2.0,
                stuck_s=1.5, secondary: kin.NullWeights | None = None, sec_gain=0.05, sec_cap=0.2):
    """Bám một ĐƯỜNG trong không gian khớp (danh sách điểm q, vd. đường OMPL, hoặc chỉ [q_đầu, q_đích] = đường thẳng
    khớp) bằng CBF-QP, mô phỏng vòng kín trên mô hình với chu kỳ dt.

    Tham chiếu theo độ dài cung s của đường (chuẩn Euclid trong ℝ⁷). Tham số tiến ṡ = v_path·σ(‖e‖), e = q_ref(s) − q:
    σ = 1 khi ‖e‖ ≤ e_lag, giảm tuyến tính về sigma_min khi ‖e‖ → e_max, và = 0 khi ‖e‖ > e_max. Khi ràng buộc an toàn
    giữ robot lại (đường gốc đi sát vật cản hơn d_s), tham chiếu vẫn tiến chậm vượt qua chỗ đó để kéo robot trượt dọc
    biên an toàn rồi nhập lại đường; nhưng không chạy trước quá e_max (tránh cắt góc xa đường gốc). Vận tốc tham
    chiếu v_ref = t(s)·ṡ + k_q·e, có tăng/giảm tốc êm ở hai đầu. Bị chặn thật (vd. tường chắn ngang): (L − s) + ‖e‖
    không giảm trong stuck_s giây -> dừng và báo lý do.
    Trả về kin.LineResult: ok khi tới đúng điểm cuối (sai lệch mọi khớp < tol rad); info gồm khoảng cách nhỏ nhất,
    độ lệch lớn nhất khỏi đường gốc, tỉ lệ đường đã đi.
    secondary (12/12/2026): mục tiêu phụ kin.null_gradient (tránh giới hạn khớp, điểm kỳ dị, các khâu sát nhau) cộng
    vào vận tốc tham chiếu: v_ref += sat(sec_gain·∇H, sec_cap rad/s). Bằng 0 trong vùng làm việc bình thường (các thế
    chỉ bật trong vùng đệm), nên đường chỉ lệch khỏi đường gốc khi tới gần giới hạn / điểm kỳ dị; k_q·e kéo về lại."""
    params = params or CBFParams()
    P = np.asarray(path, float)
    q = np.clip(np.asarray(P[0], float), kin.Q_MIN, kin.Q_MAX)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-9])
    P, seg = P[keep], seg[seg > 1e-9]
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    Ltot = float(cum[-1])
    q_end = P[-1]

    def ref(sv):
        i = int(np.clip(np.searchsorted(cum, sv, side="right") - 1, 0, max(len(seg) - 1, 0)))
        if len(seg) == 0:
            return q_end.copy(), np.zeros(kin.N)
        u = (sv - cum[i]) / seg[i]
        t = (P[i + 1] - P[i]) / seg[i]
        return P[i] + min(max(u, 0.0), 1.0) * (P[i + 1] - P[i]), t

    ramp = 0.3                                              # s: tăng tốc êm ở đầu và giảm tốc ở cuối đường
    sv, qs, cache = 0.0, [q.copy()], []
    d_min, d_pair, arm_min, arm_pair, h_min, dev_max = math.inf, "", math.inf, "", math.inf, 0.0
    best, best_k, last_active, ok, reason = math.inf, 0, 0, False, ""
    sec_max = 0.0
    n_max = int((Ltot / max(v_path, 1e-6) + 2 * ramp) / dt * 3) + int(settle_s / dt) + 50
    for k in range(n_max):
        F = kin.fk_frames(q)
        prox = dist_fn(q) if dist_fn is not None else []
        for x in prox:
            if x.d < d_min:
                d_min, d_pair = x.d, x.name
            if x.d < params.d_act and (x.k > 0 or (x.is_self and x.k2 > 0)):
                h_min = min(h_min, x.d - params.ds(x.name))
        mo = kin.min_obstacle(prox)
        if mo is not None and mo.d < arm_min:
            arm_min, arm_pair = mo.d, mo.name
        q_r, t = ref(sv)
        e = q_r - q
        dev_max = max(dev_max, float(np.max(np.abs(e))))
        err_end = float(np.max(np.abs(q_end - q)))
        if sv >= Ltot - 1e-9 and err_end < tol:
            ok = True
            break
        en = float(np.linalg.norm(e))
        rem = (Ltot - sv) + en                              # còn phải đi (dọc đường) + đang lệch khỏi đường
        if rem < best - 1e-4:
            best, best_k = rem, k
        elif (k - best_k) * dt > stuck_s:
            reason = _stuck_reason(q, last_active)
            break
        if en <= e_lag:
            sigma = 1.0
        elif en <= e_max:
            sigma = 1.0 - (1.0 - sigma_min) * (en - e_lag) / (e_max - e_lag)
        else:
            sigma = 0.0
        v_nom = v_path * min(1.0, (k * dt + dt) / ramp, math.sqrt(max(Ltot - sv, 0.0) / (v_path * ramp)))
        sd = v_nom * sigma if sv < Ltot else 0.0
        sv = min(Ltot, sv + sd * dt)
        cache = update_planes(cache, prox, F, k, dt, params)
        v_ref = t * sd + k_q * e
        if secondary is not None and sv < Ltot:
            g = sec_gain * kin.null_gradient(q, F, secondary, [x for x in prox if x.is_self])
            gn = float(np.linalg.norm(g))
            if gn > sec_cap:
                g *= sec_cap / gn
            v_ref = v_ref + g
            sec_max = max(sec_max, min(gn, sec_cap))
        qd, info = joint_step(q, F, v_ref, prox, dt, params, cache)
        last_active = info["n_cbf_active"]
        q = np.clip(q + dt * qd, kin.Q_MIN, kin.Q_MAX)
        qs.append(q.copy())
    else:
        reason = _stuck_reason(q, last_active)
    near = sorted((x for x in (dist_fn(q) if dist_fn is not None else []) if x.d < params.d_safe + 0.005),
                  key=lambda x: x.d)
    Q = _thin(np.asarray(qs))
    mm = np.array([kin.joint_margins_deg(x) for x in Q])
    frac = 1.0 if ok else max(0.0, 1.0 - float(np.linalg.norm(q_end - q)) / max(float(np.linalg.norm(q_end - P[0])),
                                                                               1e-9))
    r = kin.LineResult(ok, [x for x in Q], frac, reason,
                       max_jump=float(np.max(np.abs(np.diff(Q, axis=0)))) if len(Q) > 1 else 0.0,
                       min_margin_deg=float(mm.min()), min_j7_margin_deg=float(mm[:, 6].min()),
                       min_clear=None if arm_min == math.inf else arm_min, min_clear_pair=arm_pair,
                       final_err=(float(np.linalg.norm(kin.fk(q)[:3, 3] - kin.fk(q_end)[:3, 3])) * 1000,
                                  math.degrees(float(np.max(np.abs(q_end - q))))))
    r.info.update({"method": "cbf-path", "steps": len(qs) - 1, "n": len(Q) - 1, "d_safe": params.d_safe,
                   "d_min": None if d_min == math.inf else d_min, "d_min_pair": d_pair,
                   "h_min": None if h_min == math.inf else h_min, "dev_max_deg": math.degrees(dev_max),
                   "path_len_rad": Ltot, "progress": sv / Ltot if Ltot > 0 else 1.0,
                   "near_at_end": [(x.name, round(x.d * 1000, 1)) for x in near[:3]],
                   "err_end_deg": math.degrees(float(np.max(np.abs(q_end - q)))),
                   "sec_max": sec_max})
    return r


def path_clearance(path, dist_fn, max_step=math.radians(1.0)):
    """Khoảng cách nhỏ nhất (thân tay–vật cản, mọi cặp) dọc một đường khớp, lấy mẫu dày ≤ max_step mỗi khớp.
    Trả về (d_min_mọi_cặp, cặp, d_min_thân_tay–vật_cản, cặp) theo m; None nếu không cặp nào trong tầm dist_fn."""
    P = np.asarray(path, float)
    pts = [P[0]]
    for a, b in zip(P[:-1], P[1:]):
        n = max(1, int(math.ceil(np.max(np.abs(b - a)) / max_step)))
        pts += [a + (b - a) * (i / n) for i in range(1, n + 1)]
    d_all, p_all, d_arm, p_arm = math.inf, "", math.inf, ""
    for qq in pts:
        prox = dist_fn(qq)
        for x in prox:
            if x.d < d_all:
                d_all, p_all = x.d, x.name
        mo = kin.min_obstacle(prox)
        if mo is not None and mo.d < d_arm:
            d_arm, p_arm = mo.d, mo.name
    return (None if d_all == math.inf else d_all, p_all, None if d_arm == math.inf else d_arm, p_arm)


NEAR_GOAL = 6e-3     # m (kể cả 0.1 m x góc rad): gần đích hơn mức này mà hết giờ thì thử đi nốt không có mục tiêu phụ


def min_jerk(tau):
    """s(τ) = 10τ³ − 15τ⁴ + 6τ⁵ và ds/dτ, τ ∈ [0, 1]."""
    tau = min(max(tau, 0.0), 1.0)
    return 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5, 30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4


def track_line(q0, T_goal, dist_fn, method="cbf", params=None, *, v_lin=0.03, w_ang=0.3, dt=0.02,
               settle_s=2.0, tol_p=2e-4, tol_o=0.1 * kin.DEG, secondary: kin.NullWeights | None = None,
               max_points=80, stuck_s=1.5, accept_p=5e-4, accept_o=0.5 * kin.DEG, lock=(), one_way=None, give_up=None):
    """Đi thẳng từ fk(q0) tới T_goal bằng luật vận tốc khớp `method` ("cbf" | "paper"), mô phỏng vòng kín trên mô hình
    động học với chu kỳ dt (cùng chu kỳ phát quỹ đạo của MCU). Tham chiếu: nội suy vị trí thẳng, hướng theo trục quay,
    luật thời gian min-jerk, vận tốc đỉnh v_lin (m/s) / w_ang (rad/s). Trả về kin.LineResult; info gồm h_min (CBF),
    d_min, sai số bám lớn nhất, thời gian giải mỗi chu kỳ.
    Tới đích: sai số < tol_p / tol_o (0.2 mm / 0.1°) thì dừng ngay. Nếu sai số thôi giảm (stuck_s) hoặc hết thời gian
    mà vẫn < accept_p / accept_o (0.5 mm / 0.5°; 0.3° tới 10/12/2026: khi ràng buộc CBF đang hoạt động, mục tiêu phụ null-space kéo sai số hướng xác lập lên ~0.32°) thì cũng coi là tới đích (thêm 09/12/2026): số hạng điều chuẩn của QP
    và thế null-space để lại sai số xác lập hướng ≈ 0.10°, đúng bằng ngưỡng cũ, nên tư thế tool thẳng đứng bị loại oan
    ("không hội tụ") và tầng chọn tư thế chuyển sang tư thế nghiêng 15° (lỗi S09). 0.3° ở đầu tool 138 mm ≈ 0.7 mm,
    nhỏ hơn độ lặp lại của servo J7 (±10 µs).
    lock (chỉ với "cbf"): các khớp giữ nguyên góc suốt đoạn, vd. (0,) = khoá J1 để độ rơ hộp số không đổi phía.
    one_way (chỉ với "cbf"): {khớp: ±1}, khớp chỉ quay một chiều.
    give_up (m): tụt sau tham chiếu quá mức này thì thôi ngay (thử lock / one_way: khớp bị khoá không theo được đường thì đi hết cũng hỏng)."""
    if params is None:
        params = CBFParams() if method == "cbf" else PaperParams()
    q = np.clip(np.asarray(q0, float), kin.Q_MIN, kin.Q_MAX)
    T0 = kin.fk(q)
    dp = T_goal[:3, 3] - T0[:3, 3]
    rv = kin.rot_log(T_goal[:3, :3] @ T0[:3, :3].T)
    L, th = float(np.linalg.norm(dp)), float(np.linalg.norm(rv))
    Tdur = max(1.875 * L / v_lin, 1.875 * th / w_ang, 0.5)
    n_ref = int(math.ceil(Tdur / dt))
    n_max = n_ref + int(settle_s / dt)
    d_safe = params.d_safe if method == "cbf" else 0.0
    qs, d_min, d_pair, h_min, n_viol, ep_max, eo_max = [q.copy()], math.inf, "", math.inf, 0, 0.0, 0.0
    arm_min, arm_pair = math.inf, ""
    t_solve, n_act_max = [], 0
    mman, best_e, best_k, last_active = math.inf, math.inf, 0, 0
    cache = []          # mặt phẳng tách đã gặp: (bước, khâu k, điểm trong hệ {k}, p_O, n, tên cặp)
    reason, ok = "", False
    k = -1
    while k + 1 < n_max:
        k += 1
        tau = min(k * dt / Tdur, 1.0)
        s, ds = min_jerk(tau)
        sd = ds / Tdur if k * dt < Tdur else 0.0
        Td = np.eye(4)
        Td[:3, 3] = T0[:3, 3] + s * dp
        Td[:3, :3] = kin.rot_exp(s * rv) @ T0[:3, :3]
        xd_dot = np.concatenate([sd * dp, sd * rv])
        F = kin.fk_frames(q)
        e = kin.pose_error(Td, F[-1])
        if k * dt <= Tdur:
            ep_max, eo_max = max(ep_max, float(np.linalg.norm(e[:3]))), max(eo_max, float(np.linalg.norm(e[3:])))
        if give_up is not None and np.linalg.norm(e[:3]) > give_up:
            reason = "không theo được đường thẳng"
            break
        prox = dist_fn(q) if dist_fn is not None else []
        for x in prox:                                      # số liệu khoảng cách dọc đường (mọi cặp, kể cả tự va chạm)
            if x.d < d_min:
                d_min, d_pair = x.d, x.name
            if method == "cbf" and x.d < params.d_act:
                h_min = min(h_min, x.d - d_safe)
        mo = kin.min_obstacle(prox)
        if mo is not None and mo.d < arm_min:
            arm_min, arm_pair = mo.d, mo.name
        if any(x.d < d_safe - 5e-4 for x in prox) and method == "cbf":
            n_viol += 1
        eg = kin.pose_error(T_goal, F[-1])
        eg_n = float(np.linalg.norm(eg[:3]) + 0.1 * np.linalg.norm(eg[3:]))
        if (secondary is not None and eg_n < NEAR_GOAL
                and (k == n_max - 1 or (k * dt > Tdur and (k - best_k) * dt > stuck_s))
                and (np.linalg.norm(eg[:3]) >= accept_p or np.linalg.norm(eg[3:]) >= accept_o)):
            # Sắp bị loại dù chỉ còn cách đích ~1 mm: gần tư thế duỗi, σ_min² của J nhỏ ngang μ nên số hạng μ‖q̇ − q̇_phụ‖²
            # làm sai số cuối tắt rất chậm. Bỏ mục tiêu phụ và cho thêm settle_s để đi nốt. Đường đang đạt thì không vào đây.
            secondary, best_e, best_k = None, eg_n, k
            n_max = k + 1 + int(settle_s / dt)
        if k * dt >= Tdur and np.linalg.norm(eg[:3]) < tol_p and np.linalg.norm(eg[3:]) < tol_o:
            ok = True
            break
        if eg_n < best_e - 1e-5:
            best_e, best_k = eg_n, k
        elif k * dt > Tdur and (k - best_k) * dt > stuck_s:
            if np.linalg.norm(eg[:3]) < accept_p and np.linalg.norm(eg[3:]) < accept_o:
                ok = True                                   # sai số xác lập nhỏ hơn ngưỡng chấp nhận
            else:
                reason = _stuck_reason(q, last_active)
            break
        t0 = time.perf_counter()
        if method == "cbf":
            cache = update_planes(cache, prox, F, k, dt, params)
            qd_sec = None
            if secondary is not None:
                w = kin.NullWeights(**{**secondary.__dict__, "obstacle": 0.0, "self_coll": 0.0})
                qd_sec = kin.null_gradient(q, F, w, ())
            qd, info = cbf_step(q, F, e, xd_dot, prox, dt, params, qd_sec, cache, lock, one_way)
            n_act_max = max(n_act_max, info["n_cbf_active"])
            last_active = info["n_cbf_active"]
        else:
            qd, info = paper_step(q, F, e, xd_dot, prox, params)
        t_solve.append(time.perf_counter() - t0)
        if method == "paper":                               # đổi biến khớp θ = g(q_v): giữ θ trong giới hạn
            qv = _g_inv(q, params.lam_g)
            sg = _sig(params.lam_g * qv)
            jg_max = (kin.Q_MAX - kin.Q_MIN) * params.lam_g / 4.0
            s_g = 4.0 * sg * (1.0 - sg)                     # J_g/J_g,max ∈ (0, 1]: = 1 giữa dải, → 0 sát giới hạn
            # luật thiết kế trong biến ảo: q̇_v = J_g θ̇_d / J_g,max  ⇒  θ̇ = s_g² θ̇_d (chậm dần êm khi tới giới hạn,
            # không chia cho J_g → không nhảy khi J_g → 0)
            qv = np.clip(qv + dt * s_g * qd / jg_max, -_QV_MAX / params.lam_g, _QV_MAX / params.lam_g)
            q = _g(qv, params.lam_g)
        else:
            q = np.clip(q + dt * qd, kin.Q_MIN, kin.Q_MAX)
        qs.append(q.copy())
        mman = min(mman, kin.manipulability(kin.jacobian(F)))
    else:
        eg = kin.pose_error(T_goal, kin.fk(q))
        if np.linalg.norm(eg[:3]) < accept_p and np.linalg.norm(eg[3:]) < accept_o:
            ok = True
        else:
            reason = _stuck_reason(q, last_active)
    eg = kin.pose_error(T_goal, kin.fk(q))
    if not ok and os.environ.get("CBF_DEBUG"):
        pr = dist_fn(q) if dist_fn is not None else []
        near = min(pr, key=lambda x: x.d) if pr else None
        reason += (f" [e_p {np.linalg.norm(eg[:3]) * 1e3:.2f} mm, e_o {math.degrees(np.linalg.norm(eg[3:])):.2f}°, "
                   f"mặt phẳng nhớ {len(cache)}, hàng CBF hoạt động {last_active}, "
                   + (f"gần nhất {near.d * 1e3:.1f} mm ({near.name})]" if near else "không cặp gần]"))
    frac = 1.0 if ok else max(0.0, 1.0 - float(np.linalg.norm(eg[:3])) / max(L, 1e-9)) if L > 1e-6 else 0.0
    # thưa bớt điểm (đường giữ nguyên hình học; MCU tự nội suy theo thời gian)
    Q = np.asarray(qs)
    if len(Q) > max_points:
        idx = np.unique(np.linspace(0, len(Q) - 1, max_points).round().astype(int))
        Q = Q[idx]
    mm = np.array([kin.joint_margins_deg(x) for x in Q])
    r = kin.LineResult(ok, [x for x in Q], frac, reason,
                       max_jump=float(np.max(np.abs(np.diff(Q, axis=0)))) if len(Q) > 1 else 0.0,
                       min_margin_deg=float(mm.min()), min_j7_margin_deg=float(mm[:, 6].min()),
                       min_clear=None if arm_min == math.inf else arm_min, min_clear_pair=arm_pair,
                       min_manip=0.0 if mman == math.inf else mman,
                       final_err=(float(np.linalg.norm(eg[:3])) * 1000, math.degrees(float(np.linalg.norm(eg[3:])))))
    r.info.update({"n": len(Q) - 1, "method": method, "steps": len(qs) - 1, "T_ref": Tdur,
                   "h_min": None if h_min == math.inf else h_min, "n_viol": n_viol, "d_safe": d_safe,
                   "d_min": None if d_min == math.inf else d_min, "d_min_pair": d_pair,
                   "e_track_max_mm": ep_max * 1000, "e_track_max_deg": math.degrees(eo_max),
                   "t_step_ms_mean": 1000 * float(np.mean(t_solve)) if t_solve else 0.0,
                   "t_step_ms_max": 1000 * float(np.max(t_solve)) if t_solve else 0.0,
                   "n_active_max": n_act_max})
    return r


# ---------------------------------------------------------------- đường thẳng êm: khớp không quay đi rồi quay lại
QUIET_JOINTS = (0, 1, 2, 3, 4)      # J1..J5 ép một chiều; J6, J7 để tự do cho hướng của tool
QUIET_TOL_DEG = 0.05


def back_deg(qs):
    """Độ "quay đi rồi quay lại" của từng khớp (độ): tổng quãng đã quay − |cuối − đầu|. 0 = khớp chỉ quay một chiều.
    Mỗi lần đổi chiều, khớp đi qua khe hở của hộp số (sau encoder nên không đo được) và đầu công cụ giật nhẹ."""
    q = np.degrees(np.asarray(qs, float))
    if len(q) < 2:
        return np.zeros(kin.N)
    return np.maximum(np.abs(np.diff(q, axis=0)).sum(axis=0) - np.abs(q[-1] - q[0]), 0.0)


def _line_rank(r, params):
    """Nhỏ hơn = tốt hơn: (không tới đích, sát giới hạn / kỳ dị / vật cản, thiếu khoảng cách tới giới hạn khớp)."""
    close = r.min_clear is not None and r.min_clear < params.d_safe - 1e-4
    bad = r.min_margin_deg < kin.M_HARD_DEG or r.min_manip < kin.MANIP_MIN_REL * kin.W_HOME or close
    return (not r.ok, bad, max(0.0, kin.M_GOOD_DEG - r.min_margin_deg))


def quiet_line(q0, T_goal, dist_fn, params, *, secondary=None, lock=(), one_way=None, **kw):
    """Đường thẳng CBF-QP ít đổi chiều khớp nhất. Ràng buộc va chạm và lock / one_way của nơi gọi giữ nguyên.
      1. Không null-space: chuyển động nhỏ nhất.
      2. Khớp J1..J5 nào còn quay đi quay lại: lập lại, ép mỗi khớp chỉ quay theo chiều của tổng quãng đi.
      3. Kết quả sát giới hạn khớp, kỳ dị hoặc vật cản: thử thêm null-space (secondary) và lấy đường tốt hơn.
    Vì sao: thế giữ dáng của null-space kéo khớp đi rồi trả về trong đoạn nâng / hạ (robot 26/12: tắt thì êm hơn)."""
    r = track_line(q0, T_goal, dist_fn, "cbf", params, lock=lock, one_way=one_way, **kw)
    back = back_deg(r.qs)
    if r.ok and back[list(QUIET_JOINTS)].max() > QUIET_TOL_DEG:
        net = np.asarray(r.qs[-1]) - np.asarray(r.qs[0])
        signs = {j: (1 if net[j] >= 0 else -1) for j in QUIET_JOINTS if j not in lock}
        r2 = track_line(q0, T_goal, dist_fn, "cbf", params, lock=lock, one_way={**signs, **(one_way or {})}, **kw)
        if back_deg(r2.qs)[:6].sum() < back[:6].sum() and _line_rank(r2, params) <= _line_rank(r, params):
            r = r2
    rank = _line_rank(r, params)
    if secondary is not None and rank > (False, False, 0.0):
        rn = track_line(q0, T_goal, dist_fn, "cbf", params, secondary=secondary, lock=lock, one_way=one_way, **kw)
        if _line_rank(rn, params) < rank or (not r.ok and not rn.ok and rn.fraction > r.fraction):
            r = rn
    r.info["back_deg"] = back_deg(r.qs)
    return r
