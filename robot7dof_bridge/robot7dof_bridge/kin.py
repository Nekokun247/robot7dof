"""Động học cánh tay 7 bậc tự viết (không phụ thuộc ROS): FK, Jacobian, IK theo điểm và IK vi phân theo đường.

Quy ước (giống tài liệu "Động học thuận" và "Động học nghịch" của dự án):
  - Bảng DH cải tiến (Craig): ⁱ⁻¹Tᵢ = RotX(αᵢ₋₁) · TransX(aᵢ₋₁) · RotZ(θᵢ) · TransZ(dᵢ).
  - q = góc người dùng (rad), = giá trị khớp joint1..joint7 trong URDF; offset θ4 + 90°, θ6 − 90° cộng bên trong.
  - Hệ {0} = base_link (đáy đế robot). Đơn vị trong module: mét, radian.

Ba thành phần IK (trong hệ thống: TRAC-IK của MoveIt tìm nghiệm điểm đích, các hàm dưới đây lo phần còn lại):
  ik_point()     : IK theo điểm — tìm MỘT nghiệm cho một tư thế đích. Bước lặp DLS, λ chỉnh theo
                   Levenberg–Marquardt (sai số giảm -> giảm λ, không giảm -> tăng λ và bỏ bước), giới hạn khớp
                   bằng tập hoạt động, khởi động lại ngẫu nhiên. Chỉ dùng làm mốc so sánh (ik_bench); hệ thống dùng TRAC-IK.
  self_motion()  : chuyển động tự thân — giữ nguyên tư thế tool, chỉ đi trong không gian null:
                   Δq = (I − J⁺J) ∇H(q), kèm vài bước DLS bù sai số trôi. Dùng để NẮN nghiệm điểm đích
                   (đẩy khớp khỏi giới hạn, khâu tay khỏi vật cản) mà không đổi vị trí/hướng tool.
  follow_line()  : IK vi phân theo đường — đưa tool đi thẳng tới tư thế đích, mỗi điểm cách 2 mm:
                   Δq = J⁺_λ e  +  sat((I − J⁺J) ∇H(q)),  λ chỉnh theo khả năng thao tác w (Nakamura–Hanafusa).
  H(q) gồm: tránh giới hạn khớp (vùng đệm), [tuỳ chọn] tăng khả năng thao tác, giữ khâu tay xa vật cản,
            giữ các khâu xa nhau (tự va chạm), giữ dáng cánh tay gần tư thế tham chiếu.

Khoảng cách tới vật cản / giữa các khâu KHÔNG tính ở đây: nó đến từ một hàm dist_fn(q) -> [Proximity] do lớp gọi
cung cấp (trong hệ thống: dịch vụ C++ robot7dof_scene_tools, FCL trên mesh thật của MoveIt). Module này chỉ ghép
khoảng cách d, điểm gần nhất p và pháp tuyến n thành gradient ∂d/∂q = nᵀ J_p(p) — phần thuật toán của đồ án.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np

if __package__:                                      # luôn lấy file CÙNG THƯ MỤC, không lẫn với bản đã cài cũ hơn
    from . import robot_const as rc
else:
    import robot_const as rc

# ---------------------------------------------------------------- tham số robot
# alpha(i-1) [deg], a(i-1) [mm], d(i) [mm], offset θ [deg]
DH = np.array([[0, 0, 135, 0], [-90, 46, -98.5, 0], [90, 0, 200, 0], [-90, 0, 98.5, 90],
               [90, 0, 176, 0], [-90, 0, 0, -90], [-90, 50, 0, 0]], float)
D_TOOL = 0.1382                       # m: hệ {7} -> đầu ngón (tool_link)
Q_MIN = np.radians(rc.QMIN_DEG)        # = bảng khớp của firmware
Q_MAX = np.radians(rc.QMAX_DEG)
N = 7
_CA, _SA = np.cos(np.radians(DH[:, 0])), np.sin(np.radians(DH[:, 0]))
_A, _D, _OFF = DH[:, 1] / 1000.0, DH[:, 2] / 1000.0, np.radians(DH[:, 3])
_MID, _RNG = (Q_MIN + Q_MAX) / 2, Q_MAX - Q_MIN
DEG = math.pi / 180.0

def _link(i, th):
    ct, st = math.cos(th), math.sin(th)
    ca, sa, a, d = _CA[i], _SA[i], _A[i], _D[i]
    return np.array([[ct, -st, 0, a],
                     [st * ca, ct * ca, -sa, -sa * d],
                     [st * sa, ct * sa, ca, ca * d],
                     [0, 0, 0, 1.0]])


_TT = np.eye(4)
_TT[2, 3] = D_TOOL
_I4 = np.eye(4)


def _links(q):
    """7 ma trận ⁱ⁻¹Tᵢ (7×4×4) dựng một lần bằng numpy (nhanh hơn dựng từng ma trận bằng danh sách)."""
    th = np.asarray(q, float)[:N] + _OFF
    ct, st = np.cos(th), np.sin(th)
    L = np.zeros((N, 4, 4))
    L[:, 0, 0], L[:, 0, 1], L[:, 0, 3] = ct, -st, _A
    L[:, 1, 0], L[:, 1, 1], L[:, 1, 2], L[:, 1, 3] = st * _CA, ct * _CA, -_SA, -_SA * _D
    L[:, 2, 0], L[:, 2, 1], L[:, 2, 2], L[:, 2, 3] = st * _SA, ct * _SA, _CA, _CA * _D
    L[:, 3, 3] = 1.0
    return L


def fk_frames(q):
    """[⁰T₀, ⁰T₁, …, ⁰T₇, ⁰T_tool] (9 ma trận 4×4, mét)."""
    L = _links(q)
    F = [_I4]
    T = L[0]
    F.append(T)
    for i in range(1, N):
        T = T @ L[i]
        F.append(T)
    F.append(T @ _TT)
    return F


def fk(q):
    return fk_frames(q)[-1]


def _cross_rows(a, b):
    """a × b theo từng hàng (k×3) — np.cross chậm vì đổi trục."""
    return np.stack([a[:, 1] * b[:, 2] - a[:, 2] * b[:, 1],
                     a[:, 2] * b[:, 0] - a[:, 0] * b[:, 2],
                     a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]], axis=1)


def jacobian(F, upto=N, point=None):
    """Jacobian hình học 6×7 của điểm `point` (mặc định đầu tool) gắn trên khâu `upto`:
    cột i = [zᵢ × (p − oᵢ); zᵢ] với i ≤ upto, các cột sau = 0 (DH cải tiến: khớp i quay quanh zᵢ của hệ {i})."""
    p = F[-1][:3, 3] if point is None else point
    J = np.zeros((6, N))
    if upto > 0:
        A = np.asarray(F[1:upto + 1])                     # (upto, 4, 4): hệ {1}..{upto}
        z, o = A[:, :3, 2], A[:, :3, 3]
        J[:3, :upto] = _cross_rows(z, p - o).T
        J[3:, :upto] = z.T
    return J


def grad_log_manip(F, J=None):
    """∇_q log w(q), w = √det(J Jᵀ), GIẢI TÍCH (trước 12/12/2026: sai phân 7 lần FK + Jacobian).
    ∂log w/∂qᵢ = tr(J⁺ ∂J/∂qᵢ), J⁺ = Jᵀ(JJᵀ)⁻¹. Với khớp quay, cột k = [J_vk; z_k]:
      i ≤ k: ∂z_k/∂qᵢ = zᵢ × z_k,  ∂J_vk/∂qᵢ = zᵢ × J_vk   (khớp i xoay cứng cả z_k, o_k và điểm tool)
      i > k: ∂z_k/∂qᵢ = 0,          ∂J_vk/∂qᵢ = z_k × J_vi   (chỉ điểm tool di chuyển)."""
    if J is None:
        J = jacobian(F)
    M = J @ J.T
    try:
        P = np.linalg.solve(M, J)                          # (JJᵀ)⁻¹ J  (6×7);  tr(J⁺ dJ) = Σ P ∘ dJ
    except np.linalg.LinAlgError:
        return np.zeros(N)
    z = np.asarray(F[1:N + 1])[:, :3, 2]                   # (7, 3)
    Jv = J[:3].T                                           # (7, 3)
    zi, zk = z[:, None, :], z[None, :, :]                  # chỉ số [i, k]
    up = (np.arange(N)[None, :] >= np.arange(N)[:, None])[:, :, None]       # k ≥ i
    dv = np.where(up, np.cross(zi, Jv[None, :, :]), np.cross(zk, Jv[:, None, :]))   # ∂J_vk/∂qᵢ  (7, 7, 3)
    dw = np.where(up, np.cross(zi, zk), 0.0)                                       # ∂z_k/∂qᵢ   (7, 7, 3)
    g = np.einsum("kx,ikx->i", P[:3].T, dv) + np.einsum("kx,ikx->i", P[3:].T, dw)
    return g


def rot_log(R):
    """Véc-tơ quay (trục × góc) của ma trận quay R."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-7:
        return v / 2
    if math.pi - th < 1e-4:                                    # gần 180°: lấy trục từ (R + I)/2
        B = (R + np.eye(3)) / 2
        k = int(np.argmax(np.diag(B)))
        ax = B[:, k] / math.sqrt(max(B[k, k], 1e-12))
        if ax @ v < 0 and np.linalg.norm(v) > 1e-9:
            ax = -ax
        return ax * th
    return v * th / (2 * math.sin(th))


def rot_exp(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def pose_error(Td, T):
    """e = [p_d − p ; log(R_d Rᵀ)] (m, rad), biểu diễn trong hệ {0}."""
    return np.concatenate([Td[:3, 3] - T[:3, 3], rot_log(Td[:3, :3] @ T[:3, :3].T)])


def manipulability(J):
    return math.sqrt(max(np.linalg.det(J @ J.T), 0.0))


W_HOME = manipulability(jacobian(fk_frames(np.zeros(N))))   # w tại home (q = 0), dùng làm mốc chuẩn hoá


def manip_rel(q):
    """Khả năng thao tác w(q) = √det(J Jᵀ) chia cho w ở home (q = 0). 1 = như home, 0 = điểm kỳ dị."""
    return manipulability(jacobian(fk_frames(np.asarray(q, float)))) / W_HOME


def joint_margin(q):
    """Khoảng cách chuẩn hoá nhỏ nhất tới giới hạn khớp (0 = chạm giới hạn, 0.5 = giữa hành trình)."""
    return float(np.min(np.minimum(q - Q_MIN, Q_MAX - q) / _RNG))


def joint_margins_deg(q):
    return np.degrees(np.minimum(q - Q_MIN, Q_MAX - q))


# ---------------------------------------------------------------- khoảng cách (từ bên ngoài)
@dataclass
class Proximity:
    """Một cặp vật thể gần nhau, hệ {0} (base_link). Phía "thân" luôn thuộc robot.
    k: số khớp làm thân chuyển động (cột Jacobian i ≠ 0 khi i < k); k2 = −1 nếu phía kia là vật cản cố định,
    ngược lại là k của khâu robot còn lại (cặp tự va chạm). n: pháp tuyến đơn vị từ phía kia sang thân,
    tức hướng làm d tăng khi thân di chuyển."""
    d: float
    k: int
    p: np.ndarray
    n: np.ndarray
    k2: int = -1
    p2: Optional[np.ndarray] = None
    body: str = ""
    other: str = ""

    @property
    def is_self(self):
        return self.k2 >= 0

    @property
    def name(self):
        return f"{self.body}–{self.other}"


DistFn = Callable[[np.ndarray], list]          # q (rad) -> [Proximity] trong vùng ảnh hưởng

# Đổi dáng cánh tay: trọng số từng khớp khi so hai bộ góc. J1 (xoay đế) và J7 (xoay cổ tay) đổi "dáng" ít nhất.
W_SHAPE = np.array([0.3, 1.0, 1.0, 1.0, 0.7, 0.7, 0.3])
# Thân không tính vào chỉ số "khâu tay cách vật cản" (ngón kẹp / tool / vật đang cầm sát vật là bình thường)
GRIPPER_BODIES = ("tool_link", "left_link", "right_link")


def shape_change(q, q_from):
    """Mức đổi dáng cánh tay giữa hai bộ góc: Σ W_SHAPEᵢ |qᵢ − q_fromᵢ| (rad)."""
    return float(W_SHAPE @ np.abs(np.asarray(q, float) - np.asarray(q_from, float)))


def min_obstacle(prox):
    """Cặp thân cánh tay – vật cản gần nhất (bỏ gripper / vật đang cầm), hoặc None."""
    c = [x for x in prox if not x.is_self and x.k >= 1 and x.body not in GRIPPER_BODIES and x.body.startswith("link")]
    return min(c, key=lambda x: x.d) if c else None


def min_self(prox):
    c = [x for x in prox if x.is_self]
    return min(c, key=lambda x: x.d) if c else None


@dataclass
class NullWeights:
    joint_limit: float = 10.0         # tránh giới hạn khớp, dạng vùng đệm: H = −Σ wᵢ[max(0, ρ − mᵢ⁻)² + max(0, ρ − mᵢ⁺)²]
    rho: float = 0.15                 # bề rộng vùng đệm (phần hành trình khớp tính từ mỗi giới hạn)
    j7_extra: float = 2.0             # nhân thêm cho J7 (servo, hay chạm ±125°)
    manip: float = 0.0                # tránh điểm kỳ dị: H_m = −β_m/(2c²)·max(0, c − w/w_home)², c = manip_on
    manip_on: float = 0.5             # chỉ tác động khi khả năng thao tác < c·w_home (move_pose bật β_m = MANIP_GAIN)
    obstacle: float = 6.0             # đẩy khâu xa vật cản trong vùng ảnh hưởng d_infl
    d_infl: float = 0.06              # m
    self_coll: float = 6.0            # đẩy các cặp khâu (cặp self_pairs của scene_tools) xa nhau trong vùng d_self
    d_self: float = 0.04              # m
    posture: float = 1.0              # hút nhẹ về dáng tham chiếu q_ref (chỉ khi q_ref khác None)
    q_ref: np.ndarray | None = None   # thường = tư thế hiện tại: giữ nguyên "dáng" cánh tay, không gập ngược
    cap: float = 0.03                 # rad: chuẩn lớn nhất của bước null-space mỗi điểm (2 mm đường đi)


def null_gradient(q, F, w: NullWeights, prox=()):
    """∇H(q). prox: các cặp gần nhau tại q (dist_fn(q)), đã lọc trong vùng ảnh hưởng."""
    g = np.zeros(N)
    if w.joint_limit:
        # chỉ tác động lên khớp đã vào vùng đệm sát giới hạn (mᵢ⁻, mᵢ⁺: khoảng cách chuẩn hoá tới giới hạn dưới / trên).
        # Dạng Liégeois −Σ((qᵢ − q_giữa)/Δqᵢ)² kéo MỌI khớp về giữa nên có lúc đẩy một khớp đang sát giới hạn
        # (vd. J7 = 125°) đi tiếp ra ngoài để đổi lấy khớp khác về giữa; dạng vùng đệm tránh việc đánh đổi đó.
        wi = np.ones(N)
        wi[6] *= w.j7_extra
        m_lo, m_hi = (q - Q_MIN) / _RNG, (Q_MAX - q) / _RNG
        g += w.joint_limit * wi * 2.0 * (np.maximum(0.0, w.rho - m_lo) - np.maximum(0.0, w.rho - m_hi)) / _RNG
    w_rel = manipulability(jacobian(F)) / W_HOME if w.manip else 1.0
    if w.manip and w_rel < w.manip_on:
        # tránh điểm kỳ dị: H_m = −β_m/(2c²)·max(0, c − w_rel)², ∇H_m = β_m/c²·(c − w_rel)·w_rel·∇log w.
        # Bằng 0 khi w_rel ≥ c, nên trong vùng làm việc bình thường hành vi không đổi
        gm = grad_log_manip(F)
        g += w.manip / w.manip_on ** 2 * (w.manip_on - w_rel) * w_rel * gm
    for x in prox:
        if x.is_self:
            # H_s = −β_s/(2 d_s) Σ max(0, d_s − d)²,  ∂d/∂q = nᵀ (J_A(p_A) − J_B(p_B))  (cả hai khâu cùng chuyển động)
            if w.self_coll and x.d < w.d_self:
                Jd = jacobian(F, upto=x.k, point=x.p)[:3] - jacobian(F, upto=x.k2, point=x.p2)[:3]
                g += w.self_coll * (w.d_self - x.d) / w.d_self * (x.n @ Jd)
        elif w.obstacle and x.d < w.d_infl:
            # H_o = −β/(2 d₀) Σ max(0, d₀ − d)²,  ∂d/∂q = nᵀ J_p(p)  (Maciejewski–Klein)
            g += w.obstacle * (w.d_infl - x.d) / w.d_infl * (x.n @ jacobian(F, upto=x.k, point=x.p)[:3])
    if w.posture and w.q_ref is not None:
        # H_p = −½ β_p Σ W_SHAPEᵢ ((qᵢ − q_refᵢ)/Δqᵢ)², hệ số nhân thêm σ = posture_gain(prox) ∈ [0, 1]
        g -= w.posture * posture_gain(w, prox) * W_SHAPE * (q - np.asarray(w.q_ref, float)) / _RNG ** 2
    return g


def posture_gain(w: NullWeights, prox=()):
    """σ = min(1, min_j d_j / d_vùng): giữ dáng là mục tiêu ưu tiên thấp nhất, giảm dần về 0 khi một cặp tiến vào
    vùng ảnh hưởng (vật cản: d_infl, tự va chạm: d_self). Thế phạt khoảng cách max(0, d₀ − d)² bị chặn tại d = 0 (mesh
    thật không cho d âm), nên nếu giữ nguyên β_p thì số hạng dáng có thể đổi vài mm khe hở lấy dáng đẹp.
    σ là hệ số lịch (gain scheduling), không đạo hàm theo q."""
    s = 1.0
    for x in prox:
        zone = w.d_self if x.is_self else w.d_infl
        if (w.self_coll if x.is_self else w.obstacle) and zone > 0:
            s = min(s, max(0.0, x.d) / zone)
    return s


def needs_distance(w: NullWeights):
    return bool(w.obstacle or w.self_coll)


def influence(w: NullWeights):
    """Bán kính vùng ảnh hưởng cần hỏi dist_fn (m)."""
    return max(w.d_infl if w.obstacle else 0.0, w.d_self if w.self_coll else 0.0)


NULL_OFF = dict(joint_limit=0.0, obstacle=0.0, manip=0.0, self_coll=0.0, posture=0.0)


# ---------------------------------------------------------------- chấm điểm một nghiệm (chọn nhánh)
M_GOOD_DEG = 15.0          # khớp cách giới hạn từ mức này trở lên: không bị trừ điểm
M_HARD_DEG = 8.0           # dưới mức này: xếp sau mọi nghiệm khác
A_MARGIN, A_SHAPE, A_SELF, A_OBST = 1.0, 0.5, 1.0, 1.0
MANIP_GAIN = 4.0           # β_m mặc định của move_pose (IK vi phân tự viết và mục tiêu phụ của CBF-QP)
MANIP_MIN_REL = 0.30       # w/w_home dưới mức này (trên đường đi thẳng hoặc tại nghiệm): xếp sau, coi là sát điểm kỳ dị
MANIP_GOOD_REL = 0.50      # từ mức này trở lên: không bị trừ điểm
A_MANIP = 1.0
A_GRASP, GRASP_REF_DEG = 1.0, 45.0   # chất lượng kẹp: phạt A_g·min(1, Δψ/45°), Δψ = góc lệch mặt kẹp (grasp_misalignment_deg)


def solution_score(q, q_cur, prox=()):
    """Khóa xếp hạng (bậc, điểm phạt, chi tiết) — càng nhỏ càng tốt.
    điểm phạt = A_m·max(0, 15° − m)/15° + A_s·đổi dáng/π + A_c·max(0, d_s − d_tự)/d_s + A_o·max(0, d₀ − d_vc)/d₀
    d_vc: thân cánh tay (link1…link7, không tính gripper) – vật cản gần nhất; d₀ = d_infl (60 mm), cùng vùng ảnh
    hưởng của null-space. Thành phần này thêm ngày 08/12/2026: trước đó nghiệm chỉ được chọn theo giới hạn khớp,
    đổi dáng và tự va chạm, nên ở cảnh sát tường thân tay cách vật cản kém nghiệm MoveIt chọn (9 mm so với 12 mm).
    + A_w·max(0, 0.5 − w_rel)/0.5  (w_rel = w/w_home: khả năng thao tác, tránh điểm kỳ dị; thêm ngày 10/12/2026)
    bậc 1 nếu khớp cách giới hạn < 8°, hai khâu đã chạm nhau hoặc w_rel < 0.3. prox: dist_fn(q) tại q."""
    m = float(joint_margins_deg(q).min())
    sp = min_self(prox)
    ds = sp.d if sp is not None else NullWeights.d_self
    so = min_obstacle(prox)
    do = so.d if so is not None else NullWeights.d_infl
    sh = shape_change(q, q_cur)
    wr = manip_rel(q)
    pen = (A_MARGIN * max(0.0, M_GOOD_DEG - m) / M_GOOD_DEG + A_SHAPE * sh / math.pi
           + A_MANIP * max(0.0, MANIP_GOOD_REL - wr) / MANIP_GOOD_REL
           + A_SELF * max(0.0, NullWeights.d_self - ds) / NullWeights.d_self
           + A_OBST * max(0.0, NullWeights.d_infl - do) / NullWeights.d_infl)
    tier = int(m < M_HARD_DEG or ds <= 0.0 or wr < MANIP_MIN_REL)
    return tier, pen, {"margin_deg": m, "shape_rad": sh, "manip_rel": wr, "self_mm": ds * 1000, "self_pair": sp.name if sp else "",
                       "obst_mm": do * 1000, "obst_pair": so.name if so else ""}


A_FOLD, FOLD_J3_DEG = 1.0, 70.0      # J3 từ 70° trở lên là gập sâu, hết phạt. 1.0: thắng được phạt đổi dáng (~0.5), thua khi sát giới hạn khớp hay vật cản


def fold_penalty(q):
    """Thành phần cộng thêm vào điểm phạt khi muốn dáng gập sâu (pick_access, ROBOT7DOF_ELBOW=fold). Dùng J3 chứ không dùng khoảng cách khuỷu - trục đế: ở độ cao
    gắp, J3 = 0 cho 207 mm, J3 = 72° cho 251 mm, mà J3 = -17° cũng có nghiệm 242 mm."""
    return A_FOLD * max(0.0, FOLD_J3_DEG - math.degrees(q[2])) / FOLD_J3_DEG


def grasp_misalignment_deg(R_tool, axes):
    """Δψ (độ): góc giữa hướng đóng ngón (trục y của tool) và pháp tuyến mặt gần nhất của vật hình hộp,
    Δψ = arccos(maxᵢ |y·eᵢ|), eᵢ = ba trục đơn vị của vật (hệ world). Gripper hai ngón song song chỉ kẹp chắc khi
    hai má ngón áp phẳng lên hai mặt đối diện (Δψ = 0); lệch Δψ thì ngón tì lên cạnh, bề rộng kẹp tăng từ a lên
    a·cosΔψ + b·sinΔψ và vật dễ xoay khi đóng. Nghiêng tool quanh chính trục đóng ngón không đổi Δψ."""
    y = np.asarray(R_tool, float)[:3, 1]
    c = max(abs(float(y @ np.asarray(e, float))) for e in axes)
    return math.degrees(math.acos(min(1.0, c)))


def grasp_penalty(dpsi_deg):
    """Thành phần chất lượng kẹp của điểm phạt: A_g·min(1, Δψ/45°)."""
    return A_GRASP * min(1.0, dpsi_deg / GRASP_REF_DEG)


A_COM, COM_REF_MM = 1.0, 25.0   # phạt A_com·min(1, đòn/25 mm); 25 mm = chiều dài má ngón tì lên vật (grasp_depth mặc định)
BRAKE_G = 0.15                  # gia tốc đầu công cụ / g khi hãm gấp: J1..J4 cùng hãm hết bảng ACC_DPS2 ở tầm 0.45 m ~ 1.5 m/s²
FINGER_LEN_MM = 47.0            # đầu ngón -> thân gripper


def grasp_lever_mm(R_tool, tip_mm, center_mm, size_mm, yaw_deg):
    """Cánh tay đòn hiệu dụng (mm) làm vật xoay quanh trục kẹp (trục y của tool), với mô-men = khối lượng·g·đòn:
        đòn = |((c − p) × ẑ)·y|  +  BRAKE_G·|(c − p) vuông góc y|
              (trọng lực, luôn có)     (hãm gấp, theo hướng xấu nhất)
    p = giữa đoạn ngón nằm trong vật, c = trọng tâm (coi vật đồng chất). Trụ đứng: size = [đường kính, đường kính, cao]."""
    R = np.asarray(R_tool, float)
    c, tip = np.asarray(center_mm, float), np.asarray(tip_mm, float)
    a = math.radians(yaw_deg)
    Ro = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    o, d, h = Ro.T @ (tip - c), -(Ro.T @ R[:, 2]), np.asarray(size_mm, float) / 2.0
    lo, hi = 0.0, FINGER_LEN_MM                          # đoạn ngón, tính từ đầu ngón ngược về gripper, cắt với hình hộp
    for i in range(3):
        if abs(d[i]) < 1e-9:
            if abs(o[i]) > h[i]:
                hi = -1.0
            continue
        t0, t1 = sorted(((-h[i] - o[i]) / d[i], (h[i] - o[i]) / d[i]))
        lo, hi = max(lo, t0), min(hi, t1)
    p = tip - R[:, 2] * (0.5 * (lo + hi) if hi >= lo else 0.0)
    r, y = c - p, R[:, 1]
    return abs(float(np.cross(r, [0.0, 0.0, 1.0]) @ y)) + BRAKE_G * float(np.linalg.norm(r - (r @ y) * y))


def com_penalty(lever_mm):
    """Thành phần trọng tâm của điểm phạt khi so các kiểu gắp (--grasp auto)."""
    return A_COM * min(1.0, lever_mm / COM_REF_MM)


# ---------------------------------------------------------------- một bước DLS có tập hoạt động
def dls_step(q, J, e, lam2):
    """Δq = J_fᵀ (J_f J_fᵀ + λ² I)⁻¹ e; khoá các khớp đang ở giới hạn mà bước muốn vượt ra ngoài."""
    free = np.ones(N, bool)
    dq = np.zeros(N)
    for _ in range(N):
        Jf = J * free
        dq = Jf.T @ np.linalg.solve(Jf @ Jf.T + lam2 * np.eye(6), e)
        hit = free & (((q <= Q_MIN + 1e-9) & (dq < 0)) | ((q >= Q_MAX - 1e-9) & (dq > 0)))
        if not hit.any():
            return dq, free
        free &= ~hit
    return dq, free


def adaptive_lambda2(J, w0=0.02, lam_max=0.01):
    """λ² ≈ 0 khi khả năng thao tác w ≥ w0, tăng dần tới λ_max² khi w → 0 (Nakamura–Hanafusa).
    Giữ λ² = 1e-8 thay vì đúng 0 để J Jᵀ + λ²I luôn khả nghịch (khi tập hoạt động khoá bớt khớp)."""
    w = manipulability(J)
    return 1e-8 if w >= w0 else (1 - w / w0) ** 2 * lam_max ** 2


# ---------------------------------------------------------------- IK vi phân theo đường thẳng
@dataclass
class LineResult:
    ok: bool
    qs: list
    fraction: float
    reason: str = ""
    max_jump: float = 0.0             # rad, bước khớp lớn nhất giữa hai điểm liên tiếp (các điểm đã nhận)
    min_margin_deg: float = 0.0       # nhỏ nhất dọc đường, mọi khớp
    min_j7_margin_deg: float = 0.0
    min_clear: float | None = None    # m, thân cánh tay tới vật cản gần nhất dọc đường (None: không có cặp nào gần)
    min_clear_pair: str = ""
    min_manip: float = 0.0
    final_err: tuple = (0.0, 0.0)     # (mm, độ)
    info: dict = field(default_factory=dict)

    def clear_text(self):
        """", thân tay gần vật cản nhất X mm (cặp)" — chỉ có khi một cặp lọt vào vùng ảnh hưởng của dist_fn."""
        b = self.info.get("back_deg")
        back = "" if b is None else f", khớp quay lui {float(sum(b[:6])):.1f}°"
        if self.min_clear is None:
            return back
        return back + f", thân tay gần vật cản nhất {self.min_clear * 1000:.0f} mm ({self.min_clear_pair})"


def follow_line(q0, T_goal, *, step=0.002, ang_step=1.0 * DEG, iters=30,
                tol_p=2e-4, tol_o=0.2 * DEG, final_tol_p=1e-4, final_tol_o=0.05 * DEG,
                weights: NullWeights | None = None, dist_fn: DistFn | None = None,
                max_jump=0.2, max_dq=0.08, null_alpha=0.8, null_ramp=0.15, smooth_passes=20):
    """Đi thẳng (vị trí nội suy tuyến tính, hướng nội suy theo trục quay) từ fk(q0) tới T_goal.
    Mỗi điểm trung gian: lặp DLS trên sai số tới chính điểm đó (vòng kín, không cộng dồn sai số),
    bước đầu tiên ở mỗi điểm cộng thêm thành phần null-space theo `weights`.
    qs = các bộ góc đã bám đúng đường (khi thất bại: đoạn đầu đi được); info["n"] = số đoạn của cả đường."""
    w = weights or NullWeights()
    q = np.clip(np.asarray(q0, float), Q_MIN, Q_MAX)            # góc đọc về có thể vượt giới hạn chút ít (nhiễu)
    T0 = fk(q)
    dp = T_goal[:3, 3] - T0[:3, 3]
    rv = rot_log(T_goal[:3, :3] @ T0[:3, :3].T)
    n = max(1, int(math.ceil(max(np.linalg.norm(dp) / step, np.linalg.norm(rv) / ang_step))))
    qs = [q.copy()]
    dn_prev = np.zeros(N)
    mj, mman = 0.0, float("inf")
    mmarg = float(np.min(joint_margins_deg(q)))
    mj7 = float(joint_margins_deg(q)[6])
    mclear, mpair = None, ""
    for k in range(1, n + 1):
        s = k / n
        Tk = np.eye(4)
        Tk[:3, 3] = T0[:3, 3] + s * dp
        Tk[:3, :3] = rot_exp(s * rv) @ T0[:3, :3]
        last = k == n
        tp, to = (final_tol_p, final_tol_o) if last else (tol_p, tol_o)
        q_prev = q.copy()
        conv = False
        for it in range(iters):
            F = fk_frames(q)
            e = pose_error(Tk, F[-1])
            if it > 0 and np.linalg.norm(e[:3]) < tp and np.linalg.norm(e[3:]) < to:
                conv = True
                break
            J = jacobian(F)
            dq, free = dls_step(q, J, e, adaptive_lambda2(J))
            if it == 0:
                prox = dist_fn(q) if (dist_fn is not None and needs_distance(w)) else []
                mo = min_obstacle(prox)
                if mo is not None and (mclear is None or mo.d < mclear):
                    mclear, mpair = mo.d, mo.name
                g = null_gradient(q, F, w, prox)
                Jf = J * free
                Nf = np.eye(N) - np.linalg.pinv(Jf, rcond=1e-4) @ Jf
                dn = (Nf @ g) * free
                nn = np.linalg.norm(dn)
                if nn > w.cap:
                    dn *= w.cap / nn
                # lọc thông thấp bậc 1 trên bước null-space (bước bão hoà có thể đổi hướng đột ngột giữa hai điểm
                # -> gia tốc khớp giật, robot thật rung), rồi chiếu lại vào null-space hiện tại; tăng/giảm dần ở hai
                # đầu đường để vận tốc null-space bằng 0 khi bắt đầu và kết thúc
                ramp = min(1.0, s / null_ramp, (1.0 - s) / null_ramp + 1.0 / n) if null_ramp > 0 else 1.0
                dn = (Nf @ (null_alpha * dn_prev + (1.0 - null_alpha) * dn)) * free
                dn_prev = dn.copy()
                dq = dq + max(0.0, ramp) * dn
            nd = np.linalg.norm(dq)
            if nd > max_dq:
                dq *= max_dq / nd
            q = np.clip(q + dq, Q_MIN, Q_MAX)
        if not conv:
            F = fk_frames(q)
            e = pose_error(Tk, F[-1])
            conv = np.linalg.norm(e[:3]) < tp and np.linalg.norm(e[3:]) < to
        jump = float(np.max(np.abs(q - q_prev)))
        if not conv or jump > max_jump:
            why = (f"bước khớp {math.degrees(jump):.1f}° > {math.degrees(max_jump):.0f}° (sắp lật nhánh / điểm kỳ dị)"
                   if conv else "không bám được đường (giới hạn khớp hoặc ngoài tầm với)")
            return LineResult(False, qs, (k - 1) / n, why, mj, mmarg, mj7, mclear, mpair,
                              mman if mman < float("inf") else 0.0, info={"n": n})
        mj = max(mj, jump)
        qs.append(q.copy())
        F = fk_frames(q)
        mman = min(mman, manipulability(jacobian(F)))
        m = joint_margins_deg(q)
        mmarg, mj7 = min(mmarg, float(np.min(m))), min(mj7, float(m[6]))
    if smooth_passes:
        qs = smooth_line(qs, T0, dp, rv, n, passes=smooth_passes)
        q = qs[-1]
        Q = np.asarray(qs)
        mj = float(np.max(np.abs(np.diff(Q, axis=0)))) if len(qs) > 1 else 0.0
        mg = np.degrees(np.minimum(Q - Q_MIN, Q_MAX - Q))
        mmarg, mj7 = float(mg.min()), float(mg[:, 6].min())
    e = pose_error(T_goal, fk(q))
    return LineResult(True, qs, 1.0, "", mj, mmarg, mj7, mclear, mpair, mman,
                      (float(np.linalg.norm(e[:3]) * 1000), float(np.degrees(np.linalg.norm(e[3:])))), {"n": n})


def smooth_line(qs, T0, dp, rv, n, passes=20, beta=0.5, fix_iters=3, tol=1e-5):
    """Làm trơn đường khớp mà vẫn giữ TCP trên đường thẳng: mỗi lượt, kéo q_k về trung bình hai điểm kề
    (giảm sai phân bậc hai Δ²q) nhưng CHỈ theo không gian null của J(q_k), rồi chiếu lại về điểm đường T_k bằng
    vài bước DLS. Hai đầu giữ nguyên. Đây là "Laplacian smoothing" có ràng buộc tác vụ."""
    Q = [np.asarray(x, float).copy() for x in qs]
    if len(Q) < 3:
        return Q
    Ts = []
    for k in range(len(Q)):                               # điểm đường T_k: tính một lần cho mọi lượt
        Tk = np.eye(4)
        Tk[:3, 3] = T0[:3, 3] + (k / n) * dp
        Tk[:3, :3] = rot_exp((k / n) * rv) @ T0[:3, :3]
        Ts.append(Tk)
    for _ in range(passes):
        moved = 0.0
        for k in range(1, len(Q) - 1):
            Tk = Ts[k]
            q = Q[k]
            J = jacobian(fk_frames(q))
            Nn = np.eye(N) - np.linalg.pinv(J, rcond=1e-4) @ J
            q = np.clip(q + beta * (Nn @ (0.5 * (Q[k - 1] + Q[k + 1]) - q)), Q_MIN, Q_MAX)
            for _ in range(fix_iters):
                F = fk_frames(q)
                e = pose_error(Tk, F[-1])
                if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                    break
                dq, _ = dls_step(q, jacobian(F), e, 1e-8)
                q = np.clip(q + dq, Q_MIN, Q_MAX)
            moved = max(moved, float(np.max(np.abs(q - Q[k]))))
            Q[k] = q
        if moved < tol:                                    # đã hội tụ (thay đổi mỗi lượt < 1e-5 rad)
            break
    return Q


def self_motion(q0, weights: NullWeights, dist_fn: DistFn | None = None, steps=200, tol_p=1e-4, tol_o=0.05 * DEG):
    """Giữ nguyên tư thế tool, chỉ chuyển động trong không gian null theo `weights` (chuyển động tự thân).
    Dùng để 'nắn' tư thế tại một điểm (vd. kéo J7 khỏi giới hạn) mà không làm lệch tool.
    Dừng khi ‖Δq_N‖ < 1e-6 (cực trị của H trên đa tạp tự thân), hết `steps`, hoặc không bù được sai số trôi."""
    q = np.asarray(q0, float).copy()
    Td = fk(q)
    pn = None                                                 # khoảng cách tại q (dùng lại từ bước trước)
    for _ in range(steps):
        F = fk_frames(q)
        J = jacobian(F)
        if pn is None:
            pn = dist_fn(q) if (dist_fn is not None and needs_distance(weights)) else []
        prox, pn = pn, None
        g = null_gradient(q, F, weights, prox)
        Nn = np.eye(N) - np.linalg.pinv(J, rcond=1e-4) @ J
        dn = Nn @ g
        nn = np.linalg.norm(dn)
        if nn < 1e-6:
            break
        if nn > weights.cap:
            dn *= weights.cap / nn
        qn = np.clip(q + dn, Q_MIN, Q_MAX)
        for _ in range(5):                                      # bù sai số trôi
            Fn = fk_frames(qn)
            e = pose_error(Td, Fn[-1])
            if np.linalg.norm(e[:3]) < tol_p and np.linalg.norm(e[3:]) < tol_o:
                break
            Jn = jacobian(Fn)
            qn = np.clip(qn + dls_step(qn, Jn, e, 1e-8)[0], Q_MIN, Q_MAX)
        e = pose_error(Td, fk(qn))
        if np.linalg.norm(e[:3]) > tol_p or np.linalg.norm(e[3:]) > tol_o:
            break
        if prox and dist_fn is not None:
            # không nhận bước làm khe hở nhỏ nhất (trong vùng ảnh hưởng) giảm quá 0.5 mm: bước gradient trên H tổng
            # có thể đánh đổi khe hở lấy mục tiêu khác khi nhiều cặp cùng lúc
            pn = dist_fn(qn)
            if pn and min(x.d for x in pn) < min(x.d for x in prox) - 5e-4:
                break
        q = qn
    return q


# ---------------------------------------------------------------- IK theo điểm (để so sánh)
@dataclass
class IKResult:
    ok: bool
    q: np.ndarray
    iters: int
    restarts: int
    err: tuple


def ik_point(Td, q0=None, *, tol_p=1e-5, tol_o=1e-5, max_iter=100, max_restarts=30, L=0.2,
             null_opt=True, rng=None):
    """IK cho một tư thế đích: Levenberg–Marquardt (DLS, λ thích nghi theo việc sai số giảm/tăng),
    giới hạn khớp bằng tập hoạt động, khởi động lại ngẫu nhiên khi kẹt; sau đó (null_opt) dùng
    chuyển động tự thân đẩy các khớp về giữa hành trình."""
    rng = rng or np.random.default_rng()
    S = np.array([1, 1, 1, L, L, L])
    q = np.zeros(N) if q0 is None else np.clip(np.asarray(q0, float), Q_MIN, Q_MAX)
    it_total = 0
    for rs in range(max_restarts + 1):
        if rs > 0:
            q = Q_MIN + rng.random(N) * _RNG
        lam2 = 1e-3
        e = S * pose_error(Td, fk(q))
        c = e @ e
        for _ in range(max_iter):
            it_total += 1
            ew = pose_error(Td, fk(q))
            if np.linalg.norm(ew[:3]) < tol_p and np.linalg.norm(ew[3:]) < tol_o:
                if null_opt:
                    q = self_motion(q, NullWeights(obstacle=0.0, cap=0.05), steps=60, tol_p=tol_p, tol_o=tol_o)
                ew = pose_error(Td, fk(q))
                return IKResult(True, q, it_total, rs, (np.linalg.norm(ew[:3]), np.linalg.norm(ew[3:])))
            F = fk_frames(q)
            J = S[:, None] * jacobian(F)
            dq, _ = dls_step(q, J, S * ew, lam2)
            nd = np.linalg.norm(dq)
            if nd > 0.5:
                dq *= 0.5 / nd
            qn = np.clip(q + dq, Q_MIN, Q_MAX)
            en = S * pose_error(Td, fk(qn))
            cn = en @ en
            if cn < c:
                q, c, lam2 = qn, cn, max(lam2 / 3, 1e-9)
            else:
                lam2 = min(lam2 * 4, 1e4)
                if lam2 >= 1e4:
                    break
    ew = pose_error(Td, fk(q))
    return IKResult(False, q, it_total, max_restarts, (np.linalg.norm(ew[:3]), np.linalg.norm(ew[3:])))
