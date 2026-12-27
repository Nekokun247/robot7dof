"""Giai đoạn 3 — các hàm an toàn theo tiêu chuẩn (numpy thuần, không phụ thuộc ROS).

Căn cứ:
  * ISO 10218-2:2025 (ứng dụng robot công nghiệp, đã gộp ISO/TS 15066:2016): giám sát tốc độ và khoảng cách
    (speed and separation monitoring, SSM). Khoảng cách bảo vệ tại thời điểm t₀:
        S_p = S_h + S_r + S_s + C + Z_d + Z_r
        S_h = v_h (T_r + T_s)   quãng vật cản / người tiến lại trong lúc hệ phản ứng và robot dừng
        S_r = v_r T_r           quãng robot còn đi trong thời gian phản ứng
        S_s                     quãng dừng của robot (đo theo ISO 10218-1 phụ lục về thời gian / quãng dừng)
        C                       quãng xâm nhập trước khi cảm biến phát hiện (ISO 13855)
        Z_d, Z_r                bất định vị trí của cảm biến và của robot
    Khoảng cách thật < S_p ⇒ dừng bảo vệ có điều khiển; robot được tự chạy lại khi khoảng cách đủ lớn trở lại.
  * ISO 13855:2024: tốc độ tiếp cận của người K = 2000 mm/s (chi trên), 1600 mm/s khi S > 500 mm.
  * IEC 60204-1: dừng loại 0 (cắt nguồn), 1 (giảm tốc có điều khiển rồi cắt), 2 (giảm tốc, giữ nguồn, giám sát
    đứng yên). Lớp phần mềm ở đây chỉ làm được dừng loại 2 (SS2); loại 0 cần nút dừng khẩn cứng cắt nguồn driver.

Mô hình dừng: robot đang chạy v_r, sau trễ t_s0 thì giảm tốc đều a_s ⇒
        T_s = t_s0 + v_r / a_s,     S_s = v_r t_s0 + v_r² / (2 a_s)
Thay vào S_p ≤ d (d = khoảng cách đo được) được bất phương trình bậc hai theo v_r; nghiệm dương là TỐC ĐỘ LỚN
NHẤT robot được phép tiến về phía vật cản ở khoảng cách d (max_approach_speed). Vòng CBF-QP trực tuyến dùng nó làm
ràng buộc tuyến tính −nᵀJ_p q̇ ≤ v_r,max; lớp giám sát độc lập (SSMMonitor) dùng nó để giảm tốc / dừng.

LƯU Ý: camera, máy tính và firmware của đề tài KHÔNG phải thiết bị an toàn được chứng nhận (ISO 13849-1 PL d,
IEC 61496 cho thiết bị bảo vệ dùng thị giác). Các hàm này thực hiện ĐÚNG CÔNG THỨC và logic của tiêu chuẩn để
kiểm chứng thuật toán, nhưng không thay được chứng nhận an toàn khi có người làm việc cạnh robot.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

K_HUMAN_HAND = 2.0          # m/s, ISO 13855:2024 (chi trên)
K_HUMAN_WALK = 1.6          # m/s, ISO 13855:2024 (đi bộ, khi S > 0.5 m)


def intrusion_c_iso13855(d_cap_mm: float) -> float:
    """Quãng xâm nhập C (m) cho thiết bị phát hiện có khả năng phát hiện d (mm), tiếp cận vuông góc
    (ISO 13855, d ≤ 40 mm: C = 8(d − 14) mm ≥ 0; 40 < d ≤ 70 mm: 850 mm)."""
    d = float(d_cap_mm)
    if d <= 40.0:
        return max(8.0 * (d - 14.0), 0.0) / 1000.0
    return 0.850


@dataclass
class SSMProfile:
    """Bộ số cho MỘT loại vật cản."""
    name: str = "object"
    v_min: float = 0.0          # m/s: tốc độ tiến lại tối thiểu giả định (0 = dùng vận tốc đo)
    v_fixed: float | None = None  # m/s: dùng hằng số thay cho vận tốc đo (người: K của ISO 13855)
    k_std: float = 2.0          # hệ số nhân độ lệch chuẩn vận tốc đo (vận tốc đo = v + k σ)
    C: float = 0.0              # m: quãng xâm nhập (0 với vật được thấy trọn)


@dataclass
class SSMConfig:
    T_r: float = 0.15           # s: thời gian phản ứng tối thiểu; lúc chạy lấy max với ObstacleStore.reaction_s() (đo từ luồng camera)
    t_s0: float = 0.02          # s: trễ trước khi robot bắt đầu giảm tốc
    a_stop: float = 0.5         # m/s²: gia tốc dừng (Descartes) của điểm robot; suy từ driver 120 °/s² (trung vị 0.46-0.71). ĐO bằng stop_test!
    Z_d: float = 0.010          # m: bất định vị trí vật cản do cảm biến (ngân sách sai số camera)
    Z_r: float = 0.005          # m: bất định vị trí robot (sai số bám + độ rơ)
    v_robot_max: float = 0.50   # m/s: tốc độ lớn nhất của điểm robot (dùng khi giảm tốc theo vùng)
    v_reduced: float = 0.25     # m/s: tốc độ giảm (ISO 10218-1:2025 lớp I / chế độ giảm tốc)
    v_stop: float = 0.005       # m/s: v_r,max nhỏ hơn mức này ⇒ dừng bảo vệ (SS2)
    resume_s: float = 0.5       # s: khoảng cách phải đủ lớn liên tục bao lâu mới tự chạy lại
    resume_margin: float = 0.010  # m: trễ (hysteresis) khoảng cách khi chạy lại
    object: SSMProfile = field(default_factory=lambda: SSMProfile("object", v_min=0.0, k_std=2.0, C=0.0))
    human: SSMProfile = field(default_factory=lambda: SSMProfile("human", v_fixed=K_HUMAN_HAND, C=0.0))
    entering_is_human: bool = True   # vật đi vào từ mép ảnh (không rõ là gì, có thể là tay người) ⇒ hồ sơ người

    def profile_for(self, motion: str) -> SSMProfile:
        if self.entering_is_human and motion == "entering":
            return self.human
        if motion == "human":
            return self.human
        return self.object


def approach_speed(n, v_obs, v_std=0.0, prof: SSMProfile | None = None) -> float:
    """Tốc độ vật cản tiến về phía robot dọc pháp tuyến n (n từ vật cản sang robot): v_h = max(0, nᵀv) + kσ,
    hoặc hằng số của hồ sơ (người). Không âm."""
    prof = prof or SSMProfile()
    if prof.v_fixed is not None:
        return float(prof.v_fixed)
    v = float(np.dot(np.asarray(n, float), np.asarray(v_obs, float))) if v_obs is not None else 0.0
    return max(prof.v_min, v + prof.k_std * max(float(v_std), 0.0), 0.0)


def stop_time(v_r: float, cfg: SSMConfig) -> float:
    return cfg.t_s0 + max(v_r, 0.0) / cfg.a_stop


def stop_distance(v_r: float, cfg: SSMConfig) -> float:
    v = max(v_r, 0.0)
    return v * cfg.t_s0 + v * v / (2.0 * cfg.a_stop)


def protective_distance(v_h: float, v_r: float, cfg: SSMConfig, C: float = 0.0) -> float:
    """S_p (m) theo ISO 10218-2:2025 / ISO/TS 15066 với mô hình dừng giảm tốc đều."""
    v_r = max(v_r, 0.0)
    T_s = stop_time(v_r, cfg)
    return v_h * (cfg.T_r + T_s) + v_r * cfg.T_r + stop_distance(v_r, cfg) + C + cfg.Z_d + cfg.Z_r


def max_approach_speed(d: float, v_h: float, cfg: SSMConfig, C: float = 0.0) -> float:
    """Tốc độ lớn nhất v_r (m/s) robot được phép tiến về vật cản đang cách d sao cho S_p(v_h, v_r) ≤ d.
    0 nếu ngay cả v_r = 0 cũng không thỏa (vật cản đã vào vùng bảo vệ ⇒ không được tiến lại, phải dừng / lùi)."""
    a2 = 1.0 / (2.0 * cfg.a_stop)
    a1 = v_h / cfg.a_stop + cfg.T_r + cfg.t_s0
    a0 = v_h * (cfg.T_r + cfg.t_s0) + C + cfg.Z_d + cfg.Z_r - d
    if a0 >= 0.0:
        return 0.0
    disc = a1 * a1 - 4.0 * a2 * a0
    return float((-a1 + math.sqrt(disc)) / (2.0 * a2))


# ------------------------------------------------------------------ tầng giám sát độc lập
FULL, REDUCED, STOP = "full", "reduced", "stop"


class SSMMonitor:
    """Máy trạng thái SSM: mỗi chu kỳ nhận danh sách (khoảng cách, tốc độ vật cản tiến lại v_h, C) của các vật cản
    ĐỘNG / người, trả về (chế độ, hệ số tốc độ ∈ [0, 1], tốc độ cho phép m/s).

      full     : mọi vật cản đủ xa, chạy tốc độ danh định.
      reduced  : giới hạn tốc độ robot ≤ v_allow = min_i max_approach_speed(d_i, v_h,i) (và ≤ v_reduced khi có
                 vật cản động trong vùng giám sát).
      stop     : v_allow < v_stop ⇒ dừng bảo vệ loại 2 (SS2: giảm tốc, giữ vị trí, giám sát đứng yên).
                 Tự chạy lại khi v_allow ≥ v_stop với khoảng cách dư resume_margin liên tục resume_s giây
                 (SSM cho phép tự khởi động lại, ISO 10218-2:2025).
    """

    def __init__(self, cfg: SSMConfig | None = None, v_nominal: float | None = None):
        self.cfg = cfg or SSMConfig()
        self.v_nominal = v_nominal if v_nominal is not None else self.cfg.v_robot_max
        self.mode = FULL
        self._clear_since = None
        self.n_stop = 0
        self.last = {}

    def allowed_speed(self, items, margin=0.0):
        """items: [(d, v_h, C)] ⇒ tốc độ cho phép nhỏ nhất (m/s). margin: trừ thêm vào d (trễ khi chạy lại)."""
        v = self.v_nominal
        for d, v_h, C in items:
            v = min(v, max_approach_speed(d - margin, v_h, self.cfg, C))
        if items:
            v = min(v, max(self.cfg.v_reduced, 0.0)) if self.cfg.v_reduced > 0 else v
        return v

    def step(self, items, t: float):
        cfg = self.cfg
        v_allow = self.allowed_speed(items)
        if self.mode == STOP:
            v_res = self.allowed_speed(items, cfg.resume_margin)
            if v_res >= cfg.v_stop:
                if self._clear_since is None:
                    self._clear_since = t
                if t - self._clear_since >= cfg.resume_s:
                    self.mode = REDUCED if items else FULL
                    self._clear_since = None
            else:
                self._clear_since = None
        elif v_allow < cfg.v_stop:
            self.mode = STOP
            self.n_stop += 1
            self._clear_since = None
        else:
            self.mode = REDUCED if v_allow < self.v_nominal - 1e-9 else FULL
        scale = 0.0 if self.mode == STOP else min(1.0, v_allow / max(self.v_nominal, 1e-9))
        self.last = {"mode": self.mode, "v_allow": v_allow, "scale": scale, "n": len(items)}
        return self.mode, scale, v_allow


# ------------------------------------------------------------------ mô hình cầu của robot (độc lập với coal / mesh)
# Mỗi khâu được bao bằng các mặt cầu dọc đoạn nối gốc hệ khớp — đủ để giám sát khoảng cách thô, không dùng chung
# mô hình hình học với bộ điều khiển (đa dạng hoá: lỗi của một mô hình không làm hỏng cả hai tầng).
# (hệ đầu, hệ cuối trong kin.fk_frames: 0 = base, i = khớp i, 8 = tool, bán kính m, khâu k = số khớp làm nó chuyển
# động như geom.RobotModel.chain). Bán kính khớp với bao lồi của mesh va chạm (đo trên 30 tư thế ngẫu nhiên, +1 mm);
# đoạn cuối 7→8 gồm tool + ngón kẹp + vật đang kẹp (tới ~35 mm).
SPHERE_CHAIN = [(0, 1, 0.136, 1), (1, 2, 0.061, 2), (2, 3, 0.057, 3), (3, 4, 0.061, 4), (4, 5, 0.060, 5),
                (6, 7, 0.059, 6), (7, 8, 0.070, 7)]


_N_CACHE = {}


def _n_spheres(chain, step):
    """Số mặt cầu mỗi đoạn: cố định theo độ dài đoạn (các đoạn cứng, dài không đổi theo q) — số tâm không đổi giữa hai
    tư thế, để so vị trí từng mặt cầu giữa hai chu kỳ."""
    key = (tuple(chain), step)
    if key not in _N_CACHE:
        from robot7dof_bridge import kin
        F = kin.fk_frames(np.zeros(kin.N))
        _N_CACHE[key] = [max(1, int(math.ceil(float(np.linalg.norm(F[b][:3, 3] - F[a][:3, 3])) / step - 1e-6)))
                         for a, b, _, _ in chain]
    return _N_CACHE[key]


def robot_spheres(F, chain=SPHERE_CHAIN, step=0.04):
    """Tâm và bán kính các mặt cầu bao robot ở tư thế F (kin.fk_frames), hệ base. Trả về (C (m×3), r (m), k)."""
    cs, rs, ks = [], [], []
    for (a, b, r, k), n in zip(chain, _n_spheres(chain, step)):
        pa, pb = F[a][:3, 3], F[b][:3, 3]
        for u in np.linspace(0.0, 1.0, n + 1):
            cs.append(pa + u * (pb - pa))
            rs.append(r)
            ks.append(k)
    return np.array(cs), np.array(rs), np.array(ks)


def box_distance(points, center, half, R):
    """Khoảng cách (m) từ các điểm (m×3) tới hộp định hướng (tâm, nửa cạnh, ma trận quay hộp→hệ chung) và pháp
    tuyến đơn vị từ hộp sang điểm. Điểm trong hộp: khoảng cách âm (độ lún theo mặt gần nhất)."""
    P = (np.asarray(points, float) - center) @ R            # toạ độ trong hệ hộp
    q = np.abs(P) - half
    outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
    inside = np.minimum(np.max(q, axis=1), 0.0)
    d = outside + inside
    # pháp tuyến: hướng từ điểm gần nhất trên hộp tới điểm
    closest = np.clip(P, -half, half)
    v = P - closest
    nv = np.linalg.norm(v, axis=1)
    n_loc = np.zeros_like(P)
    out = nv > 1e-9
    n_loc[out] = v[out] / nv[out, None]
    if np.any(~out):                                         # điểm trong hộp: mặt gần nhất
        idx = np.argmax(q[~out], axis=1)
        sgn = np.sign(P[~out][np.arange(len(idx)), idx])
        sgn[sgn == 0] = 1.0
        n_in = np.zeros((len(idx), 3))
        n_in[np.arange(len(idx)), idx] = sgn
        n_loc[~out] = n_in
    return d, n_loc @ R.T
