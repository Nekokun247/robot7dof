"""Giai đoạn 3 — CBF-QP TRỰC TUYẾN cho vật cản động (numpy thuần, không phụ thuộc ROS).

Khác với giai đoạn 5 (lập cả đoạn trên mô hình rồi mới gửi), ở đây MỖI CHU KỲ dt = 10 ms bộ điều khiển đọc lại vật
cản (vị trí + vận tốc), giải một QP 7 biến và gửi ngay MỘT điểm đặt xuống robot. Tham chiếu là đường đã lập sẵn trong
không gian khớp (OMPL + bộ lọc + làm mượt, hoặc đường thẳng của CBF), bám theo tham số độ dài cung s như follow_path.

QP mỗi chu kỳ (x = [q̇; δ_s; δ_d], δ ≥ 0 là biến chùng, phạt chính xác ρ₁δ + ½ρ₂δ², ρ của δ_s lớn gấp 1000 lần δ_d):
    min ½(q̇ − v_ref)ᵀ (I + w Jᵀ W J)(q̇ − v_ref) + Σ (ρ₁δ + ½ρ₂δ²)
    s.t.  nⱼᵀ J_pⱼ q̇ + δ_s ≥ −α (dⱼ − d_s)                              vật cản tĩnh, tự va chạm (như giai đoạn 5)
          nⱼᵀ J_pⱼ q̇ + δ_d ≥ −α (dⱼ − d_s,dyn) + nⱼᵀ v_O,j              vật cản động: ḣ = nᵀ(ṗ − v_O) ≥ −α h
          nⱼᵀ J_pⱼ q̇ + δ_d ≥ −v_r,max(dⱼ, v_h,j)                        SSM (ISO 10218-2:2025): tốc độ robot tiến về
                                                                       vật cản không vượt tốc độ cho phép
          max(q̇_min, q̇_k − a dt) ≤ q̇ ≤ min(q̇_max, q̇_k + a dt)           giới hạn vận tốc + GIA TỐC khớp
  * Số hạng nᵀv_O là ∂h/∂t của hàm chắn phụ thuộc thời gian: vật cản tiến lại thì vế phải dương, robot PHẢI chủ động
    lùi ra (q̇ = 0 không còn khả thi) — vì vậy cần biến chùng δ_d: khi vật cản lao tới nhanh hơn khả năng lùi của robot
    (giới hạn vận tốc / gia tốc), QP vẫn có nghiệm, vi phạm nhỏ nhất, và tầng giám sát SSM sẽ dừng bảo vệ. Hàng tĩnh có
    biến chùng riêng phạt nặng hơn 1000 lần (chỉ khác 0 khi giới hạn gia tốc không cho dừng kịp): robot không bao giờ
    đổi việc né vật cản động lấy việc đâm vào vật cản tĩnh hay tự va chạm.
  * Ma trận I + w JᵀWJ phạt lệch vận tốc đầu công cụ nặng hơn lệch vận tốc khớp ⇒ khi phải né, QP ưu tiên chuyển
    động trong không gian rỗng (khuỷu tay né, đầu kẹp giữ nguyên) — khai thác bậc dư của tay 7 khớp.
  * Biên an toàn động d_s,dyn = d_s + Z_d + v_n (t_react + v_n / 2a_esc): bất định cảm biến cộng quãng vật cản tiến
    thêm trong lúc robot tăng tốc lùi (v_n = tốc độ tiến lại dọc pháp tuyến) — biên tự nới theo tốc độ; phần bất định vận tốc tích luỹ theo tuổi dữ liệu đã
    cộng vào kích thước hộp (dyn_obstacles.pad_at); vật cản được dự đoán tới thời điểm t + τ (trễ chấp hành).
  * Gia tốc khớp bị chặn để động cơ bước không trượt bước; khi giới hạn vận tốc bị siết đột ngột (SSM), cho phép
    giảm tốc mạnh hơn (a_brake).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.cbf_qp import CBFParams, _stuck_reason, barrier_rows, solve_qp, update_planes, velocity_bounds
from robot7dof_bridge.escape import CLEAR_N, D_HURRY, D_OK, D_ON, HORIZON, EscapePlanner, Smoother
from robot7dof_bridge.safety import SSMConfig, approach_speed, max_approach_speed


ESCAPE_EVERY = 3     # chu kỳ giữa hai lần chọn hướng né (escape.py tốn ~2 ms mỗi lần)
RAIL_SPEED, RAIL_CALM = 1.0, 0.5     # × trần vận tốc: tốc độ rút dọc ray lúc kẹp còn quanh vật, khi gấp / khi còn kịp
SOFT_LIMIT_ACC = 0.5 # vận tốc đích giảm dần từ xa hơn khi tới gần giới hạn khớp, để không chạm trần trên một cách đột ngột
HURRY_JERK = 3.0     # x độ giật thường, khi ràng buộc vật cản động đang bị thiếu nhiều (HURRY_SLACK)
HURRY_SLACK = 0.03   # m/s
BRAKE_SHARE = 0.5    # x gia tốc Descartes lớn nhất mà các khớp cộng lại hãm được: phần chắc chắn có khi hãm trước vật tĩnh / khâu khác
REACH_ACC, REACH_MAX = 0.6, 0.20     # m/s², m: tầm xét vật tĩnh dài thêm theo tốc độ đang chạy, để còn đủ chỗ hãm
LIMIT_ACC = 0.85     # hãm trước giới hạn khớp với chừng này x a_max: chừa phần cho sai số rời rạc của chu kỳ 10 ms


@dataclass
class OnlineParams:
    dt: float = 0.01                      # s: chu kỳ điều khiển (100 Hz)
    cbf: CBFParams = field(default_factory=lambda: CBFParams(qd_scale=0.8))
    d_act_dyn: float = 0.20               # m: thêm ràng buộc cho vật cản động gần hơn mức này
    z_d: float = 0.010                    # m: bất định vị trí vật cản (cảm biến) cộng vào d_s
    a_esc: float = 0.3                    # m/s²: gia tốc Descartes robot chắc chắn đạt được khi lùi tránh (bảo thủ)
    t_react: float = 0.05                 # s: trễ chấp hành (bộ đệm MCU + driver), phần chưa bù bằng dự đoán
    a_max: np.ndarray = field(default_factory=lambda: np.full(kin.N, 2.0))    # rad/s²
    a_soft: float = math.radians(40.0)    # rad/s²: gia tốc khi né mà còn kịp; không kịp mới dùng a_max (escape.py)
    t_jerk: float = 0.25                  # s: gia tốc đi từ 0 tới a_max trong ngần này giây; 0 = nhảy bậc như trước 28/12 (robot thật giật mạnh)
    t_jerk_fast: float = 0.10             # s: như t_jerk, khi có vật nhanh hơn v_fast ở gần: ưu tiên kịp né hơn là êm
    a_soft_fast: float = 2.0              # rad/s²: như a_soft, khi có vật nhanh
    v_fast: float = 0.15                  # m/s
    v_rejoin: float = 0.5                 # × trần vận tốc: tốc độ quay lại đường sau khi né
    # rad/s² khi phải giảm tốc gấp: đúng trần driver trong phiên trực tuyến (online_f1_acc_dps2 = 120 °/s²; OnlineExec đọc lại từ bridge).
    # Tới 25/12/2026 là 4.0: driver không làm được, nên quãng dừng thật dài hơn quãng dừng bộ điều khiển tưởng.
    a_brake: np.ndarray = field(default_factory=lambda: np.full(kin.N, math.radians(120.0)))
    rho: float = 1e2                      # phạt bậc hai biến chùng của hàng vật cản ĐỘNG
    rho_lin: float = 1e3                  # phạt bậc nhất (phạt chính xác: chùng = 0 khi bài toán khả thi)
    rho_static: float = 1e4               # hàng vật cản tĩnh + tự va chạm có biến chùng RIÊNG, phạt nặng hơn nhiều:
    rho_lin_static: float = 1e6           # né vật cản động không bao giờ được đổi lấy việc lấn vật cản tĩnh / tự va chạm
    w_tcp: float = 5.0                    # trọng số giữ vận tốc đầu công cụ (ưu tiên né bằng không gian rỗng)
    k_q: float = 4.0
    # rad/s: tốc độ tiến dọc đường (chuẩn Euclid trong ℝ⁷). 24/12: 0.5 -> 0.4. Ở 0.5, đoạn hạ xuống vật đi vào vùng ràng buộc ngón
    # kẹp - đế nhanh tới mức CBF phải kéo J2 lại trong một nhịp (115 °/s² = chạm trần a_max, 5/5 lượt); ở 0.4 ràng buộc không tác động.
    v_path: float = 0.4
    e_lag: float = math.radians(3.0)
    e_max: float = math.radians(25.0)
    sigma_min: float = 0.2
    ramp_s: float = 0.8                   # s: tăng tốc / hãm dạng chữ S ở hai đầu đường (trước 24/12: hình thang 0.3 s)
    ramp_stop_s: float = 0.8              # s: thời gian hãm về đích, chỉnh riêng (pick_place --online-stop)
    w_blend: float = 0.02                 # rad: đổi hướng dần quanh mỗi đỉnh của đường gấp khúc trong khoảng này
    tol: float = math.radians(0.3)        # sai lệch điểm cuối để coi là tới đích
    stuck_s: float = 1.0                  # không tiến được ngần này giây ⇒ xét kẹt
    wait_s: float = 4.0                   # kẹt do vật cản ĐỘNG ở gần: chờ tối đa ngần này giây (vật cản đi qua)
    hold_when_blind: bool = True          # mất luồng camera: thôi tiến dọc đường, chỉ giữ an toàn tại chỗ, chờ có lại
    use_ssm: bool = True
    use_escape: bool = True               # chọn hướng né trước (escape.py); False: chỉ còn CBF-QP phản ứng từng chu kỳ
    ssm: SSMConfig = field(default_factory=SSMConfig)
    sec_gain: float = 0.05
    sec_cap: float = 0.2
    sec_ramp_s: float = 0.5               # s: bật / tắt mục tiêu phụ dần trong ngần này giây


def _brake_table(n=200):
    """Hãm chữ S: v = V(1 − 3u² + 2u³), u = t/T. Trả về (quãng còn lại / (V·T), v / V), tăng dần, để tra v theo quãng."""
    u = np.linspace(1.0, 0.0, n)
    return 0.5 - u + u ** 3 - 0.5 * u ** 4, 1.0 - 3 * u ** 2 + 2 * u ** 3


_BRAKE_X, _BRAKE_V = _brake_table()


def path_speed(t_run, rem, p: OnlineParams):
    """Tốc độ dọc đường / v_path, 0..1: chữ S theo thời gian lúc khởi hành, chữ S theo quãng còn lại lúc về đích. Gia tốc
    liên tục nên không gõ vào khung tay máy như dốc thẳng."""
    u = min(1.0, t_run / max(p.ramp_s, 1e-6))
    go = u * u * (3.0 - 2.0 * u)
    stop = float(np.interp(rem / max(p.v_path * p.ramp_stop_s, 1e-9), _BRAKE_X, _BRAKE_V))
    return max(min(go, stop), 0.01 if rem > 0 else 0.0)      # sàn 1 %: chắc chắn đi hết đường


def _box_with_accel(lo, hi, qd, dt, p: OnlineParams):
    a_lo, a_hi = qd - p.a_max * dt, qd + p.a_max * dt
    lo2, hi2 = np.maximum(lo, a_lo), np.minimum(hi, a_hi)
    bad = lo2 > hi2
    if np.any(bad):                                 # đang nhanh hơn giới hạn mới: được phanh gấp
        b_lo, b_hi = qd - p.a_brake * dt, qd + p.a_brake * dt
        lo2[bad] = np.maximum(lo[bad], b_lo[bad])
        hi2[bad] = np.minimum(hi[bad], b_hi[bad])
        bad = lo2 > hi2
        if np.any(bad):                             # vẫn không đủ: về giá trị gần nhất trong giới hạn vận tốc
            v = np.clip(qd[bad], lo[bad], hi[bad])
            v = np.clip(v, b_lo[bad], b_hi[bad])
            lo2[bad] = hi2[bad] = v
    return lo2, hi2


def _box_with_jerk(lo, hi, v_lo, v_hi, qd, qdd, dt, j_max):
    """Siết thêm: gia tốc chỉ đổi được j_max·dt mỗi chu kỳ, và giảm dần khi vận tốc tới gần trần v_lo / v_hi (nếu không thì chạm trần là gia
    tốc rơi về 0 trong một nhịp). Khớp nào không còn khoảng hợp lệ (phải phanh vì giới hạn khớp) thì giữ khoảng cũ."""
    jd = j_max * dt

    def acc_to(room):
        return np.sqrt(jd * jd / 4.0 + 2.0 * j_max * np.maximum(room, 0.0)) - jd / 2.0
    lo2 = np.maximum(lo, qd + np.maximum(qdd - jd, np.minimum(-acc_to(qd - v_lo), qdd + jd)) * dt)
    hi2 = np.minimum(hi, qd + np.minimum(qdd + jd, np.maximum(acc_to(v_hi - qd), qdd - jd)) * dt)
    bad = lo2 > hi2
    lo2[bad], hi2[bad] = lo[bad], hi[bad]
    return lo2, hi2


def _solve(H, f, A_c, b_c, S, lo, hi, qd_prev, kind):
    """QP với khoảng vận tốc [lo, hi]. Trả về (x, số vòng lặp, tập hoạt động, thời gian)."""
    n, m = kin.N, len(b_c)
    A = np.vstack([np.hstack([A_c, S]),
                   np.hstack([np.eye(n), np.zeros((n, 2))]),
                   np.hstack([-np.eye(n), np.zeros((n, 2))]),
                   np.hstack([np.zeros((2, n)), np.eye(2)])])
    b = np.concatenate([b_c, lo, -hi, [0.0, 0.0]])
    x0q = np.clip(np.asarray(qd_prev, float), lo, hi)
    r0 = b_c - A_c @ x0q if m else np.zeros(0)
    s0 = [max(0.0, float(np.max(r0[kind == 0]))) + 1e-9 if np.any(kind == 0) else 0.0,
          max(0.0, float(np.max(r0[kind != 0]))) + 1e-9 if np.any(kind != 0) else 0.0]
    t0 = time.perf_counter()
    x, _, it, act = solve_qp(H, f, A, b, x0=np.concatenate([x0q, s0]), max_iter=60)
    x[:n] = np.clip(x[:n], lo, hi)                       # trần vận tốc / gia tốc luôn được giữ, kể cả khi bộ giải không hội tụ
    return x, it, act, time.perf_counter() - t0


def brake_rows(F, prox, p: OnlineParams):
    """Cặp tĩnh / tự va chạm còn xa hơn d_act: chỉ được tiến lại nhanh tới mức còn hãm kịp về α (d_act − d_s) khi tới d_act, v² = v₀² + 2 a (d − d_act). Không có
    hàng này thì ràng buộc bật lên ở d_act lúc tay đang né 0.3 m/s, đòi chậm còn 0.1 m/s ngay lập tức, khớp hãm không kịp và gripper trôi vào khâu 1."""
    c, A, b = p.cbf, [], []
    for x in prox:
        if x.d < c.d_act or not (x.k > 0 or (x.is_self and x.k2 > 0)):
            continue
        a = x.n @ kin.jacobian(F, upto=x.k, point=x.p)[:3]
        if x.is_self:
            a = a - x.n @ kin.jacobian(F, upto=x.k2, point=x.p2)[:3]
        v = math.sqrt((c.alpha_eff * (c.d_act - c.ds(x.name))) ** 2 + 2.0 * BRAKE_SHARE * float(np.abs(a) @ p.a_max) * (x.d - c.d_act))
        if float(np.abs(a) @ c.qd_max) * c.qd_scale > v:      # không thể nhanh tới mức đó thì khỏi thêm hàng
            A.append(a)
            b.append(-v)
    return A, b


def online_qp(q, qd_prev, v_ref, prox_static, prox_dyn, p: OnlineParams, planes=(), speed_scale=1.0, F=None, qdd_prev=None, jerk=None):
    """Một chu kỳ QP. Trả về (q̇, info). qdd_prev: gia tốc lệnh chu kỳ trước, để giới hạn độ giật; None: không giới hạn.
    jerk: độ giật cho phép (rad/s³), mặc định a_max / t_jerk."""
    F = F if F is not None else kin.fk_frames(q)
    c = p.cbf
    J = kin.jacobian(F)
    Wd = np.array([1.0, 1.0, 1.0, c.w_rot ** 2, c.w_rot ** 2, c.w_rot ** 2])
    M = np.eye(kin.N) + p.w_tcp * (J.T * Wd) @ J
    Hq = M + c.lam * np.eye(kin.N)
    fq = -M @ v_ref
    Ab, bb, hs = barrier_rows(q, F, prox_static, c, planes)
    rows, rhs, kinds = [Ab], [bb], [np.zeros(len(bb), int)]
    A_far, b_far = brake_rows(F, prox_static, p)
    if A_far:
        rows.append(np.array(A_far))
        rhs.append(np.array(b_far))
        kinds.append(np.zeros(len(b_far), int))
    al = c.alpha_eff
    d_s_dyn = c.d_safe + p.z_d
    h_dyn, v_allow_min, n_dyn = math.inf, math.inf, 0
    dr, db, dk = [], [], []
    # mỗi (vật cản, khâu) chỉ giữ thân gần nhất: các thân cùng khâu (mesh khâu, ngón kẹp, vật đang cầm) cho hàng gần
    # như trùng nhau, làm tập hoạt động suy biến và QP lặp lâu
    best = {}
    for x in prox_dyn:
        if x.d >= p.d_act_dyn or x.k <= 0:
            continue
        key = (x.oid, x.k)
        if key not in best or x.d < best[key].d:
            best[key] = x
    for x in best.values():
        a = x.n @ kin.jacobian(F, upto=x.k, point=x.p)[:3]
        if np.linalg.norm(a) < 1e-9:
            continue
        n_dyn += 1
        # biên nới theo tốc độ tiến lại của vật cản: robot cần thời gian t_react + v/(2a) để đạt tốc độ lùi bằng v
        v_n = max(0.0, float(x.n @ x.v_o)) if (x.v_o is not None and x.moving) else 0.0
        h = x.d - d_s_dyn - v_n * (p.t_react + v_n / (2.0 * p.a_esc))
        h_dyn = min(h_dyn, h)
        v_o = np.zeros(3) if x.v_o is None or not x.moving else x.v_o
        b_cbf = -al * h + float(x.n @ v_o)
        kind_x = 1
        if p.use_ssm and x.moving:
            # SSM (ISO 10218-2:2025): tốc độ robot tiến về vật cản ≤ v_r,max(d, v_h). Cùng véc-tơ a với hàng CBF nên
            # gộp thành một hàng: a q̇ ≥ max(b_CBF, −v_r,max)
            prof = p.ssm.profile_for(x.motion)
            v_h = approach_speed(x.n, v_o, x.v_std, prof)
            v_r = max_approach_speed(x.d, v_h, p.ssm, prof.C)
            v_allow_min = min(v_allow_min, v_r)
            if -v_r > b_cbf:
                b_cbf, kind_x = -v_r, 2
        dr.append(a)
        db.append(b_cbf)
        dk.append(kind_x)
    if dr:
        rows.append(np.array(dr))
        rhs.append(np.array(db))
        kinds.append(np.array(dk))
    A_c = np.vstack(rows) if rows else np.zeros((0, kin.N))
    b_c = np.concatenate(rhs) if rhs else np.zeros(0)
    kind = np.concatenate(kinds) if kinds else np.zeros(0, int)

    c_s = CBFParams(**{**c.__dict__, "qd_scale": c.qd_scale * max(min(speed_scale, 1.0), 0.0)})
    lo, hi = velocity_bounds(q, p.dt, c_s, acc=LIMIT_ACC * p.a_max)
    v_box = lo, hi
    lo, hi = _box_with_accel(lo, hi, np.asarray(qd_prev, float), p.dt, p)

    # hai biến chùng: δ_s cho hàng tĩnh / tự va chạm (kind 0), δ_d cho hàng động + SSM (kind 1, 2)
    n, m = kin.N, len(b_c)
    S = np.zeros((m, 2))
    S[kind == 0, 0] = 1.0
    S[kind != 0, 1] = 1.0
    H = np.zeros((n + 2, n + 2))
    H[:n, :n] = Hq
    H[n, n], H[n + 1, n + 1] = p.rho_static, p.rho
    f = np.concatenate([fq, [p.rho_lin_static, p.rho_lin]])
    full, tries = (lo, hi), [None]
    if qdd_prev is not None and p.t_jerk > 0:
        # êm -> gấp (vật động sắp chạm) -> hết cỡ (chỉ khi không thì lấn vật tĩnh / tự va chạm)
        j0 = p.a_max / p.t_jerk if jerk is None else jerk
        tries = [j0, HURRY_JERK * j0, None]
    for i_try, j_max in enumerate(tries):
        lo, hi = full if j_max is None else _box_with_jerk(*full, *v_box, np.asarray(qd_prev, float), qdd_prev, p.dt, j_max)
        x, it, act, t_qp = _solve(H, f, A_c, b_c, S, lo, hi, qd_prev, kind)
        if x[n] <= 1e-3 and (i_try > 0 or x[n + 1] <= HURRY_SLACK):
            break
    qd = x[:n]
    info = {"t_qp": t_qp, "iters": it, "slack": float(x[n + 1]), "slack_static": float(x[n]), "n_cbf": m,
            "n_dyn": n_dyn,
            "n_active": sum(1 for i in act if i < m),
            "n_active_dyn": sum(1 for i in act if i < m and kind[i] == 1),
            "n_active_ssm": sum(1 for i in act if i < m and kind[i] == 2),
            "h_min": float(hs.min()) if len(hs) else None,
            "h_dyn": None if h_dyn == math.inf else h_dyn,
            "dyn_rows": (np.array(dr), np.array(db)) if dr else None,
            "v_allow": None if v_allow_min == math.inf else v_allow_min}
    return qd, info


# In ra lúc khởi động và ở mỗi đoạn: biết chắc robot đang chạy mã nào. Đổi mỗi khi sửa cách sinh điểm.
CONTROLLER_REV = "28/12-2"

JOIN_TOL = np.radians([0.3] * 6 + [3.0])     # J7: servo đọc về nhiễu ±1°


def join_start(qs, q_meas, q_cmd):
    """Điểm xuất phát của một đường mới và đường đã khớp vào nó. q_cmd = điểm lệnh cuối của đường trước (None: chưa có).
    Robot còn ở đó (trong JOIN_TOL) thì đi tiếp từ LỆNH, không từ góc đọc về: lấy góc đọc về làm lệnh nhảy một nấc ở mỗi chỗ
    nối (J7 tới 1.9°). Độ lệch rải dần về 0 dọc đường nên đích giữ nguyên.
    Đường lập TRƯỚC (pick_place: [q_now] + path[1:]) có điểm đầu là góc đọc về, từ điểm thứ hai là góc dự tính: robot xoay J7
    bù chênh lệch rồi mới đi, đổi hướng gấp trong một nhịp (24/12: nhấc vật giật, J7 lệch 0.6° -> J2 115 °/s²). Vì vậy đo độ
    lệch so với điểm thứ hai khi nó cũng ở sát chỗ robot đứng, và bỏ điểm đầu."""
    qs = np.asarray(qs, float)
    q0 = np.asarray(q_meas, float)
    if q_cmd is not None and np.all(np.abs(np.asarray(q_cmd, float) - q0) <= JOIN_TOL):
        q0 = np.asarray(q_cmd, float)
    if len(qs) > 2 and np.all(np.abs(qs[1] - q0) <= JOIN_TOL):
        qs = qs[1:]
    d = q0 - qs[0]
    if len(qs) < 2 or np.any(np.abs(d) > JOIN_TOL):          # đường không bắt đầu ở chỗ robot đứng: để nguyên
        return q0, qs
    c = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))])
    if c[-1] < 1e-9:
        return q0, qs
    return q0, qs + (1.0 - c / c[-1])[:, None] * d


class Rail:
    """Đường thẳng vào / ra chỗ gắp hoặc thả. Trong khoảng keep (m) tính từ đầu thấp, ngón kẹp đang ôm quanh vật (hoặc vật đang sát ván): né ngang
    là hất đổ vật, nên chỉ được rút dọc chính đường này về đầu cao. away = +1: đường đi từ thấp lên cao (nhấc, rút); -1: từ cao xuống thấp (hạ)."""
    OFF = math.radians(3.0)                               # lệch khỏi đường hơn mức này: không còn ở trên ray

    def __init__(self, qs, away, keep):
        Q = np.asarray(qs, float)
        self.Q = Q if away > 0 else Q[::-1]               # điểm 0 = đầu thấp
        P = np.array([kin.fk(q)[:3, 3] for q in self.Q])
        self.h = np.linalg.norm(P - P[0], axis=1)
        self.keep, self.away = float(keep), away

    def locate(self, q):
        """(điểm trên ray gần q nhất, hướng khớp đi lên đã chuẩn hoá, khoảng cách tới đầu thấp), hoặc None khi q không ở trên ray."""
        A, D = self.Q[:-1], np.diff(self.Q, axis=0)
        L2 = np.maximum(np.sum(D * D, axis=1), 1e-18)
        u = np.clip(np.sum((q - A) * D, axis=1) / L2, 0.0, 1.0)
        X = A + u[:, None] * D
        i = int(np.argmin(np.sum((X - q) ** 2, axis=1)))
        if np.max(np.abs(X[i] - q)) > self.OFF:
            return None
        return X[i], D[i] / math.sqrt(L2[i]), float(self.h[i] + u[i] * (self.h[i + 1] - self.h[i]))


class OnlineTracker:
    """Bám đường trong không gian khớp, mỗi lần gọi step() là MỘT chu kỳ thời gian thực.

    static_fn(q) -> [kin.Proximity] (vật cản tĩnh + tự va chạm, hệ base);
    dyn_fn(q, t_eval) -> [DynProximity] (vật cản động dự đoán tới t_eval).
    Trạng thái: "run" | "wait" (kẹt vì vật cản động ở gần, chờ nó đi qua) | "blocked" (kẹt thật, cần lập lại đường)
    | "done"."""

    def __init__(self, path, params: OnlineParams | None = None, static_fn=None, dyn_fn=None,
                 secondary: kin.NullWeights | None = None, q0=None, qd0=None, boxes_fn=None, rail: Rail | None = None):
        self.p = params or OnlineParams()
        self.static_fn, self.dyn_fn, self.secondary = static_fn, dyn_fn, secondary
        self.q = np.asarray(q0 if q0 is not None else path[0], float).copy()
        self.qd = np.zeros(kin.N) if qd0 is None else np.asarray(qd0, float).copy()
        self.set_path(path)
        self.k = 0
        self.rail, self._pull, self._pull_clear = rail, False, 0       # _pull: đang rút dọc ray
        self._rush = False                                # đang rút gấp
        self.fleeing = False                              # chu kỳ trước đang né tự do
        self._fast = False                                # đang coi vật cản động ở gần là nhanh (_fast_near)
        self.state = "run"
        self._esc, self._rows = None, None
        self.boxes_fn = boxes_fn                          # (các mốc thời gian) -> hộp vật cản động dự đoán; None: không chọn hướng né trước
        self.escape = None if boxes_fn is None else EscapePlanner(self.p.cbf.qd_scale * self.p.cbf.qd_max, self.p.a_max,
                                                                          a_soft=self.p.a_soft, t_jerk=self.p.t_jerk)
        self.smooth = Smoother(self.p.a_max / self.p.t_jerk, self.p.dt) if self.p.t_jerk > 0 else None
        self.sec_w = 0.0                                  # trọng số mục tiêu phụ, 0..1
        self.planes = []
        self.reach = self.p.cbf.d_act                     # m: static_fn nên trả về các cặp gần hơn mức này
        self.stats = {"d_dyn_min": math.inf, "d_static_min": math.inf, "slack_max": 0.0, "n_ssm_active": 0,
                      "n_dyn_active": 0, "t_wait": 0.0, "dev_max": 0.0, "t_step_max": 0.0, "t_step_sum": 0.0,
                      "v_allow_min": math.inf, "pair_dyn": "", "pair_static": "", "a_cmd": np.zeros(kin.N)}

    def set_path(self, path):
        P = np.asarray(path, float)
        if np.max(np.abs(P[0] - self.q)) > 1e-6:          # đường mới luôn bắt đầu từ tư thế hiện tại
            P = np.vstack([self.q, P])
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        keep = np.concatenate([[True], seg > 1e-9])
        self.P, self.seg = P[keep], seg[seg > 1e-9]
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg)])
        self.L = float(self.cum[-1])
        self.q_end = self.P[-1].copy()
        self.s = 0.0
        self.t_run = 0.0
        self.best, self.t_best = math.inf, 0.0
        self.t_wait = 0.0
        self.state = "run"

    def _arc(self, q):
        """Quãng đường (theo cum) của điểm trên đường gần q nhất."""
        if len(self.seg) == 0:
            return 0.0
        A, D = self.P[:-1], np.diff(self.P, axis=0)
        u = np.clip(np.sum((q - A) * D, axis=1) / self.seg ** 2, 0.0, 1.0)
        i = int(np.argmin(np.sum((A + u[:, None] * D - q) ** 2, axis=1)))
        return float(self.cum[i] + u[i] * self.seg[i])

    def _ref(self, sv):
        if len(self.seg) == 0:
            return self.q_end.copy(), np.zeros(kin.N)
        i = int(np.clip(np.searchsorted(self.cum, sv, side="right") - 1, 0, len(self.seg) - 1))
        u = (sv - self.cum[i]) / self.seg[i]
        t = (self.P[i + 1] - self.P[i]) / self.seg[i]
        # đổi hướng dần quanh hai đỉnh của đoạn: hướng nhảy bậc ở mỗi đỉnh làm vận tốc khớp đi bậc thang (~30 lần/s với
        # đường thẳng 80 điểm)
        w = min(self.p.w_blend, 0.5 * self.seg[i])
        a, b = sv - self.cum[i], self.cum[i + 1] - sv
        if w > 0 and a < w and i > 0:
            f, t2 = 0.5 * (1.0 - max(a, 0.0) / w), (self.P[i] - self.P[i - 1]) / self.seg[i - 1]
            t = (1 - f) * t + f * t2
        elif w > 0 and b < w and i + 1 < len(self.seg):
            f, t2 = 0.5 * (1.0 - max(b, 0.0) / w), (self.P[i + 2] - self.P[i + 1]) / self.seg[i + 1]
            t = (1 - f) * t + f * t2
        return self.P[i] + min(max(u, 0.0), 1.0) * (self.P[i + 1] - self.P[i]), t

    def resync(self, q, qd=None):
        """Đặt lại trạng thái lệnh (vd. tầng giám sát đã ghi đè điểm đặt): q = điểm robot thật sự nhận."""
        self.q = np.asarray(q, float).copy()
        self.qd = np.zeros(kin.N) if qd is None else np.asarray(qd, float).copy()

    def _fast_near(self, pd):
        """Có vật nhanh ở gần không. Vận tốc camera đo có nhiễu: bộ bám của obstacle_detector báo vật 0.10 m/s lên tới 0.17 m/s ở vài khung đầu, trước
        31/12/2026 thế là đủ để né bằng chế độ gấp (giật 1140 °/s³ thay vì 456). Bật khi |v| - nửa độ lệch chuẩn vượt v_fast (vật 0.1 m/s: không bao
        giờ; vật 0.2 m/s: 87 % số khung ở 9.4 Hz, 98 % ở 30 Hz), chỉ tắt khi rõ ràng chậm hơn hẳn."""
        v = [(float(np.linalg.norm(x.v_o)), x.v_std) for x in pd if x.moving and x.v_o is not None]
        self._fast = any(s - 0.5 * std > self.p.v_fast for s, std in v) or (self._fast and any(s > 0.8 * self.p.v_fast for s, _ in v))
        return self._fast

    def _set_pace(self, fast):
        """Vật nhanh ở gần: cho phép gia tốc và độ giật lớn hơn. Vật chậm: êm."""
        p = self.p
        tj = p.t_jerk_fast if fast else p.t_jerk
        self.smooth.j = p.a_max / tj
        if self.escape is not None:
            self.escape.set_pace(p.a_soft_fast if fast else p.a_soft, tj)

    def _escape(self, q, t, v_ref):
        if self.escape is None:
            return None
        if self.k % ESCAPE_EVERY:                          # chọn hướng 33 lần/s là đủ; giữa hai lần dùng lại kết quả
            return self._esc
        self._esc = self._choose_escape(q, t, v_ref)
        return self._esc

    def _rail_ref(self, q, t, v_ref):
        """Đang trong khoảng chỉ được đi dọc ray: (vận tốc tham chiếu, có đang rút không). None: né tự do được."""
        at = None if self.rail is None else self.rail.locate(q)
        if at is None or at[2] >= self.rail.keep:
            self._pull = False
            return None
        if self.escape is None:
            return v_ref, False
        x, up, _h = at
        if self.k % ESCAPE_EVERY == 0:
            boxes = self.boxes_fn(t + HORIZON)
            d, soon = self.escape.idle_distance(q, self.qd, v_ref, boxes) if boxes else (math.inf, math.inf)
            near = d < (D_OK if self._pull else D_ON)
            self._rush = soon < D_HURRY or (self._pull and self._rush)          # đã gấp thì gấp tới hết lượt rút
            self._pull_clear = 0 if near else self._pull_clear + 1
            self._pull = near or (self._pull and self._pull_clear < CLEAR_N)
        if not self._pull:
            return v_ref, False
        v = up * (RAIL_SPEED if self._rush else RAIL_CALM) / float(np.max(np.abs(up) / (self.p.cbf.qd_scale * self.p.cbf.qd_max)))
        return v + self.p.k_q * (x - q), True

    def _choose_escape(self, q, t, v_ref):
        boxes = self.boxes_fn(t + HORIZON)
        if not boxes:
            self.escape.reset()
            return None
        c = self.p.cbf
        st = None if self.static_fn is None else (lambda x: min((r.d for r in self.static_fn(x)), default=c.d_act))
        return self.escape.step(q, self.qd, boxes, st, v_ref, self.q_end, self._rows)

    def step(self, t_now, speed_scale=1.0, hold=False, calm=False):
        """Một chu kỳ: trả về (q lệnh kế tiếp, info). hold=True: tầng giám sát đang dừng bảo vệ — không tiến dọc đường,
        chỉ giữ an toàn (vẫn né nếu vật cản lao tới). calm: hold vì đang chờ vật đi qua, không gấp nên dừng êm."""
        p = self.p
        t0 = time.perf_counter()
        dt = p.dt
        q = self.q
        F = kin.fk_frames(q)
        ps = self.static_fn(q) if self.static_fn else []
        pd = self.dyn_fn(q, t_now + p.cbf.tau) if self.dyn_fn else []
        st = self.stats
        for x in ps:
            if not x.is_self and x.k > 0 and x.d < st["d_static_min"]:
                st["d_static_min"], st["pair_static"] = x.d, x.name
        dyn_near = False
        for x in pd:
            if x.d < st["d_dyn_min"]:
                st["d_dyn_min"], st["pair_dyn"] = x.d, x.name
            if x.d < p.d_act_dyn:
                dyn_near = True
        q_r, tan = self._ref(self.s)
        e = q_r - q
        en = float(np.linalg.norm(e))
        st["dev_max"] = max(st["dev_max"], float(np.max(np.abs(e))))
        # tiến dọc đường
        if en <= p.e_lag:
            sigma = 1.0
        elif en <= p.e_max:
            sigma = 1.0 - (1.0 - p.sigma_min) * (en - p.e_lag) / (p.e_max - p.e_lag)
        else:
            sigma = 0.0
        sc = 0.0 if hold else max(min(speed_scale, 1.0), 0.0)
        v_nom = p.v_path * sc * path_speed(self.t_run + dt, self.L - self.s, p)
        sd = v_nom * sigma if self.s < self.L else 0.0
        s_old = self.s
        self.s = min(self.L, self.s + sd * dt)
        if not hold:
            self.t_run += dt
        self.planes = update_planes(self.planes, ps, F, self.k, dt, p.cbf)
        v_ref = tan * sd + p.k_q * e * (0.0 if hold else 1.0)
        over = float(np.max(np.abs(v_ref) / (p.v_rejoin * p.cbf.qd_scale * p.cbf.qd_max)))
        if over > 1.0:                                    # đang ở xa đường (vừa né xong): quay lại vừa phải, các khớp cùng tới
            v_ref = v_ref / over
        a_lim = p.a_max if hold and not calm else np.minimum(p.a_soft, p.a_max)
        if self.smooth is not None:
            self._set_pace((self._pull and self._rush) or self._fast_near(pd))
        on_rail = self._rail_ref(q, t_now + p.cbf.tau, v_ref)
        if on_rail is not None:
            pd = []                                       # ràng buộc với vật động đẩy ngang: ở đây chỉ rút dọc ray, không né ngang
        esc = self._escape(q, t_now + p.cbf.tau, None if hold else v_ref) if on_rail is None else None
        self.fleeing = esc is not None
        if on_rail is not None and on_rail[1]:
            v_ref, a_lim = on_rail[0], p.a_max if self._rush else np.minimum(p.a_soft, p.a_max)
            self.s = s_old if self.rail.away < 0 else max(s_old, self._arc(q))      # đang rút lên theo đúng chiều đường: điểm bám đi cùng robot
            st["n_rail"] = st.get("n_rail", 0) + 1
        if esc is not None:                               # vật sắp tới chỗ này: đi theo hướng né đã chọn, tạm bỏ đường
            self.s, v_ref, a_lim = s_old, esc[1], esc[2]
            st["n_escape"] = st.get("n_escape", 0) + 1
            st["escape"] = esc[0]
        # Mục tiêu phụ (tránh các khâu sát nhau, giới hạn khớp, kỳ dị) CHỈ khi đang né vật cản động: lúc đó robot rời đường đã
        # lập nên cần nó. Bình thường đường đã được tối ưu lúc lập. Trước 24/12 nó luôn bật và tắt đột ngột khi hết đường: ở tư
        # thế gắp (ngón kẹp cách đế 27 mm) nó đẩy J2 tới 4.5 °/s, robot giật mạnh ở cuối đoạn hạ, đầu đoạn nhấc, và đầu công
        # cụ lệch khỏi đường thẳng ~3 mm.
        want = 1.0 if (dyn_near and not hold and self.s < self.L) else 0.0
        dw = dt / max(p.sec_ramp_s, dt)
        self.sec_w = min(want, self.sec_w + dw) if want > self.sec_w else max(want, self.sec_w - dw)
        if self.secondary is not None and self.sec_w > 0.0:
            g = p.sec_gain * kin.null_gradient(q, F, self.secondary, [x for x in ps if x.is_self and x.d < p.cbf.d_act])
            gn = float(np.linalg.norm(g))
            if gn > p.sec_cap:
                g *= p.sec_cap / gn
            v_ref = v_ref + self.sec_w * g
        if self.smooth is not None:
            v_ref = self.smooth.step(self.qd, np.clip(v_ref, *velocity_bounds(q, dt, p.cbf, acc=SOFT_LIMIT_ACC * p.a_max)), a_lim,
                                     together=on_rail is not None)
        qd, info = online_qp(q, self.qd, v_ref, ps, pd, p, self.planes, F=F, qdd_prev=None if self.smooth is None else self.smooth.a,
                             jerk=None if self.smooth is None else self.smooth.j)
        self._rows = info["dyn_rows"]
        q_new = np.clip(q + dt * qd, kin.Q_MIN, kin.Q_MAX)
        qd_new = (q_new - q) / dt
        st["a_cmd"] = np.maximum(st["a_cmd"], np.abs(qd_new - self.qd) / dt)       # rad/s²: lệnh giật thì số này lớn
        if self.smooth is not None:
            self.smooth.accept((qd_new - self.qd) / dt)
        self.qd = qd_new
        self.q = q_new
        v2 = max(float(np.sum((kin.jacobian(F, upto=k, point=F[-1 if k == kin.N else k + 1][:3, 3])[:3] @ qd_new) ** 2)) for k in (3, 5, kin.N))
        c = p.cbf
        self.reach = min(REACH_MAX, c.d_act + max(0.0, v2 - (c.alpha_eff * (c.d_act - c.d_safe)) ** 2) / (2.0 * REACH_ACC))
        self.k += 1
        # tới đích? (vẫn chạy QP mỗi chu kỳ: đang giữ ở đích mà vật cản lao tới thì robot vẫn né, rồi quay về)
        if self.s >= self.L - 1e-9 and float(np.max(np.abs(self.q_end - q_new))) < p.tol \
                and float(np.max(np.abs(self.qd))) < 0.05:
            self.state = "done"
            info.update(state="done", s=1.0, t_step=time.perf_counter() - t0, dev=en)
            return self.q.copy(), info
        if self.state == "done":
            self.state = "run"
        # kẹt?
        rem = (self.L - self.s) + en
        if rem < self.best - 1e-4:
            self.best, self.t_best = rem, t_now
            if self.state == "wait":
                self.state = "run"
        elif not hold and t_now - self.t_best > p.stuck_s:
            if dyn_near:
                self.state = "wait"
                self.t_wait += dt
                st["t_wait"] += dt
                if self.t_wait > p.wait_s:
                    self.state = "blocked"
                    info["reason"] = "vật cản động đứng chắn quá lâu"
            else:                                         # vật vừa đi khỏi cũng vào đây: đứng chờ đủ xa rồi lập lại đường (ClearWait). Quay lại đường ngay thì
                #                                           lao vào vật còn ở gần: thử 28/12, chạm 2/40 ca ở 0.3 m/s thay vì 1/40
                self.state = "blocked"
                info["reason"] = _stuck_reason(q, info["n_active"])
        st["slack_max"] = max(st["slack_max"], info["slack"])
        st["slack_static_max"] = max(st.get("slack_static_max", 0.0), info["slack_static"])
        st["n_ssm_active"] += info["n_active_ssm"] > 0
        st["n_dyn_active"] += info["n_active_dyn"] > 0
        if info["v_allow"] is not None:
            st["v_allow_min"] = min(st["v_allow_min"], info["v_allow"])
        t_step = time.perf_counter() - t0
        st["t_step_max"] = max(st["t_step_max"], t_step)
        st["t_step_sum"] += t_step
        info.update(state=self.state, s=self.s / max(self.L, 1e-9), t_step=t_step, dev=en)
        return self.q.copy(), info


def simulate(tracker: OnlineTracker, t_max=30.0, plant_tau=0.0, on_step=None):
    """Chạy vòng kín trên mô hình (không ROS): robot bám lệnh với trễ bậc nhất plant_tau. Trả về (Q lệnh, Q thật, info)."""
    dt = tracker.p.dt
    q_real = tracker.q.copy()
    Qc, Qr, infos = [], [], []
    t = 0.0
    while t < t_max and tracker.state not in ("done", "blocked"):
        qc, info = tracker.step(t)
        if plant_tau > 0:
            q_real = q_real + (qc - q_real) * min(1.0, dt / plant_tau)
        else:
            q_real = qc
        Qc.append(qc)
        Qr.append(q_real.copy())
        infos.append(info)
        if on_step:
            on_step(t, qc, q_real, info)
        t += dt
    return np.array(Qc), np.array(Qr), infos
