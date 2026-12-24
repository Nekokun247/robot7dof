"""Luật thời gian biết hãm ở chỗ cong (25/12/2026). Không phụ thuộc ROS; dùng chung cho move_pose và robot_bridge.

Vì sao: robot thật ngày 25/12, S01: 4/15 đoạn đi xa của ompl+cbf lệch khỏi đường lệnh 8–25 mm (J3 tới 4.9°), lớn hơn cả biên an toàn
10 mm. Luật hình thang của move_pose không nhìn độ cong, còn luật "thời gian MoveIt + lọc FIR" của bridge không có trần gia tốc: ở chỗ gấp nó
đòi 2–3 lần gia tốc mà driver được phép (bảng khớp x driver_acc_factor), khớp tụt lại rồi đuổi theo.
Cách làm: tính gia tốc của ĐÚNG tín hiệu sẽ gửi (sau FIR); chỗ nào vượt trần thì giãn thời gian quanh chỗ đó, lặp tới khi hết."""
from __future__ import annotations

import numpy as np

try:
    from robot7dof_bridge import robot_const as rc
except ImportError:                                  # chạy thẳng từ thư mục gói (công cụ dòng lệnh)
    import robot_const as rc

ACC_TABLE = np.array([*rc.ACC_DPS2, 360.0])          # °/s²: J1..J6 bảng khớp firmware, J7 servo (như trajectory.DEFAULT_AMAX)
ACC_USE = 0.65                                       # quỹ đạo chỉ đòi chừng này x bảng; driver đặt 1.5 x đỉnh (ACC_MARGIN), nên còn vừa trần
FIR_W, DT = 0.2, 0.02                                # s: như fir_width_ms và dt_ms của bridge.yaml


def acc_ratio(q_deg, dt=DT):
    """max_j |q̈_j| / bảng tại từng mẫu của quỹ đạo cách đều dt."""
    q = np.asarray(q_deg, float)
    r = np.zeros(len(q))
    if len(q) > 2:
        r[1:-1] = (np.abs(q[2:] - 2 * q[1:-1] + q[:-2]) / dt ** 2 / ACC_TABLE[:q.shape[1]]).max(axis=1)
    return r


def _after_fir(ts, q_deg, w, dt):
    tt = np.arange(0.0, ts[-1] + dt, dt)
    Q = np.stack([np.interp(tt, ts, q_deg[:, j]) for j in range(q_deg.shape[1])], axis=1)
    m = max(int(round(w / dt)), 1)
    k = np.convolve(np.ones(m) / m, np.ones(m) / m)               # 2m − 1 mẫu, tâm ở giữa
    P = np.vstack([np.repeat(Q[:1], 2 * m, 0), Q, np.repeat(Q[-1:], 2 * m, 0)])      # hai đầu đứng yên, đủ dài cho mode="valid"
    S = np.stack([np.convolve(P[:, j], k, mode="valid") for j in range(P.shape[1])], axis=1)
    return (np.arange(len(S)) - m - 1) * dt, S


def slow_corners(ts, q_deg, cap=ACC_USE, w=FIR_W, dt=DT, spread=0.25, n_iter=15):
    """Giãn thời gian quanh chỗ mà quỹ đạo (sau FIR 2 x w) đòi gia tốc > cap x bảng. Đường đi không đổi. Trả về (ts mới, tỉ số còn lại)."""
    ts, q = np.asarray(ts, float).copy(), np.asarray(q_deg, float)
    h = int(round(spread / dt))
    ker = np.hanning(2 * h + 3)[1:-1]
    r_max = 0.0
    for _ in range(n_iter):
        t, S = _after_fir(ts, q, w, dt)
        r = acc_ratio(S, dt)
        r_max = float(r.max())
        if r_max <= cap * 1.02:
            break
        ex = np.pad(np.sqrt(np.maximum(r / cap, 1.0)) - 1.0, h)
        lam = 1.0 + np.max([ker[s] * ex[s:s + len(r)] for s in range(2 * h + 1)], axis=0)
        ts = np.r_[0.0, np.cumsum(np.diff(ts) * np.interp((ts[1:] + ts[:-1]) / 2, t, lam))]
    return ts, r_max


def stretch_to_cap(qs_deg, dt=DT, cap=1.0):
    """Lưới an toàn ở bridge: quỹ đạo cách đều dt còn vượt cap x bảng thì kéo dài đều cả đoạn. Trả về (qs, hệ số kéo dài)."""
    qs = np.asarray(qs_deg, float)
    f = 1.0
    for _ in range(4):
        r = float(acc_ratio(qs, dt).max(initial=0.0))
        if r <= cap * 1.001:
            break
        n = int(np.ceil((len(qs) - 1) * np.sqrt(r / cap) * 1.01)) + 1
        f *= (n - 1) / (len(qs) - 1)
        u, u0 = np.linspace(0.0, 1.0, n), np.linspace(0.0, 1.0, len(qs))
        qs = np.stack([np.interp(u, u0, qs[:, j]) for j in range(qs.shape[1])], axis=1)
    return qs, f
