"""Luật thời gian của quỹ đạo khớp mà move_pose gửi đi: hình thang theo độ dài đường (time_law), giãn ra ở chỗ cong (run_law).
Phần giãn dùng chung với bridge nằm ở timing.py. Không phụ thuộc ROS."""
from __future__ import annotations

import math

import numpy as np

from robot7dof_bridge import timing
from robot7dof_bridge.arm_const import AMAX, VMAX


MIN_STEP = math.radians(0.02)      # hai điểm liền nhau gần hơn mức này (mọi khớp) thì bỏ bớt


def drop_close(qs):
    """Bỏ các điểm gần trùng nhau, giữ điểm đầu và cuối; đường lệch không quá MIN_STEP.
    Đường thẳng CBF-QP khởi hành rất chậm nên các điểm đầu cách nhau chỉ phần nghìn độ. Đứng ngay sau quãng lấy rơ J1 (bước 0.3°),
    chúng làm gia tốc tính bằng sai phân thành gai: bridge nội suy vọt lố (J6 đi 4.5° rồi quay lại 1.5°) và giãn đoạn 2.4 s thành 10 s."""
    qs = np.asarray(qs, float)
    keep = [0]
    for i in range(1, len(qs) - 1):
        if np.max(np.abs(qs[i] - qs[keep[-1]])) >= MIN_STEP:
            keep.append(i)
    if len(qs) > 1:
        if len(keep) > 1 and np.max(np.abs(qs[-1] - qs[keep[-1]])) < MIN_STEP:
            keep.pop()
        keep.append(len(qs) - 1)
    return qs[keep]


def time_law(qs, speed):
    """Luật thời gian hình thang theo tham số đường của exec_joint_path: (ts, v, a) cho các điểm qs (N×7, rad).
    Tách riêng để công cụ đo (planner_bench) ước lượng thời gian chạy mà không gửi quỹ đạo."""
    qs = np.asarray(qs, float)
    vmax, amax = VMAX, AMAX
    sp = min(max(speed, 0.02), 1.0)
    seg = np.max(np.abs(np.diff(qs, axis=0)) / vmax, axis=1)       # độ dài đoạn tính bằng "giây ở 100 % tốc độ"
    p = np.concatenate([[0.0], np.cumsum(seg)])
    D = max(p[-1], 1e-9)
    v_s, a_s = sp, sp * float(np.min(amax / vmax))                  # vận tốc, gia tốc theo tham số p
    t_acc = v_s / a_s
    if D < v_s * t_acc:                                             # không kịp đạt vận tốc đỉnh: tam giác
        t_acc = math.sqrt(D / a_s)
        v_s = a_s * t_acc
        T = 2 * t_acc
    else:
        T = 2 * t_acc + (D - v_s * t_acc) / v_s

    # t(p) viết thẳng công thức. Trước 24/12 tra ngược bảng 4001 điểm rồi ép các điểm cách nhau >= 1 ms bằng cách đẩy lùi từng điểm:
    # chỗ đường có hàng trăm điểm rất sát nhau thì thời gian bị đẩy trễ dần rồi phải "đuổi kịp" trong vài ms -> gai vận tốc gấp
    # nhiều lần giới hạn (S03: J7 494 °/s), bridge lấy đỉnh đó làm giới hạn và nén cả đoạn đi.
    p1 = 0.5 * a_s * t_acc ** 2
    ts = np.where(p < p1, np.sqrt(2.0 * p / a_s),
                  np.where(p > D - p1, T - np.sqrt(np.maximum(2.0 * (D - p) / a_s, 0.0)), t_acc + (p - p1) / v_s))
    ts[0], ts[-1] = 0.0, max(T, 0.2)
    dt = np.diff(ts)
    if np.any(dt < 1e-6):                                            # điểm trùng nhau: giãn 1 µs, các điểm sau dời theo
        ts = np.concatenate([[0.0], np.cumsum(np.maximum(dt, 1e-6))])
    v = np.gradient(qs, ts, axis=0)
    v[0] = v[-1] = 0.0
    a = np.gradient(v, ts, axis=0)
    a[0] = a[-1] = 0.0
    return ts, v, a


def run_law(qs, speed):
    """Luật thời gian thật sự gửi đi: hình thang của time_law, giãn ra ở chỗ cong để không khớp nào phải tăng tốc quá sức driver."""
    qs = np.asarray(qs, float)
    ts, v, a = time_law(qs, speed)
    t2, _ = timing.slow_corners(ts, np.degrees(qs))
    if t2[-1] <= ts[-1] * (1.0 + 1e-9):
        return ts, v, a
    v = np.gradient(qs, t2, axis=0)
    v[0] = v[-1] = 0.0
    a = np.gradient(v, t2, axis=0)
    a[0] = a[-1] = 0.0
    return t2, v, a
