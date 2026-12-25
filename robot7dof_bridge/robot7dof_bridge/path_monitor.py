"""Các phép tính của tầng giám sát lúc đang chạy một quỹ đạo nạp trước. Không phụ thuộc ROS.

MovePose._execute dùng chúng để trả lời, mỗi khi Planning Scene đổi: robot đang ở đâu trên đường, phần đường CÒN LẠI có còn an toàn không."""
from __future__ import annotations

import math

import numpy as np

from robot7dof_bridge.cbf_qp import QD_MAX

_W = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.3])     # J7 (servo) đọc về nhiễu ±1°: giảm trọng số khi so tư thế
_TIE = math.radians(0.3)                                # các điểm gần như nhau: lấy điểm SỚM nhất (kiểm dư, không kiểm thiếu)
_SLACK = math.radians(3.0)                              # đi xa hơn mức vận tốc tối đa cho phép chừng này (tin /joint_states tới dồn)


class PathProgress:
    """Robot đang ở điểm nào của đường qs, suy từ góc khớp ĐO ĐƯỢC chứ không từ đồng hồ.

    Vì sao không dùng đồng hồ: quỹ đạo có thể đang phát chậm (vùng chậm, tạm dừng) hoặc bị bridge kéo dài. Trước 25/12/2026 mốc thời gian
    chạy trước robot, và đoạn đường ngay trước mặt robot (tới 50°) bị coi là đã đi qua nên không được kiểm va chạm.
    Đường có thể đi qua gần một điểm cũ hai lần, nên chỉ tìm trong cửa sổ mà robot kịp đi tới kể từ lần cập nhật trước, không bao giờ lùi."""

    def __init__(self, qs):
        self.qs = np.asarray(qs, float)
        d = np.max(np.abs(np.diff(self.qs, axis=0)), axis=1) if len(self.qs) > 1 else np.zeros(0)
        self.s = np.r_[0.0, np.cumsum(d)]               # quãng đường tính bằng khớp đi xa nhất (rad)
        self.k = 0

    def update(self, q, dt):
        """q: góc đo (rad); dt: giây từ lần gọi trước. Trả về chỉ số điểm gần robot nhất."""
        reach = self.s[self.k] + float(np.max(QD_MAX)) * max(dt, 0.0) + _SLACK
        end = int(np.searchsorted(self.s, reach, side="right"))
        d = np.max(np.abs(self.qs[self.k:max(end, self.k + 1)] - np.asarray(q, float)) * _W, axis=1)
        self.k += int(np.flatnonzero(d <= d.min() + _TIE)[0])
        return self.k

    def remaining(self, q):
        """Phần đường còn lại: tư thế đang đứng rồi các điểm chưa tới (M×7)."""
        return np.vstack([np.asarray(q, float), self.qs[self.k + 1:]])

    @property
    def fraction(self):
        return self.k / max(len(self.qs) - 1, 1)


def monitor_base(d_safe, d_plan, d_now):
    """Ngưỡng khoảng cách của tầng giám sát: min(d_s, khoảng cách của đường lúc lập, lúc bắt đầu chạy). Đường được
    phép sát hơn d_s (vd. đoạn hạ vật có d_s nới) thì không bị dừng oan vì chính khoảng cách đó."""
    return min([d for d in (d_safe, d_plan, d_now) if d is not None])


def path_invalid(collision, d_rem, base, tol=1e-3):
    """Phần đường còn lại hỏng khi va chạm, hoặc khoảng cách nhỏ nhất < base − tol (1 mm: sai số mesh / FCL)."""
    return bool(collision) or (d_rem is not None and d_rem < base - tol)
