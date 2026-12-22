"""Giờ MCU -> giờ máy tính, và ghép số đọc các khớp về CÙNG MỘT thời điểm (firmware >= v0.30). Thuần Python, không ROS, không UART.

Vì sao cần: MCU đọc 6 driver lần lượt qua CAN, nên vị trí trong một gói telemetry cũ 0-50 ms và mỗi khớp cũ một khác. Trước đây
bridge đóng dấu /joint_states bằng giờ NHẬN, coi như mọi khớp vừa được đo: ở 40 °/s, 50 ms là 2°."""
from __future__ import annotations

from collections import deque
from typing import List, Optional, Sequence, Tuple

WRAP = 1 << 32
AGE_SAT = 255                # telemetry: tuổi từ 255 ms trở lên, hoặc chưa có số đọc
STALE_MS = 150               # khớp cũ hơn mức này không được kéo thời điểm chung lùi theo


class McuClock:
    """offset = giờ máy tính - giờ MCU. Mỗi gói cho một ước lượng = độ lệch thật + thời gian truyền (>= 0, dao động vì USB / hệ
    điều hành), nên lấy NHỎ NHẤT trong WINDOW_S gần nhất; cửa sổ trượt để theo kịp sai khác hai thạch anh."""
    WINDOW_S = 3.0

    def __init__(self, wire_s: float = 0.0):
        self.wire_s = wire_s                     # thời gian truyền chắc chắn có (độ dài khung / baud)
        self._reset()

    def _reset(self):
        self._last = None                        # tick thô gần nhất
        self._ms = 0                             # tick đã nối qua chỗ quay vòng
        self._q = deque()                        # (giờ nhận, ước lượng) tăng dần theo ước lượng

    def update(self, t_rx: float, tick_ms: int) -> int:
        """Một gói telemetry vừa nhận. Trả về giờ MCU không quay vòng (ms)."""
        if self._last is not None:
            d = (tick_ms - self._last) % WRAP
            if d >= WRAP // 2:                   # đi lùi: MCU vừa khởi động lại
                self._reset()
            else:
                self._ms += d
        if self._last is None:
            self._ms = tick_ms
        self._last = tick_ms
        est = t_rx - self.wire_s - self._ms / 1000.0
        while self._q and self._q[-1][1] >= est:
            self._q.pop()
        self._q.append((t_rx, est))
        while self._q[0][0] < t_rx - self.WINDOW_S:
            self._q.popleft()
        return self._ms

    def to_pc(self, mcu_ms: float) -> float:
        if not self._q:
            raise ValueError("chưa có gói telemetry nào")
        return self._q[0][1] + mcu_ms / 1000.0


class JointAligner:
    """Mỗi khớp giữ vài số đọc gần nhất kèm thời điểm đo; snapshot() nội suy cả 6 khớp về thời điểm muộn nhất mà MỌI khớp đều đã
    có số đọc. Chỉ nội suy, không ngoại suy."""

    def __init__(self, n: int = 6, keep: int = 6):
        self.h = [deque(maxlen=keep) for _ in range(n)]

    def feed(self, now_ms: int, q: Sequence[float], age_ms: Sequence[int]):
        self.now = now_ms
        for h, qi, a in zip(self.h, q, age_ms):
            if a >= AGE_SAT:
                continue
            t = now_ms - a
            if h and t < h[-1][0] - 1000:        # MCU khởi động lại
                h.clear()
            if not h or t > h[-1][0]:
                h.append((t, float(qi)))

    def snapshot(self) -> Optional[Tuple[int, List[float]]]:
        if any(not h for h in self.h):
            return None
        fresh = [h[-1][0] for h in self.h if self.now - h[-1][0] <= STALE_MS]
        t = min(fresh) if fresh else max(h[-1][0] for h in self.h)
        return t, [self._at(h, t) for h in self.h]

    @staticmethod
    def _at(h, t):
        if t >= h[-1][0]:
            return h[-1][1]
        for (t0, q0), (t1, q1) in zip(reversed(list(h)[:-1]), reversed(list(h)[1:])):
            if t0 <= t:
                return q0 + (q1 - q0) * (t - t0) / (t1 - t0)
        return h[0][1]

    def velocity(self) -> List[float]:
        """Đơn vị/giây, từ hai số đọc gần nhất của TỪNG khớp (chia cho khoảng thời gian thật giữa hai lần đo)."""
        out = []
        for h in self.h:
            ok = len(h) >= 2 and self.now - h[-1][0] <= STALE_MS and h[-1][0] - h[-2][0] <= 2 * STALE_MS
            out.append((h[-1][1] - h[-2][1]) / (h[-1][0] - h[-2][0]) * 1000.0 if ok else 0.0)
        return out
