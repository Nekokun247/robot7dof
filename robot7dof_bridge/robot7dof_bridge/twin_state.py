"""Số liệu theo dõi cho bản sao số, gửi Unity qua /twin/state (không phụ thuộc ROS, hmi_monitor gọi).

Chỉ để HIỂN THỊ và GHI LẠI, không ra lệnh cho robot:
  Safety    có thấy vật động không, chức năng né vật động có đang bật không, robot có bị giảm tốc hay dừng vì nó không.
  tcp_pose() tư thế đầu công cụ theo góc khớp đo.
  moving()  vật cản đang chuyển động, vị trí dự đoán tới lúc gửi.
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.safety import REDUCED, STOP, SSMConfig

class OnlineCommand:
    """Điểm lệnh MCU đang phát trong phiên trực tuyến: điểm vừa gửi còn nằm sau `lead` điểm nữa trong hàng đợi của MCU."""

    def __init__(self):
        self.q = deque(maxlen=64)

    def push(self, d):
        """dict /robot/servo_state -> (t, q) hoặc None."""
        try:
            q, lead = np.asarray(d["q_sent"], float), int(d.get("lead", 0))
            t = float(d["t"])
        except (KeyError, TypeError, ValueError):
            return None
        if not d.get("ok") or q.shape != (7,):
            self.q.clear()
            return None
        if self.q and t - self.q[-1][0] > 0.5:           # phiên mới
            self.q.clear()
        self.q.append((t, q))
        return (t, self.q[-1 - lead][1]) if len(self.q) > lead >= 0 else None


class Safety:
    """Mức của tầng an toàn với vật cản động, giữ tối thiểu HOLD_S để mắt kịp thấy.

    Tầng này chỉ có khi pick_place chạy với --online (chạy thẳng trực tuyến hoặc chế độ lai). FK, IK, Home và chu trình không có --online
    KHÔNG giảm tốc hay né theo vật động: mức OFF, không được báo là "bình thường"."""

    ORDER = ("IDLE", "OFF", "NORMAL", "SLOW", "STOP")
    HOLD_S = 0.5
    SEEN_S = 1.0                                         # vật đi chậm: cờ chuyển động chập chờn theo nhiễu đo
    FRESH_S = 0.3

    def __init__(self):
        self.servo, self.t_servo = {}, -1e9
        self.scale, self.running = 1.0, False
        self.level, self.pct, self.t_level, self.t_moving = "IDLE", 100, -1e9, -1e9

    def on_servo(self, d, t):
        self.servo, self.t_servo = d, t
        self.scale = 1.0                                 # đã chuyển sang trực tuyến: quỹ đạo nạp trước, cùng hệ số tốc độ của nó, không còn

    def on_new_path(self):
        """Quỹ đạo nạp trước mới luôn bắt đầu ở tốc độ đầy đủ; bộ điều khiển không gửi lại hệ số 1 nên phải tự xoá hệ số cũ."""
        self.scale = 1.0

    def on_scale(self, d):
        try:
            self.scale = min(1.0, max(0.0, float(d["permille"]) / 1000.0))
        except (KeyError, TypeError, ValueError):
            pass

    def on_info(self, state):
        run = state in ("RUN", "SIM")
        if not run:
            self.scale = 1.0                             # hệ số tốc độ chỉ có nghĩa với quỹ đạo đang chạy
        self.running = run

    def _now(self, t):
        if t - self.t_servo < self.FRESH_S:
            m, over = self.servo.get("mode"), bool(self.servo.get("override"))
            if self.servo.get("err") and m == "stop" and not self.servo.get("ok"):
                return "IDLE", 100                       # người vận hành đã dừng: không phải tầng an toàn
            if m == STOP:
                return "STOP", 0
            if m == REDUCED or over:
                return "SLOW", self._pct()
            return "NORMAL", 100
        if not self.running:
            return "IDLE", 100
        if self.scale <= 0.01:
            return "STOP", 0
        return ("SLOW", round(100 * self.scale)) if self.scale < 0.99 else ("NORMAL", 100)

    def _pct(self):
        """Tốc độ còn được phép so với giới hạn của robot; -1 khi bridge không gửi."""
        v = self.servo.get("v_allow")
        return -1 if v is None else round(100 * min(1.0, max(0.0, float(v)) / SSMConfig.v_robot_max))

    def state(self, t, guard=False, moving=False, seen=False):
        """guard: chu trình đang chạy có bật né vật động. moving: đang thấy vật động. seen: luồng vật cản còn mới (nếu không thì không kết luận được)."""
        lv, pct = self._now(t)
        online = t - self.t_servo < self.FRESH_S
        if lv == "NORMAL" and not (guard or online):
            lv = "OFF"
        if moving:
            self.t_moving = t
        o = self.ORDER.index
        if o(lv) >= o(self.level) or t - self.t_level > self.HOLD_S:
            if lv != self.level or o(lv) >= o(self.level):
                self.t_level = t
            self.level, self.pct = lv, pct
        return dict(level=self.level, pct=self.pct, online=online, moving=t - self.t_moving < self.SEEN_S, seen=bool(seen))


def tcp_pose(q, T_wb):
    """[x, y, z (mm), roll, pitch, yaw (độ)] của tool_link trong world, tính từ góc khớp ĐO bằng đúng mô hình động học mà robot dùng.
    Unity hiện số này; lấy từ mô hình 3D thì lẫn sai số của bộ giải vật lý."""
    T = np.asarray(T_wb, float) @ kin.fk_frames(np.asarray(q, float))[-1]
    R = T[:3, :3]
    rpy = (math.atan2(R[2, 1], R[2, 2]), math.asin(min(1.0, max(-1.0, -R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))
    return [round(1000.0 * float(v), 2) for v in T[:3, 3]] + [round(math.degrees(v), 2) for v in rpy]


def moving(obstacles, t):
    """Vật cản đang chuyển động: tâm (m, world) dự đoán tới t, kích thước thật (chưa nới)."""
    out = []
    for o in obstacles:
        if not o.moving:
            continue
        out.append(dict(id=str(o.oid), c=[round(float(v), 4) for v in o.center_at(t)], s=[round(float(v), 4) for v in o.size],
                        yaw=round(math.degrees(o.yaw), 1), v=[round(float(v), 3) for v in o.vel], human=o.motion in ("entering", "human")))
    return out
