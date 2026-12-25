"""Số liệu theo dõi cho bản sao số, gửi Unity qua /twin/state (không phụ thuộc ROS, hmi_monitor gọi).

Ba phần, chỉ để HIỂN THỊ và GHI LẠI, không ra lệnh cho robot:
  Tracking  sai lệch giữa góc LỆNH và góc ĐO tại CÙNG một thời điểm. Gồm cả độ trễ của driver nên lớn dần theo tốc độ; muốn tách phần
            trễ thì dùng twin_report (phiên ghi) hoặc track_report (báo cáo của MCU).
  Safety    robot đang chạy bình thường, bị giảm tốc hay bị dừng vì vật cản động.
  moving()  vật cản đang chuyển động, vị trí dự đoán tới lúc gửi.
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.safety import REDUCED, STOP, SSMConfig

J7 = 6                       # servo J7 đọc về nhiễu ±1° và không đọc được lúc đang chạy: không tính vào sai lệch lớn nhất


class Tracking:
    """Lệnh có dấu thời gian lúc MCU gửi xuống driver, góc đo có dấu thời gian lúc đọc encoder, nên nội suy góc đo về đúng lúc của lệnh."""

    KEEP_S = 2.0             # s góc đo giữ lại để nội suy
    MOVE_S = 0.4             # s không có điểm lệnh mới thì coi là đã hết chuyển động
    HOLD_MAX_DEG = 5.0       # đứng yên mà lệch hơn mức này: robot đã được đưa đi nơi khác bằng đường khác, đích cũ không còn nghĩa

    def __init__(self):
        self.meas = deque()                  # (t, q rad)
        self.wait = deque(maxlen=200)        # điểm lệnh chưa có góc đo đủ mới để so
        self.goal, self.t_cmd = None, -1e9
        self.err = None                      # độ, 7 khớp
        self.tcp_mm = 0.0
        self.peak = self.peak_tcp = 0.0      # lớn nhất từ lần reset_peak gần nhất

    def measured(self, t, q):
        if self.meas and t <= self.meas[-1][0]:
            return
        self.meas.append((t, np.asarray(q, float)))
        while self.meas and t - self.meas[0][0] > self.KEEP_S:
            self.meas.popleft()
        while self.wait and self.wait[0][0] <= t:
            self._compare(*self.wait.popleft())

    def commanded(self, t, q):
        q = np.asarray(q, float)
        self.goal, self.t_cmd = q, t
        if self.meas and t <= self.meas[-1][0]:
            self._compare(t, q)
        else:
            self.wait.append((t, q))

    def _at(self, t):
        prev = None
        for tm, q in reversed(self.meas):
            if tm <= t:
                return q if prev is None or prev[0] == tm else q + (prev[1] - q) * ((t - tm) / (prev[0] - tm))
            prev = (tm, q)
        return None                          # lệnh cũ hơn mọi góc đo còn giữ

    def _compare(self, t, q):
        m = self._at(t)
        if m is not None:
            self._set(q, m)
            self.peak, self.peak_tcp = max(self.peak, self.worst()[1]), max(self.peak_tcp, self.tcp_mm)

    def _set(self, q, m):
        self.err = np.degrees(q - m)
        a, b = np.array(q), np.array(m)
        a[J7] = b[J7]                        # xoay quanh trục tay kẹp, không đổi vị trí đầu công cụ
        self.tcp_mm = 1000.0 * float(np.linalg.norm(kin.fk(a)[:3, 3] - kin.fk(b)[:3, 3]))

    def worst(self):
        """(số khớp 1..6, |lệch| độ)."""
        a = np.abs(self.err[:J7])
        j = int(np.argmax(a))
        return j + 1, float(a[j])

    def reset_peak(self):
        self.peak = self.peak_tcp = 0.0

    def cancel(self):
        """Robot chuyển động theo đường khác (homing, về 0, bị giữ): đích cũ hết nghĩa."""
        self.goal = self.err = None
        self.wait.clear()

    def state(self, t):
        moving = t - self.t_cmd < self.MOVE_S
        if not moving and self.goal is not None and self.meas:
            self._set(self.goal, self.meas[-1][1])
            if self.worst()[1] > self.HOLD_MAX_DEG:
                self.cancel()
        if self.goal is None or self.err is None:
            return dict(mode="NONE", err=[0.0] * 7, joint=0, max=0.0, tcp_mm=0.0, peak=round(self.peak, 3), peak_tcp_mm=round(self.peak_tcp, 2))
        j, e = self.worst()
        return dict(mode="MOVE" if moving else "HOLD", err=[round(float(v), 3) for v in self.err], joint=j, max=round(e, 3),
                    tcp_mm=round(self.tcp_mm, 2), peak=round(self.peak, 3), peak_tcp_mm=round(self.peak_tcp, 2))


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
    """Mức của tầng an toàn với vật cản động, giữ tối thiểu HOLD_S để mắt kịp thấy."""

    ORDER = ("IDLE", "NORMAL", "SLOW", "STOP")
    HOLD_S = 0.5
    FRESH_S = 0.3

    def __init__(self):
        self.servo, self.t_servo = {}, -1e9
        self.scale, self.running = 1.0, False
        self.level, self.pct, self.t_level = "IDLE", 100, -1e9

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

    def state(self, t):
        lv, pct = self._now(t)
        o = self.ORDER.index
        if o(lv) >= o(self.level) or t - self.t_level > self.HOLD_S:
            if lv != self.level or o(lv) >= o(self.level):
                self.t_level = t
            self.level, self.pct = lv, pct
        return dict(level=self.level, pct=self.pct, online=t - self.t_servo < self.FRESH_S)


def moving(obstacles, t):
    """Vật cản đang chuyển động: tâm (m, world) dự đoán tới t, kích thước thật (chưa nới)."""
    out = []
    for o in obstacles:
        if not o.moving:
            continue
        out.append(dict(id=str(o.oid), c=[round(float(v), 4) for v in o.center_at(t)], s=[round(float(v), 4) for v in o.size],
                        yaw=round(math.degrees(o.yaw), 1), v=[round(float(v), 3) for v in o.vel], human=o.motion in ("entering", "human")))
    return out
