#!/usr/bin/env python3
"""
robot_bridge.py - lớp cầu nối robot <-> phần mềm cấp cao (ROS2, MoveIt2, script Python).

Không phụ thuộc ROS: node ROS2 (ros2_bridge_node.py) chỉ cần gọi lớp này. Dùng được cả với
robot thật (RobotLink, cổng COM / /dev/ttyACM*) lẫn robot ảo (SimLink).

    from robot_bridge import RobotBridge
    br = RobotBridge("COM5")                 # hoặc RobotBridge(sim=True)
    st = br.state()                          # góc khớp + thời điểm (để phát /joint_states)
    br.execute(times, positions)             # quỹ đạo bất kỳ (thời gian không đều) -> lấy mẫu lại -> MCU
    br.cancel()

Đơn vị: ĐỘ cho 7 khớp J1..J7 (node ROS2 tự đổi sang radian). Gripper: xung µs (1400..2300).

Cách thực thi một quỹ đạo (vd FollowJointTrajectory của MoveIt):
  - Các điểm (t_k, q_k, [v_k]) thời gian không đều -> nội suy Hermite bậc 3 (dùng vận tốc của MoveIt
    nếu có, không có thì ước lượng) -> lấy mẫu đều dt.
  - Nếu điểm đầu lệch vị trí hiện tại > START_TOL_DEG: tự chèn đoạn nối êm (bậc 5) từ vị trí hiện tại.
  - Gửi bằng StreamRunner (bộ đệm trên MCU, MCU tự phát đúng nhịp).
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence

import numpy as np

import trajectory as trj
from pc_tool import EVT_TELEMETRY, parse_telemetry
from traj_runner import StreamRunner
from trajectory import JointLimits

NJ = 7
START_TOL_DEG = 0.5          # điểm đầu quỹ đạo lệch vị trí hiện tại hơn mức này -> chèn đoạn nối


@dataclass
class JointState:
    stamp: float = 0.0                       # time.time() lúc nhận telemetry (giờ máy tính)
    mcu_ms: int = 0                          # giờ MCU (ms)
    position_deg: List[float] = field(default_factory=lambda: [0.0] * NJ)
    velocity_dps: List[float] = field(default_factory=lambda: [0.0] * NJ)   # ước lượng từ 2 lần đọc
    gripper_us: int = 0
    online: int = 0
    homed: bool = False
    traj_state: int = 0
    raw: dict = field(default_factory=dict)


class TimedTrajectory:
    """Quỹ đạo lấy mẫu đều dt, cùng giao diện tối thiểu mà StreamRunner cần (sample, events, duration)."""

    def __init__(self, t: np.ndarray, q: np.ndarray, events=None):
        self._t, self._q = t, q
        self.events = list(events or [])
        self.duration = float(t[-1])
        self.limits = JointLimits.default()          # chế độ 3 (F1/FC) cần vmax, amax của khớp

    def peaks(self, dt: float = 0.01):
        """Đỉnh |vận tốc|, |gia tốc| (sai phân), min, max - cho STREAM_SETUP của chế độ 3."""
        _, q, _, _ = self.sample(dt)
        qd = np.gradient(q, dt, axis=0) if len(q) > 1 else np.zeros_like(q)
        qdd = np.gradient(qd, dt, axis=0) if len(q) > 1 else np.zeros_like(q)
        return np.abs(qd).max(axis=0), np.abs(qdd).max(axis=0), q.min(axis=0), q.max(axis=0)

    def sample(self, dt):
        n = int(round(self.duration / dt)) + 1
        ts = np.arange(n) * dt
        qs = np.stack([np.interp(ts, self._t, self._q[:, j]) for j in range(self._q.shape[1])], axis=1)
        z = np.zeros_like(qs)
        return ts, qs, z, z


def hermite_resample(times: Sequence[float], pos: np.ndarray, vel: Optional[np.ndarray], dt: float):
    """Nội suy Hermite bậc 3 từng đoạn, lấy mẫu đều dt. pos, vel: (K, NJ)."""
    t = np.asarray(times, float)
    p = np.asarray(pos, float)
    if vel is None:
        vel = np.zeros_like(p)
        if len(t) > 2:
            vel[1:-1] = (p[2:] - p[:-2]) / (t[2:] - t[:-2])[:, None]
    v = np.asarray(vel, float)
    ts = np.arange(0.0, t[-1] + 1e-9, dt)
    if ts[-1] < t[-1] - 1e-9:
        ts = np.r_[ts, t[-1]]
    out = np.empty((len(ts), p.shape[1]))
    k = np.clip(np.searchsorted(t, ts, side="right") - 1, 0, len(t) - 2)
    h = t[k + 1] - t[k]
    s = (ts - t[k]) / h
    h00, h10, h01, h11 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s, -2 * s**3 + 3 * s**2, s**3 - s**2
    out[:] = (h00[:, None] * p[k] + (h10 * h)[:, None] * v[k] + h01[:, None] * p[k + 1] + (h11 * h)[:, None] * v[k + 1])
    return ts, out


class RobotBridge:
    def __init__(self, port: Optional[str] = None, baud: int = 921600, sim: bool = False,
                 telemetry_ms: int = 20, dt: float = 0.02):
        if sim:
            from sim_link import SimLink
            self.link = SimLink()
        else:
            from pc_tool import RobotLink
            self.link = RobotLink(port, baud)
        self.dt = dt
        self._lock = threading.Lock()
        self._state = JointState()
        self._prev = None
        self._runner: Optional[StreamRunner] = None
        self._done = threading.Event()
        self._result = (False, "")
        self.last_traj: Optional[TimedTrajectory] = None
        self.link.on_event = self._on_event
        try:
            self.link.telemetry(telemetry_ms)
        except Exception:                                    # noqa: BLE001 (SimLink tự gửi 50 ms)
            pass

    # ------------------------------------------------------------ trạng thái
    def _on_event(self, cmd, p):
        if cmd != EVT_TELEMETRY:
            return
        try:
            t = parse_telemetry(bytes(p))
        except Exception:                                    # noqa: BLE001
            return
        now = time.time()
        q = [j["deg"] for j in t["joints"]] + [t["j7"]]
        js = JointState(stamp=now, mcu_ms=t["tick"], position_deg=q, gripper_us=t["pwm"][1],
                        online=t["online"], homed=bool(t["sys"] & 0x40),
                        traj_state=(t.get("traj") or {}).get("state", 0), raw=t)
        with self._lock:
            if self._prev is not None and t["tick"] != self._prev.mcu_ms:
                dtm = (t["tick"] - self._prev.mcu_ms) / 1000.0
                if 0 < dtm < 0.5:
                    js.velocity_dps = [(a - b) / dtm for a, b in zip(q, self._prev.position_deg)]
            self._prev = js
            self._state = js

    def state(self) -> JointState:
        with self._lock:
            return self._state

    def wait_state(self, timeout=2.0) -> JointState:
        t_end = time.time() + timeout
        while time.time() < t_end:
            s = self.state()
            if s.stamp:
                return s
            time.sleep(0.02)
        raise TimeoutError("chưa nhận được telemetry từ robot")

    # ------------------------------------------------------------ thực thi quỹ đạo
    def busy(self) -> bool:
        return self._runner is not None and self._runner.is_alive()

    def execute(self, times: Sequence[float], positions_deg, velocities_dps=None,
                gripper_events: Sequence[tuple] = (),
                on_progress: Optional[Callable[[float, float], None]] = None,
                wait: bool = True, timeout: Optional[float] = None):
        """Chạy quỹ đạo (t_k [s], q_k [°], tuỳ chọn v_k [°/s]). gripper_events: [(t, us), ...].
        wait=True: chờ xong, trả về (ok, thông báo). wait=False: trả về ngay (dùng result())."""
        if self.busy():
            raise RuntimeError("đang chạy quỹ đạo khác - gọi cancel() trước")
        t = np.asarray(times, float)
        p = np.asarray(positions_deg, float).reshape(len(t), NJ)
        v = None if velocities_dps is None else np.asarray(velocities_dps, float).reshape(len(t), NJ)
        if len(t) < 2 or np.any(np.diff(t) <= 0):
            raise ValueError("thời gian các điểm phải tăng dần, ít nhất 2 điểm")
        t = t - t[0]

        ts, qs = hermite_resample(t, p, v, self.dt)
        cur = np.asarray(self.wait_state().position_deg, float)
        lead = np.abs(qs[0] - cur).max()
        if lead > START_TOL_DEG:                              # chèn đoạn nối êm từ vị trí hiện tại
            con = trj.plan([trj.Waypoint(list(cur)), trj.Waypoint(list(qs[0]))], speed_pct=30)
            tc, qc, _, _ = con.sample(self.dt)
            ts = np.r_[tc, tc[-1] + self.dt + ts]
            qs = np.vstack([qc, qs])
            shift = tc[-1] + self.dt
        else:
            qs[0] = cur                                       # xuất phát đúng vị trí thực
            shift = 0.0
        ev = [(te + shift, "gripper", int(us)) for te, us in gripper_events]
        tt = TimedTrajectory(ts, qs, ev)
        self.last_traj = tt                                   # (robot7dof_bridge) để node phát quỹ đạo đặt

        self._done.clear()
        self._result = (False, "")

        def done(ok, msg):
            self._result = (ok, msg)
            self._done.set()

        self._runner = StreamRunner(self.link, tt, self.dt, on_progress=on_progress, on_done=done)
        self._runner.start()
        if not wait:
            return None
        self._done.wait(timeout)
        return self._result

    def result(self):
        return self._result if self._done.is_set() else None

    def wait(self, timeout=None):
        self._done.wait(timeout)
        return self.result()

    def cancel(self):
        if self._runner is not None:
            self._runner.stop()
        self.link.stop(0xFF)

    # ------------------------------------------------------------ lệnh khác
    def gripper(self, us: int, t_ms: int = 400):
        return self.link.servo_move(1, int(us), t_ms)

    def home(self):
        return self.link.home_seq("start")

    def stop(self):
        self.cancel()

    def close(self):
        try:
            self.cancel()
        finally:
            self.link.close()


if __name__ == "__main__":                                    # thử nhanh với robot ảo
    br = RobotBridge(sim=True)
    s = br.wait_state()
    q0 = np.array(s.position_deg)
    tk = [0.0, 0.7, 1.9, 2.6, 4.0]                            # thời gian không đều, như MoveIt
    goal = [q0, q0 + [10, 5, 5, -5, 0, 0, 10], q0 + [20, 15, 10, -10, 10, -10, 20],
            q0 + [15, 10, 5, -5, 5, -5, 10], q0]
    ok, msg = br.execute(tk, goal, gripper_events=[(1.9, 2100)])
    print(ok, msg)
    print("vị trí cuối:", [round(x, 2) for x in br.state().position_deg])
    br.close()
