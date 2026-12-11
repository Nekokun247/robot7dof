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


def quintic_resample(times: Sequence[float], pos: np.ndarray, vel: np.ndarray, acc: np.ndarray, dt: float):
    """(robot7dof_bridge) Nội suy Hermite BẬC 5 từng đoạn: khớp vị trí, vận tốc VÀ gia tốc ở hai đầu mỗi đoạn
    -> gia tốc liên tục (C2) qua mọi điểm của MoveIt. Giống JointTrajectoryController của ros2_control
    khi điểm có đủ positions/velocities/accelerations. pos, vel, acc: (K, NJ)."""
    t = np.asarray(times, float)
    p, v, a = (np.asarray(x, float) for x in (pos, vel, acc))
    ts = np.arange(0.0, t[-1] + 1e-9, dt)
    if ts[-1] < t[-1] - 1e-9:
        ts = np.r_[ts, t[-1]]
    k = np.clip(np.searchsorted(t, ts, side="right") - 1, 0, len(t) - 2)
    h = (t[k + 1] - t[k])[:, None]
    s = ((ts - t[k]) / (t[k + 1] - t[k]))[:, None]
    s2, s3, s4, s5 = s**2, s**3, s**4, s**5
    H0 = 1 - 10 * s3 + 15 * s4 - 6 * s5
    H1 = s - 6 * s3 + 8 * s4 - 3 * s5
    H2 = 0.5 * s2 - 1.5 * s3 + 1.5 * s4 - 0.5 * s5
    H3 = 0.5 * s3 - s4 + 0.5 * s5
    H4 = -4 * s3 + 7 * s4 - 3 * s5
    H5 = 10 * s3 - 15 * s4 + 6 * s5
    out = (H0 * p[k] + H1 * h * v[k] + H2 * h**2 * a[k] + H3 * h**2 * a[k + 1] + H4 * h * v[k + 1] + H5 * p[k + 1])
    return ts, out


def retime_quintic(times: Sequence[float], pos: np.ndarray, vel: np.ndarray, acc: Optional[np.ndarray], dt: float):
    """(robot7dof_bridge) Giữ nguyên ĐƯỜNG ĐI của MoveIt, lập lại LUẬT THỜI GIAN bằng đa thức bậc 5:
        s(tau) = L (10 tau^3 - 15 tau^4 + 6 tau^5),  tau = t / T
    -> vận tốc và gia tốc bằng 0 ở hai đầu, liên tục suốt quỹ đạo, độ giật hữu hạn (TOTG thì gia tốc nhảy bậc).
    Giới hạn: |v_j|, |a_j| không vượt đỉnh vận tốc / gia tốc của chính quỹ đạo MoveIt (đã tính hệ số scaling),
    T được kéo dài tới khi thoả. Trả về (ts, qs, T)."""
    t = np.asarray(times, float)
    P = np.asarray(pos, float)
    V = np.asarray(vel, float)
    fine = 0.005
    if acc is not None:
        _, Q = quintic_resample(t, P, V, np.asarray(acc, float), fine)    # đường đi dày, bám điểm MoveIt
    else:
        _, Q = hermite_resample(t, P, V, fine)
    ds = np.linalg.norm(np.diff(Q, axis=0), axis=1)
    S = np.r_[0.0, np.cumsum(ds)]
    L = S[-1]
    if L < 1e-6:
        return np.array([0.0, dt]), np.vstack([Q[0], Q[-1]]), dt
    keep = np.r_[True, ds > 1e-9]                                   # bỏ điểm trùng để S tăng ngặt
    S, Q = S[keep], Q[keep]
    vlim = np.maximum(np.abs(V).max(axis=0), 1e-3)
    alim = np.maximum(np.abs(acc).max(axis=0), 1e-3) if acc is not None else vlim * 2.0
    dQ = np.gradient(Q, S, axis=0)                                  # dq/ds
    ddQ = np.gradient(dQ, S, axis=0)                                # d2q/ds2

    def profile(T, n=400):
        tau = np.linspace(0.0, 1.0, n)
        sg = L * (10 * tau**3 - 15 * tau**4 + 6 * tau**5)
        sd = L * (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
        sdd = L * (60 * tau - 180 * tau**2 + 120 * tau**3) / T**2
        d1 = np.stack([np.interp(sg, S, dQ[:, j]) for j in range(Q.shape[1])], axis=1)
        d2 = np.stack([np.interp(sg, S, ddQ[:, j]) for j in range(Q.shape[1])], axis=1)
        qd = d1 * sd[:, None]
        qdd = d2 * (sd**2)[:, None] + d1 * sdd[:, None]
        return max((np.abs(qd) / vlim).max(), np.sqrt((np.abs(qdd) / alim).max()))

    T = max(float(t[-1]), 0.3)
    for _ in range(30):
        r = profile(T)
        if r <= 1.0:
            break
        T *= max(r, 1.02)
    ts = np.arange(0.0, T + 1e-9, dt)
    if ts[-1] < T - 1e-9:
        ts = np.r_[ts, T]
    tau = ts / T
    sg = L * (10 * tau**3 - 15 * tau**4 + 6 * tau**5)
    qs = np.stack([np.interp(sg, S, Q[:, j]) for j in range(Q.shape[1])], axis=1)
    return ts, qs, T


def fir_smooth(qs: np.ndarray, dt: float, width_s: float = 0.2, passes: int = 2, max_dev_deg: float = 0.5):
    """(robot7dof_bridge) Làm mượt quỹ đạo đã lấy mẫu đều bằng lọc trung bình trượt (FIR) lặp `passes` lần.
    Bậc nhảy gia tốc của TOTG thành dốc tuyến tính (2 lần lọc: gia tốc và độ giật đều liên tục).
    Điểm đầu và điểm cuối giữ nguyên; thời gian dài thêm passes * width_s. Đường đi bị "cắt góc" chút ít:
    nếu lệch khỏi đường gốc quá max_dev_deg thì tự giảm width_s. Trả về (qs_mới, width_s_đã_dùng, lệch_lớn_nhất)."""
    q0 = np.asarray(qs, float)
    w = width_s
    while True:
        m = max(int(round(w / dt)), 1)
        q = q0
        for _ in range(passes):
            pad = np.vstack([np.repeat(q[:1], m - 1, 0), q, np.repeat(q[-1:], m - 1, 0)])
            k = np.ones(m) / m
            q = np.stack([np.convolve(pad[:, j], k, mode="valid") for j in range(q.shape[1])], axis=1)
        # độ lệch: khoảng cách từ mỗi điểm mới tới đường gốc (đa tuyến qua các điểm gốc)
        dev = 0.0
        step = max(len(q) // 400, 1)
        for x in q[::step]:
            dev = max(dev, float(np.min(np.linalg.norm(q0 - x, axis=1))))
        if dev <= max_dev_deg or m <= 2:
            return q, m * dt, dev
        w *= 0.7


class RobotBridge:
    def __init__(self, port: Optional[str] = None, baud: int = 921600, sim: bool = False,
                 telemetry_ms: int = 20, dt: float = 0.02, timing: str = "moveit"):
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
        self.interp = ""
        self.timing = timing                 # moveit | quintic | fir | auto (xem bridge.yaml)
        self.quintic_max_ratio = 1.5         # auto: bậc 5 chỉ khi không kéo dài quá 1.5 lần thời gian MoveIt
        self.fir_width_s = 0.2               # bề rộng mỗi lần lọc FIR
        self.fir_max_dev_deg = 0.5           # lọc FIR không được làm lệch đường quá mức này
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
                accelerations_dps2=None, gripper_events: Sequence[tuple] = (),
                on_progress: Optional[Callable[[float, float], None]] = None,
                wait: bool = True, timeout: Optional[float] = None):
        """Chạy quỹ đạo (t_k [s], q_k [°], tuỳ chọn v_k [°/s]). gripper_events: [(t, us), ...].
        wait=True: chờ xong, trả về (ok, thông báo). wait=False: trả về ngay (dùng result())."""
        if self.busy():
            raise RuntimeError("đang chạy quỹ đạo khác - gọi cancel() trước")
        t = np.asarray(times, float)
        p = np.asarray(positions_deg, float).reshape(len(t), NJ)
        v = None if velocities_dps is None else np.asarray(velocities_dps, float).reshape(len(t), NJ)
        a = None if accelerations_dps2 is None else np.asarray(accelerations_dps2, float).reshape(len(t), NJ)
        if len(t) < 2 or np.any(np.diff(t) <= 0):
            raise ValueError("thời gian các điểm phải tăng dần, ít nhất 2 điểm")
        t = t - t[0]

        done = False
        if self.timing in ("quintic", "auto") and v is not None:   # (robot7dof_bridge) đường MoveIt + luật bậc 5
            ts_q, qs_q, T = retime_quintic(t, p, v, a, self.dt)
            if self.timing == "quintic" or T <= self.quintic_max_ratio * t[-1]:
                ts, qs = ts_q, qs_q
                self.interp = f"luật thời gian bậc 5 ({t[-1]:.2f} s -> {T:.2f} s)"
                done = True
        if done:
            pass
        elif self.timing in ("fir", "auto") and v is not None:     # đường có góc gấp: thời gian MoveIt + lọc FIR
            if a is not None:
                ts, qs = quintic_resample(t, p, v, a, self.dt)
            else:
                ts, qs = hermite_resample(t, p, v, self.dt)
            qs, w, dev = fir_smooth(qs, self.dt, self.fir_width_s, 2, self.fir_max_dev_deg)
            ts = np.arange(len(qs)) * self.dt
            self.interp = (f"thời gian MoveIt + lọc FIR 2x{w * 1000:.0f} ms ({t[-1]:.2f} s -> {ts[-1]:.2f} s, "
                           f"lệch đường {dev:.2f}°)")
        elif v is not None and a is not None:                # đủ v, a -> nội suy bậc 5, C2
            ts, qs = quintic_resample(t, p, v, a, self.dt)
            self.interp = "nội suy bậc 5"
        else:
            ts, qs = hermite_resample(t, p, v, self.dt)
            self.interp = "nội suy bậc 3"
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
        # (robot7dof_bridge) nội suy Hermite bậc 3/5 có thể vọt nhẹ (vài phần trăm độ) qua điểm MoveIt nằm sát
        # giới hạn khớp, làm MCU từ chối cả quỹ đạo -> kẹp vào giới hạn, chừa 0.02°
        lim = JointLimits.default()
        qs = np.clip(qs, lim.qmin + 0.02, lim.qmax - 0.02)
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
