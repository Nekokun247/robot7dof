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

Đơn vị: ĐỘ cho 7 khớp J1..J7 (node ROS2 tự đổi sang radian). Gripper: xung µs (1500..2300).

Cách thực thi một quỹ đạo (vd FollowJointTrajectory của MoveIt):
  - Các điểm (t_k, q_k, [v_k]) thời gian không đều -> nội suy Hermite bậc 3 (dùng vận tốc của MoveIt
    nếu có, không có thì ước lượng) -> lấy mẫu đều dt.
  - Nếu điểm đầu lệch vị trí hiện tại > START_TOL_DEG: tự chèn đoạn nối êm (bậc 5) từ vị trí hiện tại.
  - Gửi bằng StreamRunner (bộ đệm trên MCU, MCU tự phát đúng nhịp).
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence

import numpy as np

import track_log
from pick_safety import STOP_TAG
import timing
import trajectory as trj
from mcu_time import JointAligner, McuClock
from pc_tool import (DEFAULT_BAUD, EVT_TELEMETRY, GRIP_STATE, MR_ESTOP, MR_J7, MR_NOT_HOMED, MR_SEQ, parse_telemetry, rec_reason_text, reason_text,
                     write_rec_csv)
from traj_runner import PATIENCE_S, OnlineRunner, StreamRunner, safe_stop
from trajectory import JointLimits

NJ = 7
GRIP_NEAR_US = 40            # firmware chỉ báo "kẹp vật" khi còn cách lệnh > 40 µs (GRIPPER_GRASP_US); dừng cách 26..40 µs khi ĐÓNG cũng là đã ép vào vật
START_TOL_DEG = 0.5          # điểm đầu quỹ đạo lệch vị trí hiện tại hơn mức này -> chèn đoạn nối
V_CAP, A_CAP = np.asarray(trj.DEFAULT_VMAX, float), np.asarray(trj.DEFAULT_AMAX, float)      # °/s, °/s²: bảng khớp của firmware

ACC_CAP = 0.85               # 25/12: mọi luật thời gian chỉ được đòi tới 85 % bảng gia tốc; quá nữa driver tụt lại (đo thật: J3 lệch 4.9°, đầu công cụ 25 mm)


def _peak_limits(vel, acc):
    """Giới hạn để lập lại luật thời gian: đỉnh vận tốc / gia tốc của quỹ đạo gửi tới, nhưng KHÔNG BAO GIỜ quá bảng giới hạn khớp.
    Trước 24/12 thiếu phần chặn: một gai số trong quỹ đạo gửi tới (vài điểm sát nhau) nâng "giới hạn" lên hàng chục lần và đoạn
    3.55 s bị nén còn 0.4–1 s (S03, mô phỏng); MCU thường từ chối, nhưng có lần đã nhận và chạy."""
    v = np.clip(np.abs(vel).max(axis=0), 1e-3, V_CAP)
    a = np.clip(np.abs(acc).max(axis=0), 1e-3, ACC_CAP * A_CAP) if acc is not None else v * 2.0
    return v, a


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
    meas_stamp: float = 0.0                  # v0.30: giờ máy tính của THỜI ĐIỂM ĐO ứng với meas_deg (0 = firmware cũ)
    meas_deg: List[float] = field(default_factory=lambda: [0.0] * NJ)   # 6 khớp nội suy về cùng thời điểm đó
    cmd_stamp: float = 0.0                   # v0.30: lúc MCU gửi điểm quỹ đạo gần nhất (0 = không có quỹ đạo)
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
    vlim, alim = _peak_limits(V, acc)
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


def retime_scurve(times: Sequence[float], pos: np.ndarray, vel: np.ndarray, acc: Optional[np.ndarray], dt: float):
    """(robot7dof_bridge, 12/12/2026) Giữ nguyên ĐƯỜNG ĐI, lập lại LUẬT THỜI GIAN dạng chữ S theo tham số đường s:
        tăng tốc: ṡ = V·sin²(π t / 2t_a)  (gia tốc 0 -> đỉnh -> 0, liên tục),  chạy đều V,  giảm tốc đối xứng.
    Cùng giới hạn với retime_quintic (|v_j|, |a_j| không vượt đỉnh vận tốc / gia tốc của chính quỹ đạo gửi tới),
    nhưng đỉnh / trung bình vận tốc chỉ ~1/(1 − t_a/T) thay cho 1.875 của bậc 5 -> đoạn dài ngắn hơn rõ.
    Chọn t_a/T trong vài mức để T nhỏ nhất. Trả về (ts, qs, T)."""
    t = np.asarray(times, float)
    P = np.asarray(pos, float)
    V0 = np.asarray(vel, float)
    fine = 0.005
    if acc is not None:
        _, Q = quintic_resample(t, P, V0, np.asarray(acc, float), fine)
    else:
        _, Q = hermite_resample(t, P, V0, fine)
    ds = np.linalg.norm(np.diff(Q, axis=0), axis=1)
    S = np.r_[0.0, np.cumsum(ds)]
    L = S[-1]
    if L < 1e-6:
        return np.array([0.0, dt]), np.vstack([Q[0], Q[-1]]), dt
    keep = np.r_[True, ds > 1e-9]
    S, Q = S[keep], Q[keep]
    vlim, alim = _peak_limits(V0, acc)
    dQ = np.gradient(Q, S, axis=0)
    ddQ = np.gradient(dQ, S, axis=0)

    def law(tt, T, f):
        ta = f * T
        Vc = L / (T - ta)
        s_ = np.empty_like(tt)
        sd = np.empty_like(tt)
        sdd = np.empty_like(tt)
        r1 = tt < ta
        r3 = tt > T - ta
        r2 = ~(r1 | r3)
        u = tt[r1]
        s_[r1] = Vc / 2 * (u - ta / math.pi * np.sin(math.pi * u / ta))
        sd[r1] = Vc / 2 * (1 - np.cos(math.pi * u / ta))
        sdd[r1] = Vc * math.pi / (2 * ta) * np.sin(math.pi * u / ta)
        s_[r2] = Vc * ta / 2 + Vc * (tt[r2] - ta)
        sd[r2] = Vc
        sdd[r2] = 0.0
        u = T - tt[r3]
        s_[r3] = L - Vc / 2 * (u - ta / math.pi * np.sin(math.pi * u / ta))
        sd[r3] = Vc / 2 * (1 - np.cos(math.pi * u / ta))
        sdd[r3] = -Vc * math.pi / (2 * ta) * np.sin(math.pi * u / ta)
        return np.clip(s_, 0.0, L), sd, sdd

    def ratio(T, f, n=400):
        tt = np.linspace(0.0, T, n)
        sg, sd, sdd = law(tt, T, f)
        d1 = np.stack([np.interp(sg, S, dQ[:, j]) for j in range(Q.shape[1])], axis=1)
        d2 = np.stack([np.interp(sg, S, ddQ[:, j]) for j in range(Q.shape[1])], axis=1)
        qd = d1 * sd[:, None]
        qdd = d2 * (sd**2)[:, None] + d1 * sdd[:, None]
        return max((np.abs(qd) / vlim).max(), np.sqrt((np.abs(qdd) / alim).max()))

    best = None
    for f in (0.05, 0.08, 0.12, 0.17, 0.25, 0.35, 0.5):
        T = 0.3
        for _ in range(40):
            r = ratio(T, f)
            if r <= 1.0:
                break
            T *= max(r, 1.01)
        if best is None or T < best[0]:
            best = (T, f)
    T, f = best
    ts = np.arange(0.0, T + 1e-9, dt)
    if ts[-1] < T - 1e-9:
        ts = np.r_[ts, T]
    sg, _, _ = law(ts, T, f)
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
    def __init__(self, port: Optional[str] = None, baud: int = DEFAULT_BAUD, sim: bool = False,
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
        self.last_track: Optional[dict] = None          # v0.30: báo cáo bám của quỹ đạo gần nhất
        self._online: Optional[OnlineRunner] = None     # giai đoạn 3: phiên điểm đặt trực tuyến (servo_push)
        self._estop: Optional[bool] = None              # v0.35: nút E-STOP trên robot đang nhả (None: chưa có telemetry)
        self.hold = ""                                  # khác rỗng: đã STOP, từ chối mọi lệnh chuyển động (lý do)
        self._adopt: Optional[dict] = None              # v0.22: phiên TRAJ được chuyển giao, chờ điểm trực tuyến đầu
        self._done = threading.Event()
        self._result = (False, "")
        self.last_traj: Optional[TimedTrajectory] = None
        self.interp = ""
        self.timing = timing                 # moveit | quintic | fir | auto (xem bridge.yaml)
        self.quintic_max_ratio = 1.5         # auto: bậc 5 chỉ khi không kéo dài quá 1.5 lần thời gian MoveIt
        self.fir_width_s = 0.2               # bề rộng mỗi lần lọc FIR
        self.fir_max_dev_deg = 0.5           # lọc FIR không được làm lệch đường quá mức này
        # ---- v0.30: thời điểm đo thật, sai số bám, hộp đen
        self.on_log: Callable[[str, bool], None] = lambda msg, bad: print(("LỖI " if bad else "") + msg, flush=True)
        self.save_logs = not sim
        self._clock = McuClock(wire_s=99 * 10 / baud)        # gói telemetry 92 + 7 byte
        self._align = JointAligner()
        self._trk_samples: list = []
        self._trk_traj: Optional[TimedTrajectory] = None      # quỹ đạo nạp trước đang chạy (None: phiên trực tuyến / GUI)
        self._trk_ok = True                                   # False: đã dùng TRAJ_SCALE, chỉ số điểm không còn là thời gian
        self._trk_n: Optional[int] = None                     # số thứ tự báo cáo gần nhất đã đọc
        self._trk_off = False                                 # firmware cũ: thôi không hỏi
        self._last_tj = 0
        self._bg = threading.Lock()                           # một việc nền (đọc báo cáo / tải hộp đen) mỗi lúc
        self._rec_busy = False
        self._rec_retry = 0.0
        self.link.on_event = self._on_event
        try:
            self.link.telemetry(telemetry_ms)
        except Exception:                                    # noqa: BLE001 (SimLink tự gửi 50 ms)
            pass

    # ------------------------------------------------------------ trạng thái
    # v0.32.1: STOP của người dùng GIỮ robot tới khi có người cho chạy lại. cancel() chỉ dừng chuyển động đang chạy (tầng giám sát,
    # MoveIt huỷ goal); nó không giữ, vì phần mềm gọi nó để lập lại đường rồi đi tiếp.
    def user_stop(self) -> bool:
        self.hold = f"{STOP_TAG} lúc {time.strftime('%H:%M:%S')}: robot đang được giữ. Cho chạy lại: chạy lệnh mới, hoặc gọi /robot/resume"
        return self.cancel()                                  # đặt cờ TRƯỚC khi dừng: lệnh tới sau đều bị từ chối

    def _watch_estop(self, block: int):
        """v0.35: nút E-STOP vừa được nhả. MCU đã tự dừng và khoá; ở đây GIỮ như /robot/stop, để chương trình đang chạy (pick_place)
        kết thúc thay vì coi là lỗi rồi thử lại và chạy tiếp khi nút được nhấn trở lại. Nút đang nhả sẵn lúc mở bridge: không giữ.
        Chạy trong luồng nhận telemetry nên không được gọi lệnh nào cần chờ MCU trả lời."""
        now, was = block == MR_ESTOP, self._estop
        self._estop = now
        if not now or was is not False:
            return
        self.hold = f"{STOP_TAG} từ nút E-STOP lúc {time.strftime('%H:%M:%S')}: nhấn nút để mở khoá, rồi chạy lệnh mới hoặc gọi /robot/resume"
        for r in (self._runner, self._online):
            if r is not None:
                r.stop()
        self.on_log("nút E-STOP: robot đã dừng và bị khoá", True)

    def resume(self) -> bool:
        """Bỏ giữ. Không làm robot chuyển động. Trả về True nếu trước đó đang giữ."""
        was, self.hold = bool(self.hold), ""
        return was

    def _on_event(self, cmd, p):
        if cmd != EVT_TELEMETRY:
            return
        try:
            t = parse_telemetry(bytes(p))
        except Exception:                                    # noqa: BLE001
            return
        self._watch_estop(t.get("motion_block", 0) if t.get("motion_state", 0) else 0)
        now = time.time()
        q = [j["deg"] for j in t["joints"]] + [t["j7"]]
        js = JointState(stamp=now, mcu_ms=t["tick"], position_deg=q, gripper_us=t["pwm"][1],
                        online=t["online"], homed=bool(t["sys"] & 0x40),
                        traj_state=(t.get("traj") or {}).get("state", 0), raw=t)
        if "age_ms" in t:
            ms = self._clock.update(now, t["tick"])
            self._align.feed(ms, q[:6], t["age_ms"][:6])
            snap = self._align.snapshot()
            if snap is not None:
                js.meas_stamp, js.meas_deg = min(self._clock.to_pc(snap[0]), now), list(snap[1]) + [q[6]]
            if t["cmd_age_ms"] < 255:
                js.cmd_stamp = self._clock.to_pc(ms - t["cmd_age_ms"])
                k = t["traj"]["played"] - 1
                # chỉ lấy mẫu khi MCU ĐANG phát (RUN / STARVED): ngay sau khi gửi quỹ đạo mới, telemetry còn "played" của quỹ
                # đạo TRƯỚC -> mẫu bị ghép với điểm cuối đường mới, sai số đầu công cụ báo tới 300 mm (23/12, 42/175 quỹ đạo)
                if js.traj_state in (2, 3) and self._trk_traj is not None and snap is not None and k >= 0 and len(self._trk_samples) < 20000:
                    self._trk_samples.append((snap[0], snap[1], ms - t["cmd_age_ms"], k))
        with self._lock:
            if self._prev is not None and t["tick"] != self._prev.mcu_ms:
                dtm = (t["tick"] - self._prev.mcu_ms) / 1000.0
                if 0 < dtm < 0.5:
                    js.velocity_dps = [(a - b) / dtm for a, b in zip(q, self._prev.position_deg)]
                    if js.meas_stamp:                         # chia cho khoảng cách thật giữa hai lần ĐO, không phải hai lần gửi
                        js.velocity_dps[:6] = self._align.velocity()
            self._prev = js
            self._state = js
        self._watch(js)

    # ------------------------------------------------------------ v0.30: báo cáo bám + hộp đen (luồng nền)
    def _watch(self, js: JointState):
        was, self._last_tj = self._last_tj, js.traj_state
        if not js.meas_stamp or self._trk_off:
            return
        if was in (1, 2, 3) and js.traj_state in (4, 5):
            traj, ok = self._trk_traj, self._trk_ok
            self._trk_traj = None
            threading.Thread(target=self._after_traj, args=(traj, self._trk_samples, ok), daemon=True).start()
            self._trk_samples = []
        if js.raw.get("rec_fault") and not self._rec_busy and time.time() >= self._rec_retry:
            self._rec_busy = True
            threading.Thread(target=self._fetch_rec, daemon=True).start()

    def _after_traj(self, traj, samples, plain):
        """Quỹ đạo vừa kết thúc: MCU cần ~0.3 s để thấy robot đứng yên rồi mới có báo cáo."""
        try:
            with self._bg:
                if self._trk_n is None:                      # chưa biết số thứ tự: đợi chắc chắn là báo cáo của quỹ đạo này
                    time.sleep(0.6)
                t_end = time.time() + 1.5
                while time.time() < t_end:
                    time.sleep(0.1)
                    st, r = self.link.traj_report(timeout=0.3)
                    if st == "ERR_UNKNOWN":
                        self._trk_off = True
                        return
                    if r is not None and r["n"] != self._trk_n:
                        break
                else:
                    return
                self._trk_n = r["n"]
            tool = None
            if traj is not None and plain and r["done"] and r["lag_ms"] is not None:
                tool = track_log.tool_error(traj._t, traj._q, samples, r["lag_ms"])
            self.last_track = dict(r, tool=tool)
            if self.save_logs:
                track_log.append(r, tool, "traj" if traj is not None else "online")
            self.on_log(track_log.describe(r, tool), r["stall"] or r["silent"])
        except Exception as e:                               # noqa: BLE001 - chỉ là số liệu, không được làm hỏng việc chạy robot
            self.on_log(f"không đọc được báo cáo bám quỹ đạo: {e}", False)

    def fetch_recorder(self, freeze: bool = False):
        """Tải hộp đen về CSV rồi cho MCU ghi tiếp. Trả về (đường dẫn, câu mô tả)."""
        with self._bg:
            _, i = self.link.rec_info(0)
            if i is None:
                raise RuntimeError("firmware chưa có hộp đen (cần >= v0.30)")
            if i["state"] == 0 and freeze:
                _, i = self.link.rec_info(3)
            t_end = time.time() + 3.0
            while i["state"] == 1 and time.time() < t_end:
                time.sleep(0.2)
                _, i = self.link.rec_info(0)
            info, items = self.link.rec_download()
            d = track_log.log_dir()
            d.mkdir(parents=True, exist_ok=True)
            path = d / time.strftime(f"rec_%Y%m%d_%H%M%S_{info['reason']}.csv")
            write_rec_csv(path, info, items)
            self.link.rec_info(2)
            return path, rec_reason_text(info)

    def _fetch_rec(self):
        """MCU báo có sự cố: chờ robot rảnh rồi tải về, không chen vào lúc đang nạp quỹ đạo."""
        try:
            t_end = time.time() + 120.0
            while self.busy() and time.time() < t_end:
                time.sleep(0.2)
            if self.busy():
                self._rec_retry = time.time() + 5.0
                return
            path, why = self.fetch_recorder()
            self.on_log(f"SỰ CỐ trên MCU: {why}. Hộp đen đã lưu ở {path}", True)
        except Exception as e:                               # noqa: BLE001
            self._rec_retry = time.time() + 10.0
            self.on_log(f"chưa tải được hộp đen: {e}", False)
        finally:
            self._rec_busy = False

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

    # ------------------------------------------------------------ v0.28: servo J7 / gripper còn sống không
    def servo_problem(self, which: str, wait_s: float = PATIENCE_S) -> Optional[str]:
        """which = 'j7' | 'gripper'. None = còn trả lời. Chờ tối đa wait_s: một vài lần đọc hụt không phải là chết.
        v0.32: 0.6 -> 1.5 s. Firmware coi servo mất 5 lần đọc liền (~0.3 s) là chết và từ đó chỉ hỏi lại mỗi 0.5 s, nên 0.6 s chỉ
        đủ một lần hỏi lại; 1.5 s đủ hai đến ba lần."""
        bit, name = {"j7": (6, "servo J7"), "gripper": (7, "servo gripper")}[which]
        t_end = time.time() + wait_s
        while not (self.state().online >> bit) & 1:
            if time.time() >= t_end:
                return f"{name} KHÔNG TRẢ LỜI (bus servo treo hoặc mất nguồn); xem pc_tool.py <cổng> linkdiag và servo-log"
            time.sleep(0.02)
        return None

    # ------------------------------------------------------------ v0.29: robot có chạy được quỹ đạo lúc này không
    def ready_problem(self, stale_s: float = 0.5, require_homed: bool = True, wait_s: float = PATIENCE_S) -> Optional[str]:
        """Như ready_now(), nhưng lý do có thể tự hết (telemetry vừa trễ, driver / servo J7 vừa im lặng) thì chờ tối đa wait_s.
        Chưa homing, đang homing: báo ngay."""
        t_end = time.time() + wait_s
        while True:
            bad, transient = self.ready_now(stale_s, require_homed)
            if bad is None or not transient or time.time() >= t_end:
                return bad
            time.sleep(0.03)

    def ready_now(self, stale_s: float = 0.5, require_homed: bool = True):
        """(None, False) = chạy được; ngược lại (vì sao, có thể tự hết không)."""
        """None = chạy được. Ngược lại: một câu nói rõ vì sao, khớp nào, làm gì. Firmware >= v0.29 tự báo lý do trong
        telemetry (cùng bảng luật mà MCU dùng để nhận / từ chối); firmware cũ: chỉ xét cờ homing và servo J7."""
        if self.hold:
            return self.hold, False
        s = self.state()
        if not s.stamp or time.time() - s.stamp > stale_s:
            return "không có telemetry mới từ MCU: kiểm tra cáp UART / nguồn STM32", True
        block = s.raw.get("motion_block", 0) if s.raw.get("motion_state", 0) else (0 if s.homed else MR_NOT_HOMED)
        if block == MR_NOT_HOMED and not require_homed and not s.raw.get("motion_state", 0):
            block = 0                                        # robot ảo / firmware cũ: MCU không chặn
        if block and block != MR_J7:
            joints = 0
            if s.raw.get("motion_state", 0):
                try:
                    _, m = self.link.motion_status(timeout=0.3)
                    if m and m["block"] == block:
                        joints = m["block_joints"]
                except Exception:                            # noqa: BLE001 - chỉ thiếu tên khớp
                    pass
            return "robot chưa sẵn sàng, " + reason_text(block, joints), block not in (MR_NOT_HOMED, MR_SEQ, MR_ESTOP)
        return self.servo_problem("j7", 0.0), True

    def gripper_result(self, timeout_s: float = 3.0) -> tuple[bool, str]:
        """Sau khi hết thời gian chạy: chờ firmware kết luận trạng thái gripper từ vị trí ĐỌC VỀ (không tin riêng thời gian)."""
        t_end = time.time() + timeout_s
        while True:
            bad = self.servo_problem("gripper")
            if bad:
                return False, bad
            s = self.state()
            raw = s.raw or {}
            g = raw.get("grip_state")
            if g is None:
                return True, "firmware không báo trạng thái gripper"
            if g == 7 and 0 < raw.get("grip_cmd_us", 0) - s.gripper_us <= GRIP_NEAR_US:
                return True, "đang kẹp vật (kẹp nhẹ)"
            if g == 7:                                           # BỊ CHẶN / không nhúc nhích dù đã gửi lại lệnh
                return False, "gripper không tới được vị trí lệnh (bị chặn, hoặc không nhận lệnh)"
            if g not in (0, 1):                                  # 0 chưa rõ, 1 đang chạy
                return True, GRIP_STATE[g] if g < len(GRIP_STATE) else str(g)
            if time.time() >= t_end:
                return False, f"gripper không xác nhận tới vị trí (trạng thái: {GRIP_STATE[g]})"
            time.sleep(0.02)

    # ------------------------------------------------------------ thực thi quỹ đạo
    def busy(self) -> bool:
        return (self._runner is not None and self._runner.is_alive()) or self.online_active()

    # ------------------------------------------------------------ giai đoạn 3: điểm đặt trực tuyến
    def online_active(self) -> bool:
        r = self._online
        return r is not None and r.is_alive()

    def servo_push(self, q_deg, dt_ms: int = 10, prefill: int = 2, idle_s: float = 0.25, f1_vel_pct: float = 100.0,
                   f1_acc_factor: Optional[float] = None, f1_acc_dps2: float = 0.0):
        """Đẩy MỘT điểm đặt (7 góc °) của bộ điều khiển trực tuyến. Tự mở phiên TRAJ mới khi chưa có / phiên cũ đã
        kết thúc. Trả về (ok, lý do)."""
        if self._runner is not None and self._runner.is_alive():
            self._runner.join(0.5)                            # chế độ lai: quỹ đạo nạp trước vừa bị dừng, chờ nó kết thúc
            if self._runner.is_alive():
                return False, "đang chạy quỹ đạo khác"
        r = self._online
        if r is not None and r.is_alive() and r.ending:      # phiên cũ đang kết thúc: chờ nó xong rồi mở phiên mới
            r.join(1.0)
        if r is not None and not r.is_alive() and not getattr(r, "reported", False):
            r.reported = True
            err = r.status().get("err", "")
            if err:                                          # phiên trước hỏng: báo một lần cho bộ điều khiển dừng
                return False, err
        adopt, self._adopt = self._adopt, None
        if adopt is not None and time.time() - adopt["t"] < 1.0 and (r is None or not r.is_alive()):
            lim = JointLimits.default()                      # tiếp quản phiên của quỹ đạo nạp trước (không dừng)
            r = self._online = OnlineRunner(self.link, lim.vmax, lim.amax, adopt["dt_ms"], prefill, idle_s,
                                            acc_factor=f1_acc_factor, adopt=adopt)
            r.start()
        if r is None or not r.is_alive():
            lim = JointLimits.default()
            # F1: tốc độ trần của driver cho mọi lệnh FC trong phiên. Trần quá cao so với tốc độ thật
            # -> driver tới đích từng điểm sớm rồi hãm (tăng/hãm tốc mỗi nhịp = giật); xem online_f1_vel_pct
            vel = lim.vmax * max(5.0, min(100.0, f1_vel_pct)) / 100.0
            r = self._online = OnlineRunner(self.link, vel, lim.amax, dt_ms, prefill, idle_s,
                                            acc_factor=f1_acc_factor, acc_dps2=f1_acc_dps2)
            r.start()
        if r.push(q_deg):
            return True, ""
        # phiên vừa chuyển sang kết thúc giữa lúc kiểm ở trên và lúc đẩy: chờ nó đóng xong, mở phiên mới, KHÔNG bỏ điểm
        r.join(2.0)
        if r.is_alive():
            return False, "phiên trực tuyến cũ chưa đóng"
        lim = JointLimits.default()
        vel = lim.vmax * max(5.0, min(100.0, f1_vel_pct)) / 100.0
        r = self._online = OnlineRunner(self.link, vel, lim.amax, dt_ms, prefill, idle_s,
                                        acc_factor=f1_acc_factor, acc_dps2=f1_acc_dps2)
        r.start()
        return r.push(q_deg), ""

    def traj_scale(self, permille: int, ramp_ms: int):
        """v0.23 TRAJ_SCALE cho quỹ đạo nạp trước đang chạy. Trả về (trạng thái, dict)."""
        r = self._runner
        if r is None or not r.is_alive() or not hasattr(self.link, "traj_scale"):
            return "NO_TRAJ", {}
        self._trk_ok = False
        try:
            st, d = self.link.traj_scale(permille, ramp_ms, timeout=0.3)
        except TimeoutError:
            return "TIMEOUT", {}
        return st, d or {}

    def handoff(self, keep_s: float = 0.2, seamless: bool = True, ramp_ms: int = 400):
        """Chế độ lai (v0.22): quỹ đạo nạp trước đang chạy -> cắt bộ đệm MCU còn keep_s giây (TRAJ_TRIM).
        seamless=True: phiên vẫn mở, điểm trực tuyến đầu tiên (servo_push) gửi nối tiếp - robot không dừng.
        seamless=False: robot dừng êm dọc đường sau keep_s, rồi phiên trực tuyến mở phiên mới.
        Trả về (ok, lý do, dict TRAJ_TRIM + dt_ms, mode, end)."""
        r = self._runner
        if r is None or not r.is_alive() or not hasattr(r, "handoff"):
            return False, "không có quỹ đạo nạp trước đang chạy", None
        self._trk_traj = None                                 # từ đây các điểm không còn thuộc quỹ đạo nạp trước
        keep = int(round(keep_s / r.dt))
        # v0.23: robot đang bị TRAJ_SCALE làm chậm (giám sát lai phản ứng trước): nối tiếp -> báo hệ số để CBF-QP nhận
        # đúng vận tốc, rồi tăng lại 1000 ‰ theo dốc cho điểm trực tuyến; dừng êm -> bỏ hết điểm, dừng ngay tại chỗ.
        rate, scaled = 1000, False
        if hasattr(self.link, "traj_scale"):
            try:
                st, d = self.link.traj_scale(None, timeout=0.3)
                if st == "OK" and d:
                    rate = int(d.get("rate", 1000))                       # hệ số đang áp dụng
                    scaled = rate < 1000 or int(d.get("target", 1000)) < 1000
            except TimeoutError:
                pass
        if not seamless and ramp_ms > 0 and hasattr(self.link, "traj_scale"):     # scale_ramp_ms 0: tắt
            # dừng êm: dừng TRÊN đường theo dốc ngay (v0.23), không chạy nốt keep_s ở tốc độ cũ rồi mới phanh
            try:
                st, d = self.link.traj_scale(0, ramp_ms, timeout=0.3)
                if st == "OK":
                    scaled = True
            except TimeoutError:
                pass
        if scaled and not seamless:
            # đang dốc về 0 (TRAJ_SCALE): chỉ giữ số điểm robot còn đi trong phần dốc còn lại (~ r·T_dốc/2), END +
            # hệ số 0 thì MCU tự kết thúc phiên (v0.23) -> dừng êm dọc đường, không chạy nốt keep_s ở tốc độ cũ
            keep = int(math.ceil(rate / 1000.0 * ramp_ms / 1000.0 / r.dt / 2.0)) + 1
        info = r.handoff(keep, end=not seamless)
        if info is None:
            return False, "MCU không thực hiện TRAJ_TRIM (firmware < v0.22?)", None
        info["rate"] = rate
        if scaled and seamless:
            try:
                self.link.traj_scale(1000, ramp_ms, timeout=0.3)
            except TimeoutError:
                pass
        if seamless:
            self._adopt = dict(info, t=time.time())
        r.join(4.0)
        return True, "", info

    def servo_vlim(self, pct: int):
        r = self._online
        if r is not None and r.is_alive():
            r.set_vlim(pct)

    def adopt_pending(self):
        a = self._adopt
        return a if a is not None and time.time() - a["t"] < 1.0 else None

    def servo_status(self) -> dict:
        r = self._online
        return r.status() if r is not None else {"alive": False, "lead": 0, "state": 0}

    def execute(self, times: Sequence[float], positions_deg, velocities_dps=None,
                accelerations_dps2=None, gripper_events: Sequence[tuple] = (),
                on_progress: Optional[Callable[[float, float], None]] = None,
                wait: bool = True, timeout: Optional[float] = None):
        """Chạy quỹ đạo (t_k [s], q_k [°], tuỳ chọn v_k [°/s]). gripper_events: [(t, us), ...].
        wait=True: chờ xong, trả về (ok, thông báo). wait=False: trả về ngay (dùng result())."""
        if self._runner is not None and self._done.is_set():
            self._runner.join(PATIENCE_S)                     # v0.32: đã báo kết quả nhưng luồng chưa thoát hẳn (máy bận) không phải là bận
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
        if self.timing == "scurve" and v is not None:
            # (robot7dof_bridge) nhanh nhất trong ba luật, cùng giữ đường đi: chữ S, bậc 5 (cùng giới hạn đỉnh v/a của
            # quỹ đạo gửi tới) và thời gian MoveIt + lọc FIR (lệch đường ≤ fir_max_dev_deg). Đường gấp khúc làm chữ S /
            # bậc 5 phải chạy chậm cả đoạn (tốc độ đỉnh ở giữa đường đi qua chỗ cong), FIR chỉ thêm 2 x bề rộng lọc.
            cands = []
            ts_s, qs_s, T = retime_scurve(t, p, v, a, self.dt)
            cands.append((T, ts_s, qs_s, f"luật thời gian chữ S ({t[-1]:.2f} s -> {T:.2f} s)"))
            ts_q, qs_q, Tq = retime_quintic(t, p, v, a, self.dt)
            cands.append((Tq, ts_q, qs_q, f"luật thời gian bậc 5 ({t[-1]:.2f} s -> {Tq:.2f} s)"))
            if a is not None:
                _, qf = quintic_resample(t, p, v, a, self.dt)
            else:
                _, qf = hermite_resample(t, p, v, self.dt)
            qf, w, dev = fir_smooth(qf, self.dt, self.fir_width_s, 2, self.fir_max_dev_deg)
            qf, _ = timing.stretch_to_cap(qf, self.dt, ACC_CAP)      # luật này trước 25/12 không có trần gia tốc
            tf = np.arange(len(qf)) * self.dt
            cands.append((tf[-1], tf, qf, f"thời gian MoveIt + lọc FIR 2x{w * 1000:.0f} ms ({t[-1]:.2f} s -> "
                                          f"{tf[-1]:.2f} s, lệch đường {dev:.2f}°)"))
            _, ts, qs, self.interp = min(cands, key=lambda c: c[0])
            done = True
        if done:
            pass
        elif self.timing in ("quintic", "auto") and v is not None:   # (robot7dof_bridge) đường MoveIt + luật bậc 5
            ts_q, qs_q, T = retime_quintic(t, p, v, a, self.dt)
            if self.timing == "quintic" or T <= self.quintic_max_ratio * t[-1]:
                ts, qs = ts_q, qs_q
                self.interp = f"luật thời gian bậc 5 ({t[-1]:.2f} s -> {T:.2f} s)"
                done = True
        if done:
            pass
        elif self.timing in ("fir", "auto", "scurve") and v is not None:   # đường có góc gấp: thời gian MoveIt + FIR
            if a is not None:
                ts, qs = quintic_resample(t, p, v, a, self.dt)
            else:
                ts, qs = hermite_resample(t, p, v, self.dt)
            qs, w, dev = fir_smooth(qs, self.dt, self.fir_width_s, 2, self.fir_max_dev_deg)
            qs, _ = timing.stretch_to_cap(qs, self.dt, ACC_CAP)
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

        self._adopt = None
        self._trk_samples, self._trk_traj, self._trk_ok = [], tt, True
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
        if self._online is not None:
            self._online.stop()
        if not safe_stop(self.link):                          # các luồng gửi quỹ đạo cũng tự gửi STOP khi thoát
            self.on_log("MCU không xác nhận lệnh STOP: kiểm tra cáp UART (mất liên lạc thì robot tự đứng ở điểm cuối đã nhận)", True)
            return False
        return True

    # ------------------------------------------------------------ lệnh khác
    def gripper(self, us: int, t_ms: int = 400):
        """Không ném TimeoutError (v0.32): trạng thái "TIMEOUT" khi MCU không trả lời dù đã gửi lại."""
        t_end = time.time() + PATIENCE_S
        while True:
            try:
                r = self.link.servo_move(1, int(us), t_ms)
            except TimeoutError:
                r = ("TIMEOUT", b"")
            if r[0] not in ("ERR_BUSY", "TIMEOUT") or time.time() >= t_end:
                return r
            time.sleep(0.05)

    def home(self, action: str = "start"):
        try:
            return self.link.home_seq(action)
        except TimeoutError:
            return "TIMEOUT", b""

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
