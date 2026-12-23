#!/usr/bin/env python3
"""
trajectory.py - quy hoạch quỹ đạo nhiều điểm trong KHÔNG GIAN KHỚP bằng đa thức bậc 5.

Ý tưởng
-------
Hành trình đi qua các điểm W0 -> W1 -> ... -> Wn (mỗi điểm = 7 góc khớp, độ).
Mỗi đoạn Wk -> Wk+1 là một đa thức bậc 5 cho từng khớp:

    q(t) = c0 + c1 t + c2 t^2 + c3 t^3 + c4 t^4 + c5 t^5 ,  0 <= t <= Tk

6 hệ số được xác định từ 6 điều kiện biên: vị trí, vận tốc, gia tốc ở đầu và
cuối đoạn. Nhờ vậy vị trí, vận tốc VÀ gia tốc liên tục qua mọi điểm (không giật).

  - Điểm đầu, điểm cuối, điểm có thời gian dừng (dwell): v = 0, a = 0.
  - Điểm trung gian: robot ĐI QUA, không dừng. Vận tốc tại đó chọn theo quy tắc
    heuristic (Craig/Spong): trung bình độ dốc 2 đoạn kề nếu cùng dấu, ngược dấu
    (khớp đổi chiều) thì v = 0. Gia tốc tại điểm trung gian = 0.
  - Thời gian mỗi đoạn Tk: bắt đầu từ cận dưới của đa thức bậc 5 nghỉ-nghỉ
        v_peak = 1.875 Δq / T ,  a_peak = 5.7735 Δq / T^2
    rồi lặp: lấy mẫu đoạn, nếu vận tốc/gia tốc của khớp nào vượt giới hạn
    (vmax, amax x speed_pct) thì kéo dài Tk theo tỉ lệ vượt, tính lại vận tốc
    điểm giữa, cho tới khi mọi khớp nằm trong giới hạn.

Kết quả được lấy mẫu đều (mặc định dt = 20 ms = 50 Hz) để stream xuống STM32
qua bộ đệm quỹ đạo (TRAJ_POINTS): đó là các "điểm trung gian" làm mượt chuyển động.

Dùng độc lập:
    python trajectory.py demo               # lập quỹ đạo mẫu và vẽ đồ thị
    python trajectory.py duong_di.json      # lập quỹ đạo từ file điểm và vẽ
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np

if __package__:                                      # luôn lấy file CÙNG THƯ MỤC, không lẫn với bản đã cài cũ hơn
    from . import robot_const as rc
else:
    import robot_const as rc

NUM_JOINTS = 7
JOINT_NAMES = [f"J{i + 1}" for i in range(NUM_JOINTS)]

# ---- Giới hạn mặc định = bảng khớp của firmware (robot.c), lấy qua robot_const.py ----
DEFAULT_VMAX = list(rc.VMAX_DPS)                     # °/s
DEFAULT_AMAX = [*rc.ACC_DPS2, 360]                   # °/s²  (J7 servo: chọn mềm, firmware không có số này)
DEFAULT_QMIN = list(rc.QMIN_DEG)
DEFAULT_QMAX = list(rc.QMAX_DEG)

# Hệ số của đa thức bậc 5 nghỉ-nghỉ: v_peak = K_V Δq/T, a_peak = K_A Δq/T²
K_V = 1.875
K_A = 10.0 / math.sqrt(3.0)      # 5.7735


class PlanError(Exception):
    """Không lập được quỹ đạo (vượt giới hạn khớp, dữ liệu sai...)."""


@dataclass
class JointLimits:
    vmax: np.ndarray
    amax: np.ndarray
    qmin: np.ndarray
    qmax: np.ndarray

    @staticmethod
    def default() -> "JointLimits":
        return JointLimits(np.array(DEFAULT_VMAX, float), np.array(DEFAULT_AMAX, float),
                           np.array(DEFAULT_QMIN, float), np.array(DEFAULT_QMAX, float))


@dataclass
class Waypoint:
    q: List[float]                       # 7 góc khớp (độ)
    dwell: float = 0.0                   # dừng tại điểm này (s); > 0 thì v = a = 0 tại đây
    gripper_us: Optional[int] = None     # xung gripper gửi khi TỚI điểm này (None = giữ nguyên)
    name: str = ""

    def to_dict(self) -> dict:
        d = {"q": [round(float(x), 3) for x in self.q], "dwell": self.dwell}
        if self.gripper_us is not None:
            d["gripper"] = int(self.gripper_us)
        if self.name:
            d["name"] = self.name
        return d

    @staticmethod
    def from_dict(d: dict) -> "Waypoint":
        q = [float(x) for x in d["q"]]
        if len(q) != NUM_JOINTS:
            raise PlanError(f"Mỗi điểm phải có {NUM_JOINTS} góc khớp, nhận {len(q)}")
        g = d.get("gripper")
        return Waypoint(q, float(d.get("dwell", 0.0)), int(g) if g is not None else None, d.get("name", ""))


def quintic_coeffs(q0, v0, a0, q1, v1, a1, T) -> np.ndarray:
    """Hệ số [c0..c5] của đa thức bậc 5, vector hoá theo khớp. Trả về mảng (7, 6)."""
    q0, v0, a0, q1, v1, a1 = np.broadcast_arrays(*(np.asarray(x, float) for x in (q0, v0, a0, q1, v1, a1)))
    dq = q1 - q0
    T2, T3, T4, T5 = T * T, T ** 3, T ** 4, T ** 5
    c0 = q0
    c1 = v0
    c2 = a0 / 2.0
    c3 = (20 * dq - (8 * v1 + 12 * v0) * T - (3 * a0 - a1) * T2) / (2 * T3)
    c4 = (-30 * dq + (14 * v1 + 16 * v0) * T + (3 * a0 - 2 * a1) * T2) / (2 * T4)
    c5 = (12 * dq - 6 * (v1 + v0) * T - (a0 - a1) * T2) / (2 * T5)
    return np.stack([c0, c1, c2, c3, c4, c5], axis=1)


def _eval_poly(c: np.ndarray, tau: np.ndarray):
    """c: (7, 6); tau: (M,). Trả về q, qd, qdd dạng (M, 7)."""
    tau = np.asarray(tau, float)[:, None]
    q = c[:, 0] + tau * (c[:, 1] + tau * (c[:, 2] + tau * (c[:, 3] + tau * (c[:, 4] + tau * c[:, 5]))))
    qd = c[:, 1] + tau * (2 * c[:, 2] + tau * (3 * c[:, 3] + tau * (4 * c[:, 4] + tau * 5 * c[:, 5])))
    qdd = 2 * c[:, 2] + tau * (6 * c[:, 3] + tau * (12 * c[:, 4] + tau * 20 * c[:, 5]))
    return q, qd, qdd


@dataclass
class Segment:
    t0: float
    T: float
    coeffs: np.ndarray          # (7, 6)
    kind: str = "move"          # "move" hoặc "dwell"


@dataclass
class Trajectory:
    segments: List[Segment]
    waypoints: List[Waypoint]
    arrive_times: List[float]           # thời điểm tới từng điểm
    speed_pct: float
    limits: JointLimits
    events: List[tuple] = field(default_factory=list)   # (t, "gripper", us)

    @property
    def duration(self) -> float:
        s = self.segments[-1]
        return s.t0 + s.T

    def evaluate(self, t: np.ndarray):
        """q, qd, qdd tại các thời điểm t (mảng) -> 3 mảng (M, 7); t là số -> 3 vector (7,)."""
        scalar = np.ndim(t) == 0
        t = np.clip(np.atleast_1d(np.asarray(t, float)), 0.0, self.duration)
        starts = np.array([s.t0 for s in self.segments])
        idx = np.clip(np.searchsorted(starts, t, side="right") - 1, 0, len(self.segments) - 1)
        q = np.empty((len(t), NUM_JOINTS)); qd = np.empty_like(q); qdd = np.empty_like(q)
        for k in np.unique(idx):
            m = idx == k
            s = self.segments[k]
            q[m], qd[m], qdd[m] = _eval_poly(s.coeffs, t[m] - s.t0)
        return (q[0], qd[0], qdd[0]) if scalar else (q, qd, qdd)

    def sample(self, dt: float):
        """Lấy mẫu đều với bước dt (s); luôn có điểm cuối. Trả về t, q, qd, qdd."""
        n = int(math.floor(self.duration / dt + 1e-9))
        t = np.arange(n + 1) * dt
        if self.duration - t[-1] > 1e-9:
            t = np.append(t, self.duration)
        q, qd, qdd = self.evaluate(t)
        return t, q, qd, qdd

    def peaks(self, dt: float = 0.005):
        _, q, qd, qdd = self.sample(dt)
        return np.abs(qd).max(axis=0), np.abs(qdd).max(axis=0), q.min(axis=0), q.max(axis=0)

    def summary(self) -> str:
        vp, ap, qlo, qhi = self.peaks()
        vlim = self.limits.vmax * self.speed_pct / 100.0
        alim = self.limits.amax * self.speed_pct / 100.0
        lines = [f"Tổng thời gian: {self.duration:.2f} s, {len(self.waypoints)} điểm, "
                 f"{sum(1 for s in self.segments if s.kind == 'move')} đoạn, tốc độ {self.speed_pct:.0f}%"]
        for j in range(NUM_JOINTS):
            lines.append(f"  {JOINT_NAMES[j]}: v_max {vp[j]:6.1f}/{vlim[j]:5.1f} °/s   "
                         f"a_max {ap[j]:6.1f}/{alim[j]:5.1f} °/s²   "
                         f"q ∈ [{qlo[j]:7.2f}, {qhi[j]:7.2f}]")
        return "\n".join(lines)


def _via_velocities(Q: np.ndarray, T: np.ndarray, stop: np.ndarray) -> np.ndarray:
    """Vận tốc tại các điểm. Q (N,7), T (N-1,), stop (N,) bool = điểm phải dừng."""
    N = len(Q)
    V = np.zeros_like(Q)
    slopes = np.diff(Q, axis=0) / T[:, None]           # (N-1, 7)
    for k in range(1, N - 1):
        if stop[k]:
            continue
        s1, s2 = slopes[k - 1], slopes[k]
        same = (np.sign(s1) == np.sign(s2)) & (s1 != 0) & (s2 != 0)
        V[k] = np.where(same, 0.5 * (s1 + s2), 0.0)
    return V


def plan(waypoints: Sequence[Waypoint], limits: Optional[JointLimits] = None,
         speed_pct: float = 50.0, min_seg_time: float = 0.3, max_iter: int = 30) -> Trajectory:
    """Lập quỹ đạo đa thức bậc 5 đi qua các điểm."""
    limits = limits or JointLimits.default()
    if not 1 <= speed_pct <= 100:
        raise PlanError("speed_pct phải trong 1..100")
    if len(waypoints) < 2:
        raise PlanError("Cần ít nhất 2 điểm")

    # Gộp các điểm trùng nhau liên tiếp (cộng dồn dwell)
    wps: List[Waypoint] = []
    for w in waypoints:
        if wps and np.allclose(wps[-1].q, w.q, atol=1e-6):
            wps[-1].dwell += w.dwell
            if w.gripper_us is not None:
                wps[-1].gripper_us = w.gripper_us
        else:
            wps.append(Waypoint(list(w.q), w.dwell, w.gripper_us, w.name))
    if len(wps) < 2:
        raise PlanError("Các điểm đều trùng nhau")

    Q = np.array([w.q for w in wps], float)
    for k, q in enumerate(Q):                                   # điểm phải nằm trong giới hạn
        bad = np.where((q < limits.qmin - 1e-9) | (q > limits.qmax + 1e-9))[0]
        if len(bad):
            j = bad[0]
            raise PlanError(f"Điểm {k + 1}: {JOINT_NAMES[j]} = {q[j]:.2f}° ngoài giới hạn "
                            f"[{limits.qmin[j]:.0f}, {limits.qmax[j]:.0f}]")

    vmax = limits.vmax * speed_pct / 100.0
    amax = limits.amax * speed_pct / 100.0
    stop = np.array([i == 0 or i == len(wps) - 1 or wps[i].dwell > 0 for i in range(len(wps))])

    # 1. Thời gian ban đầu: cận dưới của đa thức nghỉ-nghỉ
    dQ = np.abs(np.diff(Q, axis=0))
    T = np.maximum.reduce([np.full(len(dQ), min_seg_time),
                           (K_V * dQ / vmax).max(axis=1),
                           np.sqrt(K_A * dQ / amax).max(axis=1)])

    # 2. Lặp: tính vận tốc điểm giữa, kiểm tra đỉnh v/a từng đoạn, kéo dài đoạn vượt
    tau01 = np.linspace(0.0, 1.0, 101)
    for _ in range(max_iter):
        V = _via_velocities(Q, T, stop)
        changed = False
        for k in range(len(T)):
            c = quintic_coeffs(Q[k], V[k], 0, Q[k + 1], V[k + 1], 0, T[k])
            _, qd, qdd = _eval_poly(c, tau01 * T[k])
            r = max((np.abs(qd).max(axis=0) / vmax).max(),
                    np.sqrt((np.abs(qdd).max(axis=0) / amax).max()))
            if r > 1.0 + 1e-3:
                T[k] *= r * 1.02
                changed = True
        if not changed:
            break
    else:
        raise PlanError("Không hội tụ khi co giãn thời gian - thử giảm số điểm hoặc tăng speed_pct")

    # 3. Ghép các đoạn theo trục thời gian, chèn đoạn dừng
    segs: List[Segment] = []
    arrive: List[float] = []
    events: List[tuple] = []
    t = 0.0

    def add_arrival(k: int):
        nonlocal t
        arrive.append(t)
        if wps[k].gripper_us is not None:
            events.append((t, "gripper", int(wps[k].gripper_us)))
        if wps[k].dwell > 0:
            c = np.zeros((NUM_JOINTS, 6)); c[:, 0] = Q[k]
            segs.append(Segment(t, wps[k].dwell, c, "dwell"))
            t += wps[k].dwell

    add_arrival(0)
    for k in range(len(T)):
        c = quintic_coeffs(Q[k], V[k], 0, Q[k + 1], V[k + 1], 0, T[k])
        segs.append(Segment(t, float(T[k]), c, "move"))
        t += float(T[k])
        add_arrival(k + 1)

    traj = Trajectory(segs, wps, arrive, speed_pct, limits, events)

    # 4. Kiểm tra giới hạn vị trí trên toàn quỹ đạo (đa thức có thể vọt lố giữa 2 điểm)
    _, _, qlo, qhi = traj.peaks()
    for j in range(NUM_JOINTS):
        if qlo[j] < limits.qmin[j] - 1e-6 or qhi[j] > limits.qmax[j] + 1e-6:
            raise PlanError(f"Quỹ đạo của {JOINT_NAMES[j]} vọt ra ngoài giới hạn "
                            f"([{qlo[j]:.2f}, {qhi[j]:.2f}] so với [{limits.qmin[j]:.0f}, {limits.qmax[j]:.0f}]). "
                            f"Thêm điểm trung gian hoặc đặt điểm xa giới hạn hơn.")
    return traj


# ------------------------------ tiện ích file ---------------------------------
def load_waypoints(path: str):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    wps = [Waypoint.from_dict(x) for x in d["waypoints"]]
    return wps, float(d.get("speed_pct", 50))


def save_waypoints(path: str, wps: Sequence[Waypoint], speed_pct: float):
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"speed_pct": speed_pct, "waypoints": [w.to_dict() for w in wps]},
                  f, ensure_ascii=False, indent=2)


def plot(traj: Trajectory, dt: float = 0.02, joints=range(NUM_JOINTS), fig=None, show_samples=True):
    """Vẽ q, q', q'' theo thời gian; đánh dấu thời điểm tới từng điểm."""
    import matplotlib.pyplot as plt
    t, q, qd, qdd = traj.sample(max(0.005, traj.duration / 1500.0))   # <= ~1500 điểm/đường
    ts, qs, _, _ = traj.sample(dt)
    if fig is None:
        fig = plt.figure(figsize=(11, 8))
    fig.clear()
    axs = fig.subplots(3, 1, sharex=True)
    for j in joints:
        line, = axs[0].plot(t, q[:, j], label=JOINT_NAMES[j], lw=1.6)
        if show_samples and len(ts) <= 400:
            axs[0].plot(ts, qs[:, j], ".", ms=2.5, color=line.get_color())
        axs[1].plot(t, qd[:, j], lw=1.4, color=line.get_color())
        axs[2].plot(t, qdd[:, j], lw=1.2, color=line.get_color())
    for ta in traj.arrive_times:
        for ax in axs:
            ax.axvline(ta, color="0.75", lw=0.8, ls="--", zorder=0)
    axs[0].set_ylabel("Góc khớp q (°)")
    axs[1].set_ylabel("Vận tốc (°/s)")
    axs[2].set_ylabel("Gia tốc (°/s²)")
    axs[2].set_xlabel("Thời gian (s)")
    handles, labels = axs[0].get_legend_handles_labels()
    fig.legend(handles, labels, ncol=len(labels), fontsize=8, loc="upper center", frameon=False)
    for ax in axs:
        ax.grid(alpha=0.3)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    return fig


DEMO_WAYPOINTS = [
    Waypoint([0, 0, 0, 0, 0, 0, 0], name="Bắt đầu"),
    Waypoint([30, 40, 30, -20, 0, -30, 0], name="Trên vật"),
    Waypoint([30, 55, 45, -25, 0, -40, 20], dwell=0.8, gripper_us=2100, name="Gắp"),
    Waypoint([0, 35, 25, -10, 30, -20, 0], name="Qua vật cản"),
    Waypoint([-40, 50, 40, -20, 0, -35, -30], dwell=0.8, gripper_us=1500, name="Thả"),
    Waypoint([0, 0, 0, 0, 0, 0, 0], name="Về"),
]


if __name__ == "__main__":
    import matplotlib.pyplot as plt
    if len(sys.argv) < 2 or sys.argv[1] == "demo":
        wps, pct = DEMO_WAYPOINTS, 50.0
    else:
        wps, pct = load_waypoints(sys.argv[1])
    tr = plan(wps, speed_pct=pct)
    print(tr.summary())
    plot(tr)
    out = sys.argv[2] if len(sys.argv) > 2 else None
    if out:
        plt.savefig(out, dpi=110)
    else:
        plt.show()
