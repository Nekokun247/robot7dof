"""Thử nhiều vật cản ĐỘNG ngẫu nhiên, không cần ROS / MoveIt: đo tỉ lệ va chạm và khoảng cách nhỏ nhất theo tốc độ vật cản.

    python3 test/dyn_bench.py -n 40 --speeds 0.1 0.2 0.3 --modes none stop online --csv kq.csv
    python3 test/dyn_bench.py ... --rate 30                                              # camera nhánh thị giác mới (>= 25 Hz)

Mỗi ca: tay đi đường khớp A -> B (đoạn mang vật của cảnh D01); một cột vuông 50..80 mm vào từ bên trái hoặc bên phải (lệch
tối đa 15° so với trục y; trước là cột nhôm, sau là đế robot nên không có vật vào), nhắm đúng chỗ một khâu (khuỷu, cổ tay, đầu
công cụ) sẽ có mặt. Ba kiểu: cross (đi xuyên qua), stopmid (đứng lại 2.5 s ngay đó rồi đi tiếp), charge (dừng cách tâm khâu 90 mm, giữ 2 s, rút ra).
Cách phản ứng:
  none    không phản ứng (mốc so sánh: nếu cứ đi thì có đâm không)
  stop    mặc định của pick_place: khối camera vào Planning Scene, phần đường còn lại hỏng thì dừng, cảnh trống thì đi tiếp (không lập lại đường)
  online-noesc / -nossm / -nopred   như online nhưng bỏ: chọn hướng né (escape.py) / giới hạn tốc độ SSM và tầng giám sát / vận tốc vật cản
  online-slowho / -30hz             như online nhưng chuyển giao chậm như trước 26/12/2026 (0.43 s) / camera 30 Hz
  online  --online: OnlineExec.threat / slow_scale -> chuyển giao -> OnlineTracker (CBF-QP + SSM) -> ServoGuard, đúng mã đang chạy trên robot
Mô hình thời gian: camera (nhịp, trễ, nhiễu, bộ bám thật của obstacle_detector), chuyển giao HANDOFF_S, bộ đệm MCU 8 điểm, trễ driver 15 ms.
Khoảng cách đo trên mesh thật của robot với vị trí thật của vật (không nhiễu, không trễ). Robot theo sát lệnh: không mô hình hoá quán tính."""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_dynamic import DESC, robot_model                                          # noqa: E402
from robot7dof_bridge import geom, kin                                        # noqa: E402
from robot7dof_bridge.dyn_obstacles import (DynObstacle, ObstacleStore, dyn_proximities,  # noqa: E402
                                            parse_obstacles_json, predicted_boxes)
from robot7dof_bridge.online_cbf import OnlineParams, OnlineTracker           # noqa: E402
from robot7dof_bridge.online_exec import LEAD_TARGET, MAX_BURST, ClearWait, OnlineExec, stop_ramp_ms   # noqa: E402
from robot7dof_bridge.path_timing import run_law                              # noqa: E402
from robot7dof_bridge.servo_guard import ServoGuard                           # noqa: E402
from robot7dof_bridge.vision_scene_sync import box_from_obstacle              # noqa: E402

DT = 0.01
DRIVER_S = 0.015
STOP_RAMP_S = 0.10                 # scale_stop_ms
WATCH_S = 0.03                     # chu kỳ canh của MotionExec
AHEAD = (0.0, 0.3, 0.6, 1.0)
Q_A = np.array([0.61, 0.67, -0.28, -0.36, 0.08, -0.53, 0.37])
Q_B = np.array([-0.39, 0.38, -0.09, 0.14, -0.10, -0.76, 0.50])
T_BW = np.eye(4)                  # world -> base_link, đặt trong setup()
FRAMES = {"elbow": 4, "wrist": 6, "tool": 8}
KINDS = ("cross", "stopmid", "charge")
SKEW = math.radians(15.0)
COLUMN = np.array([0.52, 0.0])     # cột nhôm khung camera, hệ base (world (590, 250) mm)


def setup():
    """Mô hình va chạm của robot; hệ world như trong Planning Scene."""
    sg = geom.SceneGeom(robot_model())
    with open(os.path.join(DESC, "..", "robot7dof_moveit_config", "config", "robot7dof.srdf"), encoding="utf-8") as f:
        sg.acm = geom.ACM.from_srdf(f.read())                 # các cặp khâu kề nhau được chạm
    T_BW[:] = np.linalg.inv(sg.robot.link_poses(np.zeros(7))["base_link"])
    return sg


class Obstacle:
    """Cột vuông đi thẳng theo hướng u, tới điểm target (hệ world) lúc t_hit."""

    def __init__(self, kind, target, u, v, t_hit, D0, side, top):
        self.kind, self.u, self.v, self.D0 = kind, u, v, D0
        self.size = np.array([side, side, top])
        stop = D0 - (0.09 if kind == "charge" else 0.0)
        self.t0 = t_hit - stop / v
        self.p0 = np.array([target[0], target[1], top / 2.0]) - u * D0
        self.stop, self.hold = stop, {"cross": 0.0, "stopmid": 2.5, "charge": 2.0}[kind]

    def state(self, t):
        s = max(0.0, t - self.t0) * self.v
        t1 = self.stop / self.v
        after = t - self.t0 - t1 - self.hold
        if self.kind != "cross" and s > self.stop:
            back = self.kind == "charge"
            s = self.stop if after <= 0 else self.stop + (-1 if back else 1) * after * self.v
        if s <= 0.0 or s >= 2 * self.D0:
            return self.p0 + self.u * min(max(s, 0.0), 2 * self.D0), np.zeros(3)
        mv = 0.0 < s < 2 * self.D0 and not (self.kind != "cross" and s == self.stop)
        sg = -1.0 if self.kind == "charge" and after > 0 else 1.0
        return self.p0 + self.u * s, (sg * self.v * self.u if mv else np.zeros(3))


class Camera:
    def __init__(self, ob, rate, latency, noise, rng):
        self.ob, self.T, self.lat, self.noise, self.rng = ob, 1.0 / rate, latency, noise, rng
        self.t_next, self.queue, self.prev, self.v, self.n_mov = rng.uniform(0, 1.0 / rate), [], None, np.zeros(3), 0
        self.vstd = max(0.01, noise * min(rate, 30.0) * 0.5)

    def poll(self, t):
        """Các tin tới lúc t: [dict /obstacles/json]."""
        if t >= self.t_next:
            self.t_next += self.T
            c, _ = self.ob.state(t)
            m = c + self.rng.normal(0, self.noise, 3)
            if self.prev is not None:
                self.v = 0.6 * self.v + 0.4 * (m - self.prev) / self.T
            self.prev = m
            self.n_mov = self.n_mov + 1 if np.linalg.norm(self.v) >= 0.03 else 0
            mv = self.n_mov >= 2
            self.queue.append((t + self.lat, {"stamp": t, "obstacles": [{
                "id": 1, "center_world_mm": list(1000 * m), "size_mm": list(1000 * self.ob.size), "yaw_world_deg": 0.0,
                "vel_world_mps": list(self.v if mv else np.zeros(3)), "vel_std_mps": self.vstd, "is_moving": bool(mv),
                "motion": "moving" if mv else "static"}]}))
        out = [m for ta, m in self.queue if ta <= t]
        self.queue = [x for x in self.queue if x[0] > t]
        return out


class TrackerCamera(Camera):
    """Như Camera nhưng vận tốc và cờ "đang chạy" lấy từ đúng bộ bám của obstacle_detector (robot7dof_vision/obstacles.Tracker, tham số mặc định của
    node). Bộ lọc thô của Camera ở 30 Hz báo vật ĐỨNG YÊN là đang chạy ở 57 % số khung, robot thử nghiệm đứng chờ mãi; bộ bám thật thì không."""

    def __init__(self, *a):
        super().__init__(*a)
        sys.path.insert(0, os.path.join(DESC, "..", "robot7dof_vision"))
        from robot7dof_vision.obstacles import Obstacle as Seen
        from robot7dof_vision.obstacles import Tracker
        self.Seen, self.tr = Seen, Tracker(match_m=0.03, confirm=3, confirm_moving=2, hold=5, default_dt=self.T)

    def poll(self, t):
        if t >= self.t_next:
            self.t_next += self.T
            c, _ = self.ob.state(t)
            m, sz = c + self.rng.normal(0, self.noise, 3), 1000.0 * self.ob.size
            seen = self.Seen(m, m + [0, 0, sz[2] / 2000.0], tuple(sz), 0.0, np.eye(3), 4000, False, None)
            out = [{"id": i, "center_world_mm": list(1000 * o.center_cam), "size_mm": list(o.size_mm), "yaw_world_deg": math.degrees(o.yaw_rad),
                    "vel_world_mps": list(o.vel_cam if o.is_moving else np.zeros(3)), "vel_std_mps": float(o.vel_std_mps), "is_moving": bool(o.is_moving),
                    "motion": "moving" if o.is_moving else "static"} for i, o in self.tr.update([seen], t + 1.0)]
            self.queue.append((t + self.lat, {"stamp": t, "obstacles": out}))
        out = [m for ta, m in self.queue if ta <= t]
        self.queue = [x for x in self.queue if x[0] > t]
        return out


def truth(sg, q, ob, t):
    c, v = ob.state(t)
    o = DynObstacle("o", c, ob.size, 0.0, v, 0.0, t, False, "static")
    pr = [x for x in dyn_proximities(sg, q, [o], t, T_BW, max_distance=1.5) if x.k >= 1]
    return min(pr, key=lambda x: x.d)


def make_exec(clock, ssm=True):
    """OnlineExec không có ROS: chỉ các hàm quyết định (threat, clearance, slow_scale)."""
    ox = object.__new__(OnlineExec)
    ox.store, ox._T, ox.now = ObstacleStore(0.5, True), T_BW, clock
    p = OnlineParams()
    p.a_brake = np.full(7, math.radians(120.0))
    p.a_max = np.minimum(p.a_max, 0.95 * p.a_brake)
    p.cbf.qd_scale = min(p.cbf.qd_scale, 1.0 / 1.3)
    p.use_ssm = ssm
    ox.p = p
    return ox


def run_case(sg, ob, mode, rate, latency, noise, seed, handoff_s, speed=0.5, t_max=16.0, trace=None, escape=True, ssm=True, predict=True,
             tracker=True):
    rng = np.random.default_rng(seed)
    cam = (TrackerCamera if tracker else Camera)(ob, rate, latency, noise, rng)
    clk = [0.0]
    ox = make_exec(lambda: clk[0], ssm)
    qs = Q_A + np.linspace(0, 1, 80)[:, None] * (Q_B - Q_A)
    ts, _, _ = run_law(qs, speed)
    at = lambda s: np.array([np.interp(s, ts, qs[:, j]) for j in range(7)])      # noqa: E731
    s_path, scale, target, ramp = 0.0, 1.0, 1.0, STOP_RAMP_S
    phase, t_go, tr, guard, buf = "pre", 0.0, None, None, []
    q = Q_A.copy()
    hist = [(0.0, q.copy())]                                                      # lệnh khớp theo thời gian; robot trễ DRIVER_S
    d_min, pair, v_contact, n_ho, t_det, t_clear, d_det = 9.0, "", None, 0, None, None, None
    scene_box, t_watch, done, hold, shift = None, 0.0, False, False, None
    k, Qon = 0, []

    def static_fn(x):
        out = [kin.Proximity(d, int(kk), pp + T_BW[:3, 3], n, int(ko), po + T_BW[:3, 3], body, oth)
               for d, body, _l, kk, oth, ko, pp, po, n in sg.distances(x, ox.p.cbf.d_act, True, ())]
        if scene_box is not None and not ox.store.snapshot()[0]:       # vật đã đứng lâu: chỉ còn khối cam_obs_* của Planning Scene
            out += dyn_proximities(sg, x, [scene_box], clk[0], T_BW, max_distance=ox.p.cbf.d_act)
        return out

    def free(box, path, t):
        return box is None or not any(dyn_proximities(sg, x, [box], t, T_BW, max_distance=0.002) for x in path)

    while clk[0] < t_max:
        t = clk[0]
        for m in cam.poll(t):
            obs = parse_obstacles_json(m, t)
            if not predict:
                for x in obs:
                    x.vel, x.vel_std = np.zeros(3), 0.0
            ox.store.update(obs, t)
            o = m["obstacles"][0] if m["obstacles"] else None
            if o is None:                                                      # bộ bám chưa xác nhận vật
                continue
            _, sz, pos, _, mv = box_from_obstacle(o, "", 10.0, 5.0, True, 2.0, 0.15, 120.0, latency_s=latency)
            scene_box = DynObstacle("s", np.array(pos) / 1000, np.array(sz) / 1000, 0.0, np.zeros(3), 0.0, t, False, "static")
        # --- quyết định
        if phase == "pre" and t >= t_watch and mode != "none":
            t_watch = t + WATCH_S
            if mode == "online":
                ahead = [(h, at(min(s_path + h * scale, ts[-1]))) for h in AHEAD]
                if ox.threat(ahead):
                    v_now = math.degrees(float(np.max(np.abs(at(min(s_path + DT, ts[-1])) - at(s_path))))) / DT * scale
                    ramp = stop_ramp_ms(v_now, ox.store.snapshot()[0], 1000 * STOP_RAMP_S) / 1000.0
                    phase, t_go, target, n_ho, t_det = "hand", t + handoff_s + ramp - STOP_RAMP_S, 0.0, n_ho + 1, t
                else:
                    target = ox.slow_scale(ox.clearance(ahead))
            elif scene_box is not None:
                if not free(scene_box, [at(x) for x in np.linspace(s_path, ts[-1], 25)], t):
                    target, t_clear, t_det = 0.0, None, t if t_det is None else t_det
                elif target == 0.0:
                    t_clear = t if t_clear is None else t_clear
                    if t - t_clear > 0.5:
                        target = 1.0
        # --- robot
        if phase in ("pre", "hand"):
            r = DT / (ramp if target == 0.0 else 0.25)
            scale = max(target, scale - r) if scale > target else min(target, scale + r)
            s_path = min(s_path + scale * DT, ts[-1])
            q = at(s_path)
            done = phase == "pre" and s_path >= ts[-1]
            if phase == "hand" and t >= t_go:
                phase = "online"
                rest = qs[np.searchsorted(ts, s_path) + 1:]
                tr = OnlineTracker([q] + list(rest if len(rest) else qs[-1:]), ox.p, None,
                                   lambda x, te: dyn_proximities(sg, x, ox.store.snapshot()[0], te, T_BW, max_distance=ox.p.d_act_dyn + 0.05),
                                   secondary=None, q0=q, boxes_fn=(lambda ts_: predicted_boxes(ox.store.snapshot()[0], ts_, T_BW)) if escape else None)
                tr.static_fn = static_fn
                wait = ClearWait()
                guard = ServoGuard(store=ox.store, T_base_world=T_BW, dt=DT, enable=ssm)
                guard.reset(q)
        if phase == "online":
            ox.p.ssm.T_r = max(0.15, ox.store.reaction_s() or 0.0)
            for _ in range(min(MAX_BURST, max(0, LEAD_TARGET - len(buf)))):
                if shift is not None:
                    tr.resync(tr.q + shift, guard.qd)
                    shift = None
                qc, info = tr.step(t + len(buf) * DT, hold=hold or wait.active)
                if tr.state == "blocked" and not wait.active:
                    wait.start(t)
                elif wait.active and wait.over(t, near=info["n_dyn"] > 0):       # như pick_place: hết kẹt thì lập lại đường tới đích
                    if free(scene_box, np.linspace(tr.q, Q_B, 25), t):
                        tr.set_path([tr.q, Q_B])
                        wait = ClearWait()
                    else:
                        wait.start(t)
                qo, inf = guard.filter(qc, t)
                hold = inf["mode"] == "stop"
                if inf.get("override"):
                    shift = qo - qc
                buf.append(qo)
            q = buf.pop(0)
            Qon.append(q.copy())
            done = tr.state == "done"
        hist.append((t, q.copy()))
        hist = hist[-4:]
        q_real = hist[0][1] if DRIVER_S > DT else q
        if k % 2 == 0:
            x = truth(sg, q_real, ob, t)
            if t_det is not None and d_det is None:
                d_det = x.d
            if x.d < d_min:
                d_min, pair = x.d, x.body
            if x.d < 0.003 and len(hist) > 2:
                qd = (hist[-1][1] - hist[0][1]) / (hist[-1][0] - hist[0][0])
                v = float(-x.n @ (kin.jacobian(kin.fk_frames(q_real), upto=x.k, point=x.p)[:3] @ qd))
                v_contact = v if v_contact is None else max(v_contact, v)
            if trace is not None:
                trace.append((t, phase, x.d, x.body, q_real.copy(), ob.state(t)[0].copy()))
        k += 1
        clk[0] += DT
        gone = ob.state(t)[1] @ ob.state(t)[1] == 0.0 and t > ob.t0 + (ob.stop / ob.v + ob.hold + 0.1)
        if done and (gone or mode == "none") or (done and t > ob.t0 + 2 * ob.D0 / ob.v + ob.hold):
            break
    return {"d_min_mm": 1000 * d_min, "pair": pair, "v_contact": v_contact, "done": bool(done), "t": clk[0],
            "handoff": n_ho, "t_det": t_det, "d_det_mm": None if d_det is None else 1000 * d_det, **smoothness(Qon)}


def smoothness(Q):
    """Độ êm của lệnh khớp J1..J6 (100 Hz) lúc chạy trực tuyến: gia tốc và độ giật lớn nhất, số lần khớp đổi chiều, số lần tay đứng rồi chạy lại."""
    if len(Q) < 5:
        return dict(a_max=0.0, j_max=0.0, flips=0, starts=0)
    V = np.degrees(np.diff(np.asarray(Q)[:, :6], axis=0)) / DT
    A = np.diff(V, axis=0) / DT
    J = np.diff(A, axis=0) / DT
    flips = 0
    for v in V.T:
        s = np.sign(v[np.abs(v) > 2.0])
        flips += int(np.sum(np.diff(s) != 0))
    n, run, starts = np.linalg.norm(V, axis=1), False, 0
    for x in n:
        if not run and x > 3.0:
            run, starts = True, starts + 1
        elif run and x < 1.0:
            run = False
    return dict(a_max=float(np.abs(A).max()), j_max=float(np.abs(J).max()), flips=flips, starts=starts)


def sample(rng, v, speed=0.5):
    qs = Q_A + np.linspace(0, 1, 80)[:, None] * (Q_B - Q_A)
    ts, _, _ = run_law(qs, speed)
    while True:
        kind, tgt = KINDS[rng.integers(3)], list(FRAMES)[rng.integers(3)]
        t_hit = rng.uniform(0.25, 0.85) * ts[-1]
        F = kin.fk_frames(np.array([np.interp(t_hit, ts, qs[:, j]) for j in range(7)]))
        p = F[FRAMES[tgt]][:3, 3]                              # hệ base
        a = rng.choice([-1.0, 1.0]) * math.pi / 2 + rng.uniform(-SKEW, SKEW)      # +y: vào từ bên phải, -y: từ bên trái
        u = np.array([math.cos(a), math.sin(a), 0.0])
        D0 = max(rng.uniform(0.35, 0.50), v * (t_hit + 0.3))   # vật đã đang đi từ trước khi tay bắt đầu, không tự nhiên bật dậy cạnh tay
        # cột không đi qua sát đế (robot không né được bằng khâu 1) và lúc bắt đầu chưa ở cạnh tay
        s = np.linspace(-D0, D0 if kind != "charge" else -0.09, 60)[:, None]
        if np.min(np.linalg.norm(p[:2] + s * u[:2], axis=1)) < 0.20:
            continue
        if np.min(np.linalg.norm(p[:2] + s * u[:2] - COLUMN, axis=1)) < 0.08:      # vật không đi xuyên cột nhôm
            continue
        return tgt, Obstacle(kind, p - T_BW[:3, 3], u, v, t_hit, D0, rng.uniform(0.05, 0.08), min(p[2] + 0.05, 0.45))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", type=int, default=30, help="số ca mỗi tốc độ")
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.1, 0.2, 0.3])
    ap.add_argument("--modes", nargs="+", default=["none", "stop", "online"])
    ap.add_argument("--rate", type=float, default=9.4)
    ap.add_argument("--latency", type=float, default=0.06)
    ap.add_argument("--noise-mm", type=float, default=2.0)
    ap.add_argument("--handoff", type=float, default=0.24, help="s: từ lúc thấy nguy tới điểm trực tuyến đầu tiên (react_ms đo trên robot ảo: 176-243 ms)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--simple-camera", action="store_true", help="bộ lọc vận tốc thô như các số đo trước 31/12/2026")
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    sg = setup()
    rows = []
    for v in a.speeds:
        rng = np.random.default_rng(a.seed)
        for i in range(a.n):
            while True:                                      # lúc đầu và ở vị trí xuất phát vật phải cách tay > 120 mm
                tgt, ob = sample(rng, v)
                if truth(sg, Q_A, ob, 0.0).d > 0.12:
                    break
            line = f"v {v:.2f} ca {i:2d} {ob.kind:7s} {'phải' if ob.u[1] > 0 else 'trái'} {tgt:5s}"
            for m in a.modes:
                r = run_case(sg, ob, m.split("-")[0], 30.0 if "30hz" in m else a.rate, a.latency, a.noise_mm / 1000, 100 + i,
                             0.43 if "slowho" in m else a.handoff, escape="noesc" not in m, ssm="nossm" not in m, predict="nopred" not in m,
                             tracker=not a.simple_camera)
                rows.append(dict(v=v, case=i, kind=ob.kind, side="phai" if ob.u[1] > 0 else "trai", target=tgt, mode=m, **r))
                line += f" | {m} {r['d_min_mm']:6.1f} {r['pair'][:10]:10s}" + ("" if r["done"] else " chưa xong")
            print(line, flush=True)
    print("\nv m/s | cách | số ca | chạm | chạm khi robot còn tiến > 1 cm/s | d_min mm: nhỏ nhất / trung vị | tới đích | trung vị: gia tốc °/s², giật °/s³, đổi chiều, chạy lại")
    for v in a.speeds:
        for m in a.modes:
            R = [r for r in rows if r["v"] == v and r["mode"] == m]
            d = np.array([r["d_min_mm"] for r in R])
            bad = sum(r["v_contact"] is not None and r["v_contact"] > 0.01 for r in R)
            print(f"{v:.2f} | {m} | {len(R)} | {int(np.sum(d <= 0))} | {bad} | {d.min():.0f} / {np.median(d):.0f} | {sum(r['done'] for r in R)}/{len(R)} | "
                  + ", ".join(f"{np.median([r[c] for r in R if r['handoff']] or [0]):.0f}" for c in ('a_max', 'j_max', 'flips', 'starts')))
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
