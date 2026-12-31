"""Vòng kín bằng phần mềm (không cần ROS đang chạy): đúng mã đang chạy trên robot, chỉ giả lập phần cứng và thời gian.

MÃ THẬT: PickPlace._when_clear / go_retry (chờ vật cản mới rời đi, như bước về home), FarMove.go_joints_cbf (lập, lập lại, chờ), MotionExec._execute / _watch / _handoff_online, OnlineExec.run / threat / slow_scale / _refresher
(luồng nền đọc lại cảnh), online_worker._Runtime (tiến trình 100 Hz: bản sao cảnh và kho vật cản RIÊNG, lúc nào phải chờ đọc cảnh), control_loop, McuLink, OnlineTracker, ServoGuard,
SceneMirror, VisionGate, box_from_obstacle (vision_scene_sync), Tracker (obstacle_detector), luật thời gian của bridge (avoid_suite.stream).
GIẢ LẬP (World): đồng hồ, MCU (phát quỹ đạo, TRAJ_SCALE, chuyển giao, bộ đệm 100 Hz, từ chối điểm nhảy xa), driver (bám điểm với gia tốc có trần như
robot ảo sim_link, trễ), đường truyền máy tính <-> bridge, camera (nhịp, trễ, nhiễu, mất khung), move_group (trả lời chậm hoặc treo).

Đồng hồ giả lập chỉ tiến khi mã gọi sleep / wait / idle / publish, nên cùng hạt giống thì cùng kết quả (trừ ca phải dùng tầng 3, có hạn giờ thật).
Các thông số giả lập lấy từ đâu: trễ driver 15 ms (đo 10-20 ms trên robot thật); trần gia tốc F1 120 °/s² (bridge.yaml); K = 12 1/s (sim_link, CHƯA
đo trên robot thật); trễ của chuyển giao và của action lấy theo số đo từng bước trên robot ảo (HANDOFF_LAG, ACTION_LAG), phản ứng ra 0.21-0.24 s như ở đó."""
import json
import math
import os
import sys
import threading
import time as real_time
import types

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import avoid_suite as av                                                             # noqa: E402
import dyn_bench as db                                                               # noqa: E402
from moveit_msgs.msg import AttachedCollisionObject, MoveItErrorCodes, PlanningScene  # noqa: E402

from robot7dof_bridge import far_move, geom, kin, motion_exec, online_exec, online_worker, pick_place, pick_safety   # noqa: E402
from robot7dof_bridge.arm_const import ARM_JOINTS                                    # noqa: E402
from robot7dof_bridge.dyn_obstacles import DynObstacle, ObstacleStore, dyn_proximities  # noqa: E402
from robot7dof_bridge.scene import make_object                                       # noqa: E402
from robot7dof_bridge.servo_guard import ServoGuard                                  # noqa: E402
from robot7dof_bridge.trajectory import DEFAULT_AMAX, DEFAULT_VMAX                   # noqa: E402
from robot7dof_bridge.vision_scene_sync import box_equivalent, box_from_obstacle     # noqa: E402

TICK = 0.005
ACTION_LAG = 0.015                                           # s: từ lúc robot dừng tới lúc action báo xong (robot ảo 31/12: 6-19 ms sau câu trả lời chuyển giao)
HANDOFF_LAG = 0.025                                          # s: từ lúc robot dừng tới lúc có câu trả lời chuyển giao (robot ảo: 122-137 ms tính từ lúc phát hiện, dừng mất 100 ms)
VMAX = np.radians(DEFAULT_VMAX)
T0 = 1000.0                                                  # đồng hồ không bắt đầu từ 0: mã coi 0 là "chưa có"


class Clock:
    """Thay cho module time trong các module được thử."""

    def __init__(self):
        self.t, self.on_tick, self.jobs, self.over = T0, None, [], False       # jobs: các luồng nền (SimJob) đang sống

    def time(self):
        return self.t

    monotonic = perf_counter = time

    def sleep(self, dt):
        for j in self.jobs:
            if threading.current_thread() is j.th:
                return j.pause(dt)
        end = self.t + max(dt, 0.0)
        while self.t < end - 1e-9:
            self.t = min(self.t + TICK, end)
            if self.on_tick is not None:
                self.on_tick()
            for j in list(self.jobs):
                j.advance()

    strftime = staticmethod(lambda f: "sim")


class Event:
    """threading.Event theo đồng hồ giả lập."""

    def __init__(self, clk):
        self.clk, self.v = clk, False

    def set(self):
        self.v = True

    def clear(self):
        self.v = False

    def is_set(self):
        return self.v

    def wait(self, timeout=0.0):
        end = self.clk.t + timeout
        while not self.v and self.clk.t < end - 1e-9:
            self.clk.sleep(TICK)
        return self.v


class Lock:
    """threading.Lock theo đồng hồ giả lập: chờ khoá là chờ trong giờ giả lập."""

    def __init__(self, clk):
        self.clk, self.held = clk, False

    def acquire(self, blocking=True, timeout=-1):
        end = math.inf if timeout < 0 else self.clk.t + timeout
        while self.held:
            if not blocking or self.clk.t >= end - 1e-9:
                return False
            self.clk.sleep(TICK)
        self.held = True
        return True

    def release(self):
        self.held = False

    def __enter__(self):
        self.acquire()

    def __exit__(self, *_a):
        self.release()


class Later:
    """Trả lời của một dịch vụ: có sau lúc `at`; make() dựng nội dung đúng lúc đó."""

    def __init__(self, clk, at, make):
        self.clk, self.at, self.make, self.val = clk, at, make, None

    def done(self):
        return self.clk.t >= self.at() - 1e-9 if callable(self.at) else self.clk.t >= self.at - 1e-9

    def result(self):
        if self.val is None:
            self.val = self.make()
        return self.val


class Mover:
    """Vật đi theo các mốc [(t, x, y)] (world, m), đứng trên ván; ngoài khoảng mốc thì đứng yên. t_on / t_off: lúc hiện ra / biến mất."""

    def __init__(self, oid, size, way, t_on=0.0, t_off=math.inf, z0=0.0, entering=False):
        self.oid, self.size = oid, np.asarray(size, float)
        self.T, self.P = np.array([w[0] for w in way], float), np.array([w[1:3] for w in way], float)
        self.t_on, self.t_off, self.z0, self.entering = t_on, t_off, z0, entering

    def seen(self, t):
        return self.t_on <= t < self.t_off

    def center(self, t):
        return np.array([np.interp(t, self.T, self.P[:, 0]), np.interp(t, self.T, self.P[:, 1]), self.z0 + self.size[2] / 2])

    def speed(self, t):
        return float(np.linalg.norm(self.center(t + 0.005) - self.center(t - 0.005))) / 0.01


class World:
    """Mọi thứ ngoài phần mềm điều khiển. now = giây từ lúc bắt đầu ca."""

    def __init__(self, rig_sg, chk, T_bw, statics, held, movers, q0, seed, cam_hz=9.4, cam_lat=0.06, noise=0.002, wire=0.004, step_cost=0.004,
                 drop=(), hang=(), ms_scene=0.012, lat_jitter=0.0, swap_id=(), bias=(0.0, 0.0, 0.0), shrink=0.0, stop_at=None, hang_at_handoff=None):
        """hang_at_handoff (s): MoveIt treo ngần này kể từ lần chuyển giao đầu tiên; bias (m): sai số cố định của vị trí camera đo; shrink (m): camera đo mỗi cạnh nhỏ hơn thật ngần này; stop_at: lúc người vận hành bấm STOP."""
        self.clk, self.rng = Clock(), np.random.default_rng(seed)
        self.clk.on_tick = self.tick
        self.sg, self.chk, self.T_bw, self.movers = rig_sg, chk, T_bw, movers
        self.cam_T, self.cam_lat, self.noise, self.jit = 1.0 / cam_hz, cam_lat, noise, lat_jitter
        self.wire, self.step_cost, self.drop, self.hang, self.ms = wire, step_cost, drop, hang, ms_scene
        self.t_cam, self.air = self.rng.uniform(0, self.cam_T), []            # tin camera đang trên đường [(t đến, dict)]
        self.stores, self.scene_cb = [], []
        self.swap_id, self.t_beat, self.beat = swap_id, -1.0, PlanningScene(is_diff=True)
        # cảnh của move_group
        self.statics, self.held, self.cam_objs, self.sync_due, self.sent = list(statics), held, {}, [], {}
        # robot
        self.q, self.v = np.asarray(q0, float).copy(), np.zeros(7)
        self.cmd, self.cmd_v, self.cmd_hist = self.q.copy(), np.zeros(7), [(-1.0, self.q.copy(), np.zeros(7))]
        self.telem = [(-1.0, self.q.copy())]
        # quỹ đạo nạp trước
        self.traj, self.s, self.scale, self.scale_tgt, self.scale_rate, self.t_done = None, 0.0, 1.0, 1.0, 4.0, None
        self.aborted = False
        # phiên trực tuyến
        self.buf, self.on, self.t_play, self.t_push, self.under, self.reply, self.pipe = [], False, 0.0, -9.0, 0, [], []
        self.rejects, self.last_pt = [], None
        self.guard_store = ObstacleStore(0.5)
        self.guard = ServoGuard(store=self.guard_store, T_base_world=T_bw, dt=0.01)
        self.stores.append(self.guard_store)
        self.state_cb = None
        self.bias, self.shrink, self.stop_at, self.stopped = np.asarray(bias, float), shrink, stop_at, False
        self.hang_at_handoff = hang_at_handoff
        self.gate, self.t_gate, self.t_sync, self.on_start = pick_safety.VisionGate(), -1.0, -9.0, None     # t_sync: lúc vision_scene_sync nhận tin gần nhất
        self.gate.enabled = True
        from robot7dof_vision.obstacles import Obstacle as Seen
        from robot7dof_vision.obstacles import Tracker
        self.Seen, self.tr = Seen, Tracker(match_m=0.03, confirm=3, confirm_moving=2, hold=5, default_dt=self.cam_T)
        # đo
        self.t_truth, self.d_dyn, self.d_stat, self.hit, self.log, self.cmd_log = 0.0, (9.0, "", 0.0), (9.0, "", 0.0), None, [], []

    @property
    def now(self):
        return self.clk.t - T0

    def hung(self):
        return any(a <= self.now < b for a, b in self.hang)

    # ---------------- camera -> tin vật cản, Planning Scene
    def _camera(self):
        t = self.now
        if t < self.t_cam:
            return
        self.t_cam += self.cam_T
        if any(a <= t < b for a, b in self.drop):
            return
        seen = []
        for m in self.movers:
            if m.seen(t):
                c = m.center(t) + self.bias + self.rng.normal(0, self.noise, 3)
                sz = 1000.0 * (m.size - self.shrink) + self.rng.normal(0, 1000 * self.noise, 3)
                L = 1 if sz[1] > sz[0] else 0                          # bộ bám cần cạnh dài trước
                R = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]) if L else np.eye(3)
                seen.append(self.Seen(c, c + [0, 0, sz[2] / 2000.0], (sz[1], sz[0], sz[2]) if L else tuple(sz), math.pi / 2 * L, R, 4000, m.entering, None))
        out = []
        for i, o in self.tr.update(seen, self.clk.t):
            oid = i + 100 * sum(t >= x for x in self.swap_id)
            mv = bool(o.is_moving)
            out.append({"id": oid, "center_world_mm": list(1000 * o.center_cam), "size_mm": [float(x) for x in o.size_mm],
                        "yaw_world_deg": math.degrees(o.yaw_rad), "vel_world_mps": list(o.vel_cam if mv else np.zeros(3)),
                        "vel_std_mps": float(o.vel_std_mps), "is_moving": mv,
                        "motion": ("entering" if o.touches_edge else "moving") if mv else "static"})
        self.air.append((t + self.cam_lat + self.rng.uniform(0, self.jit), {"stamp": self.clk.t, "world_frame": "world", "obstacles": out}))

    def _deliver(self):
        t = self.now
        for x in [x for x in self.air if x[0] <= t]:
            self.air.remove(x)
            for s in self.stores:
                s.feed(x[1], self.clk.t)
            self.t_sync = t
            self.sync_due.append((t + 0.02, x[1]))
        while self.sync_due and self.sync_due[0][0] <= t and not self.hung():
            _, m = self.sync_due.pop(0)
            self._sync(m)

    def _sync(self, m):
        """Như vision_scene_sync (tham số mặc định): khối cam_obs_* nới 10 / 5 mm, chỉ gửi khi đổi rõ."""
        lat, new, ops = min(self.clk.t - m["stamp"], 0.15), {}, False
        for o in m["obstacles"]:
            oid, sz, pos, yaw, mov = box_from_obstacle(o, "cam_obs_", 10.0, 5.0, True, 2.0, 0.15, 120.0, latency_s=lat)
            old = self.sent.get(oid)
            if old is not None and old[3] == mov and box_equivalent((sz, pos, yaw), old[:3], 4.0 if mov else 8.0, 8.0, 5.0, 1.15):
                new[oid] = old
                continue
            new[oid], ops = (sz, pos, yaw, mov), True
        ops |= set(self.sent) != set(new)
        self.sent = new
        if ops:
            self.cam_objs = {k: make_object(k, "box", v[0], v[1], v[2]) for k, v in new.items()}
            msg = PlanningScene()
            msg.is_diff, msg.world.collision_objects = True, list(self.cam_objs.values()) or [make_object("x", "box", [1, 1, 1], [0, 0, -500], 0)]
            for f in self.scene_cb:
                f(msg)

    def scene_msg(self):
        s = PlanningScene()
        s.world.collision_objects = self.statics + list(self.cam_objs.values())
        if self.held:
            a = AttachedCollisionObject()
            a.link_name, a.touch_links = "tool_link", ["tool_link", "left_link", "right_link"]
            a.object = make_object("held", "box", list(av.HELD), [0.0, 0.0, av.HELD[2] / 2 - 25.0], 0.0)
            a.object.header.frame_id = "tool_link"
            s.robot_state.attached_collision_objects = [a]
        return s

    def answer_scene(self, _rq=None):
        """/get_planning_scene: move_group treo thì trả lời sau khi sống lại."""
        at = self.clk.t + self.ms
        end = max((T0 + b for a, b in self.hang if a <= self.now < b), default=None)
        return Later(self.clk, max(at, end + self.ms) if end is not None else at, lambda: types.SimpleNamespace(scene=self.scene_msg()))

    # ---------------- MCU, bridge
    def start_traj(self, qs):
        if self.on_start is not None:
            self.on_start(self.now)
        Q, T, _ = av.stream(qs)
        self.traj, self.s, self.scale, self.scale_tgt, self.t_done, self.aborted = Q, 0.0, 1.0, 1.0, None, False
        self.on, self.buf = False, []

    def set_scale(self, permille, ramp_ms=None):
        self.scale_tgt, self.scale_rate = permille / 1000.0, 1.0 / max((250 if ramp_ms is None else ramp_ms) / 1000.0, 0.01)

    def end_traj(self):
        """Dừng êm dọc đường (chuyển giao) hoặc dừng gấp (halt): giữ điểm đang phát."""
        self.aborted = True

    def halt(self):
        self.traj = None if self.traj is None or self.on else self.traj[:max(int(self.s / av.DT) + 2, 2)]
        self.set_scale(0, 100)
        self.aborted, self.buf, self.on, self.pipe = True, [], False, []

    def send(self, q, seq, ack=None):
        self.pipe.append((self.now + self.wire, seq, np.asarray(q, float).copy(), ack))

    def _bridge(self):
        t = self.now
        while self.pipe and self.pipe[0][0] <= t:
            _, seq, q, ack = self.pipe.pop(0)
            if not self.on:
                self.on, self.buf, self.under, self.last_pt = True, [], 0, None
                self.guard.set_dt(0.01)
                self.guard.reset(q)
                if np.any(np.abs(q - self.q) > np.radians([3.0] * 6 + [5.0])):
                    self.rejects.append((t, "điểm đầu xa robot"))
            if self.stopped:                                            # bridge đang giữ sau STOP: không nhận điểm nào
                self.reply.append((t + self.wire, dict(seq=str(seq), mode="stop", override=False, lead=0, ok=False, err="robot đang được giữ sau lệnh STOP")))
                continue
            qo, inf = self.guard.filter(q, self.clk.t) if ack is None else self.guard.filter(q, self.clk.t, int(seq), ack)       # mã trước lượt 3 không có ack
            if self.last_pt is not None and np.any(np.abs(qo - self.last_pt) > VMAX * 0.01 * 1.5 + math.radians(0.02)):
                self.rejects.append((t, "điểm nhảy xa"))
            self.last_pt = qo.copy()
            self.buf.append(qo)
            self.t_push = t
            self.reply.append((t + self.wire, dict(seq=str(seq), q_sent=[float(x) for x in qo], qd_sent=list(self.guard.qd) if inf["override"] else None,
                                                   mode=inf["mode"], override=bool(inf["override"]), lead=len(self.buf), ok=not inf.get("lost"),
                                                   err=inf.get("lost", ""), under=self.under)))
        while self.reply and self.reply[0][0] <= t:
            st = self.reply.pop(0)[1]
            if self.state_cb is not None:
                self.state_cb(st)

    def _mcu(self):
        t = self.now
        if self.traj is not None and not self.on:
            r = self.scale_rate * TICK
            self.scale = max(self.scale_tgt, self.scale - r) if self.scale > self.scale_tgt else min(self.scale_tgt, self.scale + r)
            end = (len(self.traj) - 1) * av.DT
            self.s = min(self.s + self.scale * TICK, end)
            k = min(int(self.s / av.DT), len(self.traj) - 2)
            u = self.s / av.DT - k
            q = self.traj[k] + u * (self.traj[k + 1] - self.traj[k])
            self._point(q, (self.traj[k + 1] - self.traj[k]) / av.DT * self.scale if self.s < end else np.zeros(7))
            if self.t_done is None and (self.s >= end - 1e-9 or (self.aborted and self.scale <= 0.0)):
                self.t_done = t
        elif self.on and t >= self.t_play and (len(self.buf) >= 2 or t - self.t_play < 0.03):
            self.t_play = max(self.t_play + 0.01, t - 0.005)
            if self.buf:
                q = self.buf.pop(0)
                self._point(q, (q - self.cmd) / 0.01)
            elif t - self.t_push < 0.25:
                self.under += 1
                self._point(self.cmd, np.zeros(7))
        elif self.on and not self.buf:
            self._point(self.cmd, np.zeros(7))

    def _point(self, q, v):
        self.cmd, self.cmd_v = q.copy(), v.copy()
        self.cmd_hist.append((self.now, self.cmd, self.cmd_v))
        self.cmd_log.append((self.now, self.cmd))
        del self.cmd_hist[:-20]

    def _driver(self):
        """Driver bám điểm đặt (trễ 15 ms), gia tốc có trần: như sim_link._sim."""
        t = self.now - 0.015
        _, tgt, vff = next((h for h in reversed(self.cmd_hist) if h[0] <= t), self.cmd_hist[0])
        a = np.radians(np.r_[[120.0] * 6, 1000.0]) if self.on else np.radians(3.0 * np.asarray(DEFAULT_AMAX))
        e = tgt - self.q
        v = np.clip(vff + np.sign(e) * np.minimum(np.sqrt(2 * a * np.abs(e)), 12.0 * np.abs(e)), -VMAX, VMAX)
        self.v = self.v + np.clip(v - self.v, -a * TICK, a * TICK)
        self.q = self.q + self.v * TICK

    # ---------------- một nhịp
    def tick(self):
        if self.stop_at is not None and not self.stopped and self.now >= self.stop_at:
            self.halt()
            self.stopped = True
        self._camera()
        self._deliver()
        self._bridge()
        self._mcu()
        self._driver()
        t = self.now
        if t - self.t_gate >= 0.2:                                  # /vision_scene_sync/status, 5 Hz, fresh_s = 0.5
            self.t_gate = t
            self.gate.last, self.gate.t_last = {"ok": t - self.t_sync <= 0.5, "scene_ok": True, "age_s": round(t - self.t_sync, 3)}, self.clk.t
        if t - self.t_beat >= 0.04 and not self.hung():             # robot chạy hay không, move_group vẫn phát góc khớp trên topic cảnh
            self.t_beat = t
            for f in self.scene_cb:
                f(self.beat)
        if t - self.telem[-1][0] >= 0.02:
            self.telem.append((t, self.q.copy()))
            del self.telem[:-10]
        if t >= self.t_truth:
            self.t_truth = t + 0.02
            self._truth(t)

    def joints(self):
        """/joint_states: 50 Hz, trễ 15 ms."""
        t = self.now - 0.015
        return next((q for s, q in reversed(self.telem) if s <= t), self.telem[0][1]).copy()

    def _truth(self, t):
        obs = [DynObstacle(m.oid, m.center(t), m.size, 0.0, np.zeros(3), 0.0, self.clk.t, False, "static") for m in self.movers if m.seen(t)]
        pr = [x for x in dyn_proximities(self.chk, self.q, obs, self.clk.t, self.T_bw, max_distance=0.6) if x.k >= 1] if obs else []
        if pr:
            x = min(pr, key=lambda p: p.d)
            if x.d < self.d_dyn[0]:
                self.d_dyn = (x.d, x.name, t)
            if x.d <= 0.0 and self.hit is None:
                v = float(-x.n @ (kin.jacobian(kin.fk_frames(self.q), upto=x.k, point=x.p)[:3] @ self.v))      # robot tiến về vật (m/s)
                self.hit = (t, x.name, v)
        st = min(((r[0], f"{r[1]}–{r[4]}") for r in self.chk.distances(self.q, 0.03, True)), default=(9.0, ""))
        if st[0] < self.d_stat[0]:
            self.d_stat = (*st, t)
        self.log.append((t, self.q.copy(), pr and x.d or None))


# ------------------------------------------------------------------ pick_place thu gọn: MovePose + OnlineExec trên World
class SimRig(av.Rig):
    exec_joint_path = av.MovePose.exec_joint_path
    wait_reached = av.MovePose.wait_reached

    def __init__(self, w: World, online=True, sg_child=None):
        super().__init__(w.sg, w.T_bw)
        self.w, c = w, w.clk
        for m in (motion_exec, online_exec, online_worker, far_move, geom, pick_place, pick_safety):
            m.time = c
        self.js, self.joint_values = None, dict
        ps = types.SimpleNamespace(call_async=w.answer_scene)
        self.ps_cli = ps
        self._mirror = self._copy(w.sg)
        w.scene_cb.append(self._on_scene)
        self.scene_evt, self.scene_evt_t = Event(c), 0.0
        yes = lambda *a, **k: True                                                                     # noqa: E731
        ok = types.SimpleNamespace(success=True, message="")
        self.halt_cli = types.SimpleNamespace(wait_for_service=yes, call_async=lambda r: (w.halt(), Later(c, c.t + 0.01, lambda: ok))[1])
        self.stop_cli, self.ready_cli = self.halt_cli, types.SimpleNamespace(wait_for_service=lambda *a, **k: False)
        self.handoff_cli = types.SimpleNamespace(wait_for_service=yes, call_async=self._srv_handoff)
        self.scale_pub = types.SimpleNamespace(publish=self._pub_scale)
        self.path_pub = types.SimpleNamespace(get_subscription_count=lambda: 0)
        self.exe = types.SimpleNamespace(wait_for_server=yes, send_goal_async=self._goal)
        self.monitor_events, self.motion_cb, self.vision_gate, self.paused = [], None, w.gate, False
        self._T_world, self._quiet_override, self.wait_since, self.wait_cam = None, None, None, False
        if w.stop_at is not None:                                          # /robot/ready của bridge: có câu trả lời khi ca này thử STOP
            msg = lambda: types.SimpleNamespace(success=not w.stopped, message=pick_safety.STOP_TAG + " (thử)" if w.stopped else "")    # noqa: E731
            self.ready_cli = types.SimpleNamespace(wait_for_service=yes, call_async=lambda r: Later(c, c.t + 0.005, msg))
        self.online, self.child = None, None
        if online:
            self.child = SimWorker(self, sg_child)
            self.online = self._make_online()
            w.stores[:] = [w.guard_store, self.online.store, self.child.rt.store]
            SimJob(c, self.online._refresher, cpu=False)                   # luồng nền đọc lại cảnh 10 lần/s, như OnlineExec.__init__

    def _copy(self, sg, node=None):
        """Một SceneMirror thật, không qua __init__ (cần ROS)."""
        c, M = self.w.clk, object.__new__(geom.SceneMirror)
        M.node, M.lock, M._rlock, M.dirty, M.t_load, M.t_msg, M.n_load, M.geom = node or self, threading.RLock(), Lock(c), True, 0.0, c.t, 0, sg
        M.timeout = 5.0
        return M

    def _make_online(self):
        w = self.w
        ox = db.make_exec(lambda: w.clk.t)
        ox.node, ox.worker, ox.auto, ox.use_scale, ox.scale_stop_ms = self, self.child, True, True, 100
        ox.log, ox.cam_prefix, ox.runs, ox.n_handoff, ox.qlog, ox.qt, ox.q_cmd, ox.t_det = (lambda s: None), "cam_obs_", [], 0, None, 0.0, None, None
        ox._refresh_stop, online_exec.rclpy_ok = threading.Event(), lambda: not w.clk.over
        return ox

    # ---------------- cổng ROS
    def get_logger(self):
        q = lambda *a, **k: None                                                                       # noqa: E731
        return types.SimpleNamespace(warn=q, info=q, error=q)

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=int(self.w.clk.t * 1e9)))

    def arm_q(self):
        return self.w.joints()

    def wait(self, fut, timeout=30.0):                                   # noqa: D102
        end = self.w.clk.t + timeout
        while not fut.done():
            if self.w.clk.t > end:
                raise TimeoutError("hết thời gian chờ MoveIt (move_group có đang chạy không?)")
            self.w.clk.sleep(TICK)
        return fut.result()

    def _pub_scale(self, m):
        d = json.loads(m.data)
        self.w.set_scale(d["permille"], d.get("ramp_ms"))

    def _srv_handoff(self, _r):
        w = self.w
        w.set_scale(0, 1000.0 * max(w.scale, 0.05) / w.scale_rate if w.scale_tgt == 0.0 else 100)
        w.end_traj()
        msg = json.dumps(dict(seamless=False, dt_ms=20, kept=4, next_index=0, q_last=[0] * 7, q_prev=[0] * 7, rate=1000))
        done = lambda: math.inf if w.t_done is None else T0 + w.t_done + HANDOFF_LAG                         # noqa: E731 - bridge trả lời khi robot đã dừng trên đường
        return Later(w.clk, done, lambda: types.SimpleNamespace(success=True, message=msg))

    def _goal(self, goal):
        w, jt = self.w, goal.trajectory.joint_trajectory
        idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
        if not w.stopped:
            w.start_traj([[p.positions[i] for i in idx] for p in jt.points])
        else:
            w.t_done = w.now                                               # bridge đang giữ sau STOP: từ chối quỹ đạo
        code = lambda: MoveItErrorCodes.CONTROL_FAILED if w.stopped else MoveItErrorCodes.SUCCESS                                      # noqa: E731
        res = lambda: types.SimpleNamespace(result=types.SimpleNamespace(error_code=types.SimpleNamespace(val=code())))                  # noqa: E731
        up = lambda t: max([t] + [T0 + b + w.ms for a, b in w.hang if T0 + a <= t < T0 + b])           # noqa: E731 - move_group treo thì báo sau khi sống lại
        fut = Later(w.clk, lambda: math.inf if w.t_done is None else up(T0 + w.t_done + ACTION_LAG), res)
        gh = types.SimpleNamespace(accepted=True, get_result_async=lambda: fut, cancel_goal_async=lambda: None)
        return Later(w.clk, w.clk.t + 0.02, lambda: gh)

    # ---------------- thời gian lập đường: tính vào đồng hồ giả lập, làm tròn lên 0.25 s; đo bằng giờ CPU của luồng: máy đang bận việc khác cũng ra cùng kết quả
    _in_job = False

    def _plan_cbf_once(self, *a, **k):
        t = real_time.thread_time()
        r = super()._plan_cbf_once(*a, **k)
        if not self._in_job:
            self.w.clk.sleep(plan_time(t))
        return r

    def _spawn(self, fn):
        return SimJob(self.w.clk, lambda: self._as_job(fn))

    def _as_job(self, fn):
        self._in_job = True
        try:
            return fn()
        finally:
            self._in_job = False


class SimWorker:
    """Tiến trình online_ctrl: cùng cổng với online_worker.WorkerHandle. Phần tính là mã thật (_Runtime, control_loop) với bản sao cảnh và kho vật cản riêng;
    từ lúc giao việc tới điểm đầu tiên mất PIPE_S + OPEN_S (đo trên robot ảo: ~47 ms)."""
    PIPE_S = 0.005
    OPEN_S = 0.045

    def __init__(self, rig, sg):
        w, rt = rig.w, object.__new__(online_worker._Runtime)
        self.rig, self.w, self.rt, self.prep = rig, w, rt, None
        rt.node, rt.store, rt._state, rt.js, rt.qlog, rt.qt, rt._fut, rt.n_load, rt.t_det = rig, ObstacleStore(0.5, dynamic_only=True), None, None, None, 0.0, None, 0, None
        rt._t_fut = rt.t_req = rt._t_beat = 0.0
        rt.conn = None
        rt.mir, rt.ps_cli, rt.now, rt.joint_values = rig._copy(sg, types.SimpleNamespace(js=None)), rig.ps_cli, (lambda: w.clk.t), dict
        rt.wait, rt.idle, rt.publish = rig.wait, self._idle, self._publish
        w.scene_cb.append(rt.mir.on_scene_msg)
        w.state_cb = lambda st: setattr(rt, "_state", st)
        rt.refresh_now()
        self.t_ready = 0.0

    def _publish(self, q, seq, ack=None):
        self.w.send(q, seq, ack)
        self.w.clk.sleep(self.w.step_cost)

    def _idle(self, sec):
        self.rt._poll_scene()
        self.w.clk.sleep(sec)

    def prepare(self):
        if self.w.hang_at_handoff:                                         # MoveIt treo đúng lúc bắt đầu chuyển giao
            self.w.hang = [*self.w.hang, (self.w.now - 1e-3, self.w.now + self.w.hang_at_handoff)]
            self.w.hang_at_handoff = None
        new = getattr(self.rt, "prepare", None)
        if new is not None:                                                # từ lượt 3: chỉ hỏi, không chờ
            return new()

        def old():                                                         # tới 1424a6a: chờ ngay trong tiến trình con, việc "run" phải xếp hàng sau
            try:
                self.rt.refresh_now()
                self.t_ready = self.w.clk.t
            except TimeoutError:
                self.rt.mir.dirty = True
        self.prep = SimJob(self.w.clk, old, cpu=False)

    def run(self, job):
        w, rt = self.w, self.rt
        w.clk.sleep(self.PIPE_S)
        while self.prep is not None and not self.prep.done(TICK):
            pass
        try:
            ready = getattr(rt, "ready_for", None)
            if ready is not None:
                ready(job)
            elif not job["guard"] and (job["t_det"] is None or w.clk.t - self.t_ready > online_worker.PREPARED_S):
                rt.refresh_now()
            w.clk.sleep(self.OPEN_S)
            rt.t_det, rt.qt = job["t_det"], float(job["qt"])
            return online_exec.control_loop(rt, job["qs"], job["p"], job["exclude"], job["what"], job["d_plan"], job["timeout"], job["start"], job["q0"], job["T"],
                                            job["secondary"], job["cam_prefix"], job.get("rail"), job.get("guard", False))
        except TimeoutError as e:
            return online_worker._failed(job, f"tiến trình điều khiển riêng: {e}")


class SimJob:
    """Thay far_move._Job: việc nền chạy xen với luồng chính theo đồng hồ giả lập. Hai luồng không bao giờ chạy cùng lúc; mỗi khi việc nền ngủ
    (chờ MoveIt) hay tính xong, nó nhường lượt và chỉ chạy tiếp khi đồng hồ đã qua thời gian ngủ + thời gian CPU nó đã tốn."""

    def __init__(self, clk, fn, cpu=True):
        self.clk, self.val, self.err, self.over, self.use_cpu = clk, None, None, False, cpu
        self.go, self.back = threading.Semaphore(0), threading.Semaphore(0)
        self.t0, self.slept, self.wake = clk.t, 0.0, clk.t

        def work():
            self.go.acquire()
            self.cpu0 = real_time.thread_time()
            try:
                self.val = fn()
            except BaseException as e:                                                             # noqa: BLE001
                self.err = e
            cpu = self.cpu()                                                                        # việc chỉ đọc cảnh (vài ms) không bị làm tròn lên 0.25 s
            self.wake, self.over = self.t0 + self.slept + (math.ceil(cpu / 0.25) * 0.25 if cpu > 0.05 else 0.0), True
            self.back.release()
        self.th = threading.Thread(target=work, daemon=True)
        clk.jobs.append(self)
        self.th.start()
        self.step()

    def cpu(self):
        return min(real_time.thread_time() - self.cpu0, 20.0) if self.use_cpu else 0.0

    def step(self):
        """Luồng chính: cho việc nền chạy tới lần nhường kế tiếp."""
        self.go.release()
        self.back.acquire()

    def pause(self, dt):
        """Việc nền ngủ dt: nhường lượt."""
        if self.clk.over:                                                      # ca đã xong
            raise SystemExit
        self.slept += max(dt, 1e-6)
        self.wake = self.t0 + self.slept + math.floor(self.cpu() / 0.25) * 0.25
        self.back.release()
        self.go.acquire()

    def advance(self):
        while not self.over and self.wake <= self.clk.t + 1e-9:
            self.step()
        if self.over and self in self.clk.jobs:
            self.clk.jobs.remove(self)

    def done(self, timeout):
        if not (self.over and self.wake <= self.clk.t + 1e-9):
            self.clk.sleep(timeout)
        return self.over and self.wake <= self.clk.t + 1e-9

    def result(self):
        if self.err is not None:
            raise self.err
        return self.val


def plan_time(t0):
    return math.ceil(min(real_time.thread_time() - t0, 20.0) / 0.25) * 0.25


def go_like_pick_place(rig, q1, excl, log):
    """Bước đi xa đúng như pick_place làm (bước về home): lập, chạy, hỏng vì vật mới tới thì chờ rồi làm lại. Trả về mã lỗi MoveIt."""
    pp = object.__new__(pick_place.PickPlace)
    pp.mp, pp.glob, pp.excl, pp._ghost_ids, pp._obj_id, pp.glob_stats, pp.home_thread = rig, "cbf+plan", tuple(excl), (), None, [], None
    pp._global_excl = lambda e, g: tuple(e)
    pp.sc = types.SimpleNamespace(world_objects=lambda: {o.id: o for o in rig.w.scene_msg().world.collision_objects})
    pp._world0 = pp._world_sig({o.id: o for o in rig.w.statics})
    last = [MoveItErrorCodes.FAILURE]

    def step():
        last[0] = pp.go_retry(q1, av.SPEED)
        pp.check(last[0], "đi xa")
    try:
        pp._when_clear(step)
    except pick_place.Fail as e:
        log.append(f"Fail: {e}")
    return last[0]


def setup():
    """(cảnh cho bộ lập đường, cảnh cho bộ đo, T world -> base, cảnh của tiến trình 100 Hz). Dùng lại cho mọi ca."""
    sg = db.setup()
    acm = sg.acm
    geom.ACM.from_msg = classmethod(lambda cls, m: acm.copy())
    sys.path.insert(0, os.path.join(db.DESC, "..", "robot7dof_vision"))
    child = geom.SceneGeom(db.robot_model())
    child.acm = acm
    return sg, geom.SceneGeom(db.robot_model()), db.T_BW.copy(), child


def run(env, case, seed=0, quiet=True):
    """case: dict(q0, q1, statics, held, movers, exclude=(), rail=None, world={}). Trả về dict số đo."""
    sg, chk, T, sg_child = env
    w = World(sg, chk, T, case.get("statics", []), case.get("held", False), case.get("movers", []), case["q0"], seed, **case.get("world", {}))
    truth = w.scene_msg()
    chk.load_scene(truth)
    if case.get("place") is not None:                            # vật được đặt đúng `place` giây sau khi robot bắt đầu lần chạy đầu tiên (âm: không dùng)
        m, dt = case["movers"][0], case["place"]
        m.t_on = math.inf
        w.on_start = lambda t: setattr(m, "t_on", min(m.t_on, t + dt))
    rig, log = SimRig(w, case.get("online", True), sg_child), []
    out = sys.stdout
    if quiet:
        sys.stdout = open(os.devnull, "w", encoding="utf-8")
    try:
        w.clk.sleep(case.get("lead_in", 0.3))
        if case.get("stand") is not None:                          # đang tìm tư thế gắp: chỉ tính, robot đứng yên (PickAccess.access)
            if hasattr(rig, "guarded"):
                rig.guarded(lambda: w.clk.sleep(case["stand"]), ())
            else:
                w.clk.sleep(case["stand"])                         # tới 1424a6a: luồng chính tự tính, không ai canh
            code = MoveItErrorCodes.SUCCESS
        elif case.get("line") is not None:
            code = rig.exec_joint_path(case["line"], case.get("speed", 0.2), monitor=dict(exclude=tuple(case.get("exclude", ())), what="thẳng", d_plan=None,
                                                                                         rail=case.get("rail")))
        else:
            code = go_like_pick_place(rig, case["q1"], case.get("exclude", ()), log)
    except Exception as e:                                       # noqa: BLE001 - ngoại lệ là một kết quả cần ghi lại
        code = f"ngoại lệ {type(e).__name__}: {e}"
        if case.get("debug"):
            raise
    finally:
        if quiet:
            sys.stdout.close()
            sys.stdout = out
    t_end = w.now
    w.clk.sleep(case.get("tail", 1.0))                           # chương trình xong rồi robot có đứng yên, có bị đâm không
    w.clk.over = True                                            # các luồng nền thoát ở lần ngủ kế tiếp
    for j in list(w.clk.jobs):
        while not j.over:
            j.step()
    goal = np.asarray(case["q1"] if case.get("line") is None else case["line"][-1], float)
    C = np.array([c for _, c in w.cmd_log]) if w.cmd_log else np.zeros((1, 7))
    tc = np.array([c[0] for c in w.cmd_log]) if w.cmd_log else np.zeros(1)
    Q = np.array([x[1] for x in w.log])
    V = np.diff(Q, axis=0) / 0.02
    run_ = np.linalg.norm(V[:, :6], axis=1) > math.radians(2.0)
    ox = rig.online
    return dict(code=code, t=t_end, d_dyn=w.d_dyn, d_stat=w.d_stat, hit=w.hit, at_goal=float(np.degrees(np.max(np.abs(w.q - goal)[:6]))),
                v_end=float(np.degrees(np.max(np.abs(w.v)))), rejects=w.rejects, under=w.under, handoff=0 if ox is None else ox.n_handoff,
                react=[r["react_ms"] for r in (ox.runs if ox else []) if r.get("react_ms") is not None], override=w.guard.n_braked + w.guard.n_scaled,
                resync=sum(r.get("resync", 0) for r in (ox.runs if ox else [])), starts=int(np.sum(np.diff(run_.astype(int)) == 1)),
                a_max=float(np.degrees(np.abs(np.diff(V[:, :6], axis=0)).max()) / 0.02) if len(V) > 1 else 0.0, reasons=[r["reason"] for r in (ox.runs if ox else [])],
                log=log, world=w, cmd=(tc, C))


if __name__ == "__main__":
    env = setup()
    r = run(env, dict(q0=db.Q_A, q1=db.Q_B, movers=[], debug=True), quiet=False)
    print({k: v for k, v in r.items() if k not in ("world", "cmd", "log")})
