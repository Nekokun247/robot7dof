"""Giai đoạn 3 — chạy một đường trong không gian khớp bằng CBF-QP TRỰC TUYẾN (100 Hz) thay cho gửi cả quỹ đạo.

MovePose.execute() gọi OnlineExec.run() khi bật chế độ trực tuyến (pick_place --online). Mỗi chu kỳ:
  1. vật cản tĩnh + tự va chạm: geom.SceneGeom (mesh lồi, Planning Scene), bỏ các khối cam_obs_<id> của chính vật
     cản đang chuyển động (đã có bản động chính xác hơn, không bị nới theo vận tốc và trễ của Planning Scene);
  2. vật cản động: /obstacles/json (camera thật hoặc dyn_obstacle_sim), dự đoán tới t + τ;
  3. online_cbf.OnlineTracker.step -> một điểm đặt -> /robot/servo_cmd (seq trong header.frame_id);
  4. /robot/servo_state của bridge: q_sent sau tầng giám sát SSM (đồng bộ lại khi bị ghi đè), lead = số điểm đang chờ
     trong MCU -> canh nhịp vòng lặp (giữ ~4 điểm = 40 ms).
Kẹt thật (blocked) -> trả MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE để pick_place lập lại đường từ chỗ đang đứng.
"""
from __future__ import annotations

import copy
import json
import math
import os
import sys
import threading
import time

import numpy as np
from moveit_msgs.msg import MoveItErrorCodes
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from rclpy import ok as rclpy_ok

from robot7dof_bridge import kin
from robot7dof_bridge.dyn_obstacles import ObstacleStore, dyn_proximities, parse_obstacles_json
from robot7dof_bridge.online_cbf import CONTROLLER_REV, OnlineParams, OnlineTracker, join_start
from robot7dof_bridge.safety import box_distance, robot_spheres

MAX_BURST = 6              # tính bù tối đa ngần này điểm trong một lần thức
CLEAR_WAIT_S = 6.0         # kẹt vì vật cản động: giữ an toàn tại chỗ tối đa ngần này giây chờ nó rời đi
# số điểm muốn có sẵn trong bộ đệm MCU (8 × 10 ms): chịu được Python / WSL khựng ~50 ms. Robot hay hụt điểm (TRAJ_STATUS
# underruns tăng) thì tăng lên (ROBOT7DOF_ONLINE_LEAD=8), đổi lại trễ phản ứng tăng thêm 10 ms mỗi điểm.
ENGAGE_M = 0.15            # chế độ lai: vật cản động sẽ cách robot < 15 cm trong 0.6 s tới -> chuyển sang trực tuyến
ENGAGE_HUMAN_M = 0.40      # vật đi vào từ mép ảnh (có thể là người)
T_TTC = float(os.environ.get("ROBOT7DOF_HYBRID_TTC", "1.0"))   # còn < T_TTC giây tới ngưỡng -> chuyển sang trực tuyến
# v0.23 vùng CHẬM (như trường cảnh báo của robot tự hành): vật cản động dự đoán cách robot < ngưỡng chuyển giao + SLOW_M
# -> MCU phát quỹ đạo chậm lại (TRAJ_SCALE) tỉ lệ theo khoảng cách, thấp nhất SLOW_MIN (thời lượng ≤ 1/SLOW_MIN lần,
# trong giới hạn allowed_execution_duration_scaling 2.0 của MoveIt kể cả phần bridge kéo giãn ~20 %)
SLOW_M = float(os.environ.get("ROBOT7DOF_SLOW_M", "0.30"))
SLOW_MIN = float(os.environ.get("ROBOT7DOF_SLOW_MIN", "0.7"))
SILENT_HOLD_S = 0.3        # v0.32: bridge im lặng quá mức này -> ngừng gửi điểm, robot đứng yên ở điểm cuối, chờ tiếp
SILENT_FAIL_S = 1.0        # ... quá mức này mới báo lỗi (trước v0.32: báo lỗi ngay ở 0.3 s)
KEEPALIVE_S = 0.1          # lâu hơn mức này không có /robot/servo_state mới -> vẫn tính và gửi 1 điểm
LEAD_TARGET = int(os.environ.get("ROBOT7DOF_ONLINE_LEAD", "8"))


class OnlineExec:
    def __init__(self, node, params: OnlineParams | None = None, obstacles_topic="/obstacles/json",
                 cam_prefix="cam_obs_", log=print):
        self.node = node
        self.p = params or OnlineParams()
        self.log = log
        self.cam_prefix = cam_prefix
        self.store = ObstacleStore(stale_s=0.5)
        self.pub = node.create_publisher(JointState, "/robot/servo_cmd", 10)
        node.create_subscription(String, "/robot/servo_state", self._on_state, 10)
        node.create_subscription(String, obstacles_topic, self._on_obs, 10)
        self._st_lock = threading.Lock()
        self._state = None
        self.runs = []                    # thống kê mỗi lần chạy (cho thực nghiệm)
        self.qd_scale_fb = self.p.cbf.qd_scale
        self.use_scale = False            # v0.23: vùng chậm / dừng trên đường khi chuyển giao kiểu dừng êm
        self.scale_ramp_s = 0.25
        self.scale_stop_ms = 100
        self.auto = True                  # chế độ lai (mặc định): chỉ trực tuyến khi có vật cản động ở gần
        self.n_handoff = 0
        self._T = None
        self.log(f"  bộ điều khiển trực tuyến bản {CONTROLLER_REV} ({os.path.dirname(os.path.abspath(__file__))})")
        self._apply_bridge_params()
        self.qlog = os.environ.get("ROBOT7DOF_ONLINE_QLOG")      # CSV điểm đặt: giờ PHÁT trên MCU (số điểm × dt), q1..q7
        self.qt = 0.0
        self.q_cmd = None                     # điểm lệnh cuối của đoạn trước (join_start)
        self._refresh_stop = threading.Event()
        import atexit
        atexit.register(self._refresh_stop.set)              # luồng nền dừng trước khi rclpy giải phóng node
        threading.Thread(target=self._refresher, daemon=True).start()
        # vòng 100 Hz chạy trong TIẾN TRÌNH RIÊNG (online_worker): không tranh GIL với lập kế hoạch / executor ROS
        self.worker = None
        if os.environ.get("ROBOT7DOF_ONLINE_PROC", "1") != "0":
            try:
                from robot7dof_bridge.online_worker import WorkerHandle
                try:
                    sim_t = bool(node.get_parameter("use_sim_time").value)
                except Exception:                                # noqa: BLE001
                    sim_t = False
                self.worker = WorkerHandle(use_sim_time=sim_t, log=log)
                atexit.register(self.worker.close)
            except Exception as e:                               # noqa: BLE001
                log(f"  (không mở được tiến trình điều khiển riêng: {e}; chạy trong tiến trình)")

    def _apply_bridge_params(self):
        """Lấy online_dt_ms, online_f1_vel_pct của bridge: chu kỳ bộ điều khiển phải bằng chu kỳ phát của MCU, và vận
        tốc khớp không vượt trần F1 / 1.3 (như chế độ cũ đặt F1 = 1.3 × đỉnh vận tốc)."""
        try:
            from rcl_interfaces.srv import GetParameters
            cli = self.node.create_client(GetParameters, "/robot_bridge/get_parameters")
            if not cli.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("không thấy /robot_bridge")
            rq = GetParameters.Request()
            rq.names = ["online_dt_ms", "online_f1_vel_pct", "online_mode", "traj_mode", "handoff_seamless_mode3",
                        "scale_ramp_ms", "scale_stop_ms"]
            r = self.node.wait(cli.call_async(rq), timeout=3.0)
            def num(v, default):                                  # tham số có thể là số nguyên hoặc số thực
                x = v.double_value if v.type == 3 else (v.integer_value if v.type == 2 else 0)
                return x or default
            dt_ms = int(round(num(r.values[0], 10)))
            f1 = float(num(r.values[1], 100.0))
            mode = int(round(num(r.values[2], 3))) if len(r.values) > 2 else 3
            if len(r.values) > 5 and r.values[3].type == 2:
                # chuyển giao kiểu dừng êm (chế độ 3, mặc định) mới dùng vùng chậm + lệnh dừng trên đường (TRAJ_SCALE);
                # nối tiếp (FB): CBF-QP giả định mỗi điểm phát đúng dt nên không được phát chậm hơn
                seam = r.values[3].integer_value != 3 or bool(r.values[4].bool_value)
                ramp = r.values[5].integer_value if r.values[5].type == 2 else 250     # 0 = tắt (bridge.yaml)
                self.use_scale = not seam and ramp > 0 and os.environ.get("ROBOT7DOF_TRAJ_SCALE", "1") != "0"
                self.scale_ramp_s = max(ramp, 1) / 1000.0
                if len(r.values) > 6 and r.values[6].type == 2:
                    self.scale_stop_ms = int(r.values[6].integer_value)
            if mode != 3:
                f1 = 130.0                                      # FB: tốc độ tính theo từng điểm, không có trần F1
            self.node.destroy_client(cli)
        except Exception as e:                                   # noqa: BLE001
            self.log(f"  (không đọc được tham số bridge: {e}; dùng 10 ms, F1 100 %)")
            dt_ms, f1, mode = 10, 100.0, 3
        self.p.dt = dt_ms / 1000.0
        self.qd_scale_fb = self.p.cbf.qd_scale             # phiên tiếp quản ở chế độ FB: không có trần F1
        self.p.cbf.qd_scale = min(self.p.cbf.qd_scale, f1 / 100.0 / 1.3)
        self.log(f"  (trực tuyến: chu kỳ {dt_ms} ms, chế độ phát {mode}, F1 {f1:.0f} % vmax -> vận tốc khớp ≤ "
                 f"{100 * self.p.cbf.qd_scale:.0f} % vmax)")

    def has_moving(self):
        """Có vật cản động (luồng vật cản còn mới) không."""
        obs, _ = self.store.snapshot()
        return bool(obs) and not self.store.stale(self.now())

    # ---------------- chế độ lai: có cần chuyển sang trực tuyến không
    def threat(self, poses):
        """poses = [(h giây tới, q)]: robot (mô hình cầu) tại các tư thế sắp tới so với vật cản động dự đoán tới cùng lúc.
        True khi có vật cản động sẽ cách robot < ENGAGE_M (người / vật đi vào từ mép ảnh: < ENGAGE_HUMAN_M)."""
        obs, t_rx = self.store.snapshot()
        t = self.now()
        if not obs or self.store.stale(t):
            return False
        if self._T is None:
            mir = self.node.mirror
            self._T = self.node.T_base(mir.geom.robot.root)
        Rb, tb = self._T[:3, :3], self._T[:3, 3]
        # Kích hoạt theo THỜI GIAN TỚI VA CHẠM: d_h = khoảng cách dự đoán sau h giây; vận tốc khép lại ước lượng
        # (d_0 − d_h)/h. Chuyển sang trực tuyến khi d_h < ngưỡng, hoặc khi với vận tốc khép lại đó robot chỉ còn
        # < T_TTC giây trước khi chạm ngưỡng -> vật lao nhanh được phát hiện sớm hơn vật đi chậm (đủ thời gian lùi).
        for ob in obs:
            lim = ENGAGE_HUMAN_M if ob.motion in ("entering", "human") else ENGAGE_M
            d0 = None
            for h, q in poses:
                C, r, _ = robot_spheres(kin.fk_frames(q))
                c = Rb @ ob.center_at(t + h) + tb
                d, _ = box_distance(C, c, ob.size / 2.0, Rb @ ob.R())
                dh = float(np.min(d - r))
                if dh < lim:
                    return True
                if d0 is None:
                    d0 = dh
                elif h > 0:
                    closing = (d0 - dh) / h
                    if closing > 1e-3 and (d0 - lim) / closing < T_TTC:
                        return True
        return False

    def clearance(self, poses):
        """Khoảng cách dự đoán nhỏ nhất (m) từ robot (mô hình cầu) tới vật cản động, TRỪ ngưỡng chuyển giao của từng
        vật — âm: đã trong vùng chuyển giao. None: không có vật cản động."""
        obs, _ = self.store.snapshot()
        t = self.now()
        if not obs or self.store.stale(t):
            return None
        if self._T is None:
            mir = self.node.mirror
            self._T = self.node.T_base(mir.geom.robot.root)
        Rb, tb = self._T[:3, :3], self._T[:3, 3]
        best = math.inf
        for ob in obs:
            lim = ENGAGE_HUMAN_M if ob.motion in ("entering", "human") else ENGAGE_M
            for h, q in poses:
                C, r, _ = robot_spheres(kin.fk_frames(q))
                d, _ = box_distance(C, Rb @ ob.center_at(t + h) + tb, ob.size / 2.0, Rb @ ob.R())
                best = min(best, float(np.min(d - r)) - lim)
        return best

    def slow_scale(self, clear):
        """Hệ số thời gian của vùng chậm theo clearance(): 1 khi xa hơn SLOW_M, giảm tuyến tính tới SLOW_MIN."""
        if clear is None or clear >= SLOW_M:
            return 1.0
        return SLOW_MIN + (1.0 - SLOW_MIN) * max(0.0, clear) / SLOW_M

    # ---------------- ROS
    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _on_obs(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        t = self.now()
        self.store.update(parse_obstacles_json(data, t, only_moving=True), t)

    def _on_state(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self._st_lock:
            self._state = d

    def state(self):
        with self._st_lock:
            return self._state

    def _refresher(self):
        """Đọc lại Planning Scene (vật cản bán tĩnh mới) ngoài vòng điều khiển, tối đa 10 lần / s."""
        while not self._refresh_stop.is_set():
            if not rclpy_ok():
                return
            try:
                if self.node.geom_mode == "inproc" and self.node._mirror is not None:
                    self.node._mirror.refresh()
            except Exception:                                   # noqa: BLE001
                pass
            time.sleep(0.1)

    # ---------------- môi trường chạy cho control_loop (chạy trong tiến trình)
    def reset_state(self):
        with self._st_lock:
            self._state = None

    def idle(self, sec):
        time.sleep(sec)

    def publish(self, q, seq):
        self._publish(q, seq)

    def _publish(self, q, seq):
        m = JointState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = str(seq)
        m.name = [f"joint{i}" for i in range(1, 8)]
        m.position = [float(x) for x in q]
        self.pub.publish(m)

    # ---------------- chạy một đường
    def run(self, qs, exclude=(), what="", d_plan=None, timeout=None, start=None):
        """start (chế độ lai, firmware ≥ v0.22): tiếp quản quỹ đạo nạp trước KHÔNG dừng — dict q (rad, điểm cuối MCU còn
        giữ), qd (rad/s), dt (s, chu kỳ của phiên đang chạy), kept (số điểm MCU còn giữ)."""
        node = self.node
        mir = node.mirror
        mir.refresh()
        T = node.T_base(mir.geom.robot.root)
        p = copy.deepcopy(self.p)
        if start is not None:
            p.dt = float(start["dt"])
            if start.get("mode", 3) != 3:
                p.cbf.qd_scale = self.qd_scale_fb
        # vật cản tĩnh: như tầng giám sát bán tĩnh, đường được phép sát hơn d_s nếu lúc lập đã sát như vậy
        if d_plan is not None and d_plan < p.cbf.d_safe:
            p.cbf.d0 = max(0.0, d_plan - 0.001 - p.cbf.e_track)
        if start is None:
            q0, qs = join_start(qs, node.arm_q(), self.q_cmd)
        else:
            q0 = np.asarray(start["q"], float)
        jump = np.degrees(np.abs(q0 - (q0 if self.q_cmd is None else self.q_cmd)))       # nấc nhảy của lệnh ở chỗ nối đoạn
        res = None
        if self.worker is not None:
            res = self.worker.run(dict(qs=[np.asarray(x, float) for x in qs], p=p, exclude=tuple(exclude), what=what,
                                       d_plan=d_plan, timeout=timeout, start=start, q0=q0, T=T,
                                       secondary=node.far_secondary, cam_prefix=self.cam_prefix, qt=self.qt))
            if res is None:                                  # tiến trình riêng hỏng: chạy trong tiến trình từ giờ
                self.log("  (tiến trình điều khiển riêng không trả lời — chuyển sang chạy trong tiến trình)")
                self.worker = None
        if res is None:
            self.mir = mir
            res = control_loop(self, qs, p, exclude, what, d_plan, timeout, start, q0, T, node.far_secondary,
                               self.cam_prefix)
        code, reason, q_last, rec = res
        self.q_cmd = None if q_last is None else np.asarray(q_last, float).copy()
        self.qt = rec.pop("qt", self.qt)
        # chờ MCU phát hết các điểm đã gửi và robot đứng yên
        if code == MoveItErrorCodes.SUCCESS:
            node.wait_reached(q_last, timeout=3.0)
            bad = not_following(q_last, node.arm_q())
            if bad:                                          # 23/12: firmware cũ đứng yên mà vẫn báo xong, tay kẹp đóng vào khoảng không
                code, reason = MoveItErrorCodes.CONTROL_FAILED, bad
                rec["code"], rec["reason"] = int(code), reason
        else:
            node.wait_reached(None, timeout=3.0)
        self.runs.append(rec)
        tag = "trực tuyến" + (f" {what}" if what else "")
        self.log(f"  [{tag}] {rec['t']:.2f} s, d_động_min {rec['d_dyn_min_mm']} mm, d_tĩnh_min {rec['d_static_min_mm']} "
                 f"mm, chờ {rec['t_wait']} s, SSM giới hạn {rec['ssm_active']} chu kỳ, giám sát ghi đè {rec['override']}, "
                 f"chu kỳ tính {rec['t_step_ms_mean']}/{rec['t_step_ms_max']} ms, tính bù {rec['late']} lần, "
                 f"bộ đệm MCU thấp nhất {rec['lead_min']} điểm" + rec.get("where", "")
                 + (f" -> {reason}" if reason else ""))
        a, j = np.asarray(rec["a_cmd_dps2"]), int(np.argmax(rec["a_cmd_dps2"]))
        self.log(f"    lệnh [{rec.get('rev', 'mã CŨ')}, hãm {p.ramp_stop_s:g} s]: gia tốc lớn nhất J{j + 1} {a[j]:.0f} °/s², nấc nối J{int(np.argmax(jump)) + 1} "
                 f"{jump.max():.2f}°" + ("  <-- LỆNH GIẬT" if a[j] > 60 or jump[:6].max() > 0.05 else ""))
        return code


NOT_FOLLOWING_DEG = 3.0    # J1..J6 còn cách đích hơn mức này sau 3 s chờ: robot không đi theo lệnh (không phải nhiễu hay trễ bám)


def not_following(q_goal, q_real):
    """None, hoặc câu mô tả khi robot không đi theo các điểm trực tuyến. Không xét J7 (số đọc servo nhiễu)."""
    e = np.degrees(np.abs(np.asarray(q_goal, float)[:6] - np.asarray(q_real, float)[:6]))
    j = int(np.argmax(e))
    return None if e[j] <= NOT_FOLLOWING_DEG else f"robot không đi theo lệnh: J{j + 1} còn cách đích {e[j]:.1f}°"


def empty_rec(what, code, reason, qt=0.0):
    """Bản ghi thống kê khi một đường không chạy được (cùng khoá với control_loop)."""
    return {"what": what, "underruns": 0, "code": int(code), "reason": reason, "t": 0.0, "steps": 0,
            "d_dyn_min_mm": None, "pair_dyn": "", "d_static_min_mm": None, "slack_max": 0.0, "slack_static_max": 0.0,
            "ssm_active": 0, "dyn_active": 0, "t_wait": 0.0, "dev_max_deg": 0.0, "t_step_ms_max": 0.0,
            "t_step_ms_mean": 0.0, "late": 0, "lead_min": None, "resync": 0, "override": 0, "lead_mean": None,
            "modes": {}, "qt": qt, "a_cmd_dps2": [0.0] * 7, "rev": CONTROLLER_REV}


def control_loop(rt, qs, p, exclude, what, d_plan, timeout, start, q0, T, secondary, cam_prefix):
    """Vòng điều khiển trực tuyến (một đường). rt: môi trường chạy — now(), state(), reset_state(), publish(q, seq),
    store (ObstacleStore), mir (lock, geom, _sync_fingers), idle(giây), qlog, qt. Dùng chung cho chạy trong tiến
    trình (OnlineExec) và tiến trình riêng (online_worker). Trả về (code, reason, q_last, rec)."""
    mir = rt.mir
    Rb, tb = T[:3, :3], T[:3, 3]
    excl = tuple(exclude)
    dyn_ids = set()

    def static_fn(q):
        ign = excl + tuple(f"{cam_prefix}{i}" for i in dyn_ids)
        with mir.lock:
            mir._sync_fingers()
            rows = mir.geom.distances(q, p.cbf.d_act, True, ign)
        return [kin.Proximity(d, int(k), Rb @ pp + tb, Rb @ n, int(ko), Rb @ po + tb, body, other)
                for d, body, _l, k, other, ko, pp, po, n in rows]

    def dyn_fn(q, t):
        obs, _ = rt.store.snapshot()
        dyn_ids.clear()
        dyn_ids.update(o.oid for o in obs)
        if not obs:
            return []
        with mir.lock:
            return dyn_proximities(mir.geom, q, obs, t, T, max_distance=p.d_act_dyn + 0.05, k_std=2.0,
                                   exclude=excl)

    sys.setswitchinterval(0.001)          # luồng lập trước (Python) không giữ GIL lâu làm trễ nhịp 10 ms
    qd0 = None if start is None else np.asarray(start["qd"], float)
    lead0 = 0 if start is None else int(start.get("kept", 0))
    path = [q0] + [np.asarray(x, float) for x in qs]
    tr = OnlineTracker(path, p, static_fn, dyn_fn, secondary=secondary, q0=q0, qd0=qd0)
    dt = p.dt
    seq0 = int(time.time() * 1000) % 1_000_000_000
    sent = {}
    seq = seq0
    t_loop = time.perf_counter()
    t_start = rt.now()
    t_lim = (timeout or (tr.L / max(p.v_path, 1e-3) * 4 + 30.0))
    n_resync = n_override = n_late = 0
    lead_hist, modes = [], {}
    code = MoveItErrorCodes.SUCCESS
    reason = ""
    last_seq_seen = None
    t_clear = t_free = None
    rep_seq, rep_t, lead_min = None, time.perf_counter(), 99
    t_loop0 = time.perf_counter()
    qf = open(rt.qlog, "a", encoding="utf-8") if rt.qlog else None
    t_state = time.perf_counter()
    rt.reset_state()
    while True:
        t = rt.now()
        if t - t_start > t_lim:
            code, reason = MoveItErrorCodes.TIMED_OUT, "quá thời gian"
            break
        st = rt.state()
        if st is not None:
            t_state = time.perf_counter() if st.get("seq") != last_seq_seen else t_state
        silent = time.perf_counter() - t_state
        if silent > SILENT_FAIL_S:                           # bridge không trả lời: dừng (MCU tự đứng yên)
            code, reason = MoveItErrorCodes.CONTROL_FAILED, "mất /robot/servo_state từ bridge"
            break
        hold = False
        if st is not None and st.get("seq") != last_seq_seen:
            last_seq_seen = st.get("seq")
            try:
                k = int(st["seq"])
            except (KeyError, TypeError, ValueError):
                k = None
            if k is not None and k in sent:
                lead_hist.append(st.get("lead", 0))
                modes[st.get("mode")] = modes.get(st.get("mode"), 0) + 1
                hold = st.get("mode") == "stop"
                if st.get("override"):
                    n_override += 1
                    q_s = np.asarray(st["q_sent"], float)
                    if np.max(np.abs(q_s - sent[k])) > 1e-6:      # tầng giám sát đã ghi đè: đồng bộ lại
                        tr.resync(q_s + (tr.q - sent[k]), None)
                        n_resync += 1
                for kk in [x for x in sent if x <= k]:
                    sent.pop(kk, None)
                if st.get("err") and not st.get("ok", True):
                    code, reason = MoveItErrorCodes.CONTROL_FAILED, st["err"]
                    break
        # Số điểm cần tính NGAY lần thức này để bộ đệm MCU luôn có ~LEAD_TARGET điểm. Ước lượng số điểm đang chờ
        # trong MCU = lead lần báo cuối + điểm gửi sau lần báo đó − số nhịp 10 ms đã trôi qua. Bị khựng (GIL, WSL)
        # thì lần thức sau tính bù một loạt điểm ngay — bộ đệm không cạn trừ khi khựng lâu hơn LEAD_TARGET × dt.
        if st is not None and st.get("seq") is not None:
            if st.get("seq") != rep_seq:
                rep_seq, rep_t = st.get("seq"), time.perf_counter()
            try:
                after = seq - int(rep_seq)
            except (TypeError, ValueError):
                after = 0
            lead_est = st.get("lead", 0) + after - (time.perf_counter() - rep_t) / dt
        else:
            lead_est = lead0 + seq - seq0 - (time.perf_counter() - t_loop0) / dt
        n_make = int(min(MAX_BURST, max(0, math.ceil(LEAD_TARGET - lead_est))))
        if seq == seq0 or time.perf_counter() - t_state > KEEPALIVE_S:
            n_make = max(n_make, 1)                        # điểm đầu / lâu không có trạng thái: vẫn gửi 1 điểm
        if silent > SILENT_HOLD_S:
            n_make = 0                                     # im lâu: thôi gửi (hàng đợi ROS chỉ 50 tin), chờ bridge trả lời lại
        stop = False
        for _ in range(n_make):
            # vật cản dự đoán tới lúc MCU thật sự phát điểm này (sau ~lead điểm), không phải lúc tính
            t_play = t + max(lead_est, 0.0) * dt
            q_cmd, info = tr.step(t_play, hold=hold or t_clear is not None)
            lead_est += 1
            seq += 1
            sent[seq] = q_cmd.copy()
            rt.publish(q_cmd, seq)
            if qf is not None:
                qf.write(f"{rt.qt + (seq - seq0) * dt:.4f}," + ",".join(f"{v:.6f}" for v in q_cmd) + "\n")
            if tr.state == "done" and t_clear is None:
                stop = True
                break
            if tr.state == "blocked" and t_clear is None:
                code = MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
                reason = info.get("reason", "kẹt")
                t_clear = t                                # chờ vật cản động rời đi rồi mới trả về để lập lại
                t_free = None
            if t_clear is not None:
                # vẫn chạy QP mỗi chu kỳ (giữ yên, lùi nếu vật cản lao tới); vật cản động đã cách xa đủ 0.5 s
                # (hoặc quá CLEAR_WAIT_S) thì trả về cho pick_place lập lại đường trên cảnh sạch
                near = info.get("n_dyn", 0) > 0
                t_free = None if near else (t_free if t_free is not None else t)
                if (t_free is not None and t - t_free > 0.5) or t - t_clear > CLEAR_WAIT_S:
                    stop = True
                    break
        if stop:
            break
        if n_make > 1:
            n_late += 1                                   # lần thức này phải tính bù
        if st is not None:
            lead_min = min(lead_min, st.get("lead", LEAD_TARGET))
        t_loop += dt
        rem = t_loop - time.perf_counter()
        if rem > 0:
            rt.idle(rem)
        elif rem < -0.2:
            t_loop = time.perf_counter()
    if qf is not None:
        qf.close()
        rt.qt += (seq - seq0) * dt + 1.0               # giờ phát trên MCU, các đoạn nối tiếp nhau
    q_last = tr.q.copy()
    s = tr.stats
    under = (st or {}).get("under", 0) if st else 0
    rec = {"what": what, "underruns": under, "code": int(code), "reason": reason, "t": rt.now() - t_start, "steps": tr.k,
           "d_dyn_min_mm": None if s["d_dyn_min"] == math.inf else round(s["d_dyn_min"] * 1000, 1),
           "pair_dyn": s["pair_dyn"],
           "d_static_min_mm": None if s["d_static_min"] == math.inf else round(s["d_static_min"] * 1000, 1),
           "slack_max": round(s["slack_max"], 5), "slack_static_max": round(s.get("slack_static_max", 0.0), 6), "ssm_active": s["n_ssm_active"], "dyn_active": s["n_dyn_active"],
           "t_wait": round(s["t_wait"], 2), "dev_max_deg": round(math.degrees(s["dev_max"]), 1),
           "t_step_ms_max": round(s["t_step_max"] * 1000, 2),
           "t_step_ms_mean": round(s["t_step_sum"] / max(tr.k, 1) * 1000, 2),
           "late": n_late, "lead_min": lead_min, "resync": n_resync, "override": n_override,
           "lead_mean": round(float(np.mean(lead_hist)), 2) if lead_hist else None, "modes": modes}
    rec["qt"] = rt.qt
    rec["rev"], rec["a_cmd_dps2"] = CONTROLLER_REV, [round(float(v), 1) for v in np.degrees(s["a_cmd"])]
    return code, reason, q_last, rec
