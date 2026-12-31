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
from robot7dof_bridge.dyn_obstacles import ObstacleStore, dyn_proximities, predicted_boxes
from robot7dof_bridge.online_cbf import CONTROLLER_REV, OnlineParams, OnlineTracker, Rail, join_start
from robot7dof_bridge.safety import box_distance, robot_spheres

MAX_BURST = 6              # tính bù tối đa ngần này điểm trong một lần thức
STILL_RAD_S = math.radians(1.0)      # lệnh chậm hơn mức này mới được ngắt vòng điều khiển
CLEAR_WAIT_S = 6.0         # kẹt vì vật cản động: giữ an toàn tại chỗ tối đa ngần này giây chờ nó rời đi
# số điểm muốn có sẵn trong bộ đệm MCU (8 × 10 ms): chịu được Python / WSL khựng ~50 ms. Robot hay hụt điểm (TRAJ_STATUS
# underruns tăng) thì tăng lên (ROBOT7DOF_ONLINE_LEAD=8), đổi lại trễ phản ứng tăng thêm 10 ms mỗi điểm.
ENGAGE_M = 0.15            # chế độ lai: vật cản động sẽ cách robot < 15 cm trong 0.6 s tới -> chuyển sang trực tuyến
COMING_M = 0.05           # coming(): gần hơn mức này là tới sát
ENGAGE_HUMAN_M = 0.40      # vật đi vào từ mép ảnh (có thể là người)
BLIND_GIVE_S = 5.0         # s: mất camera / mất cảnh lâu hơn mức này thì thôi giữ chỗ chờ, trả về cho bên gọi xử lý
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


# tham số /robot_bridge mà bộ điều khiển trực tuyến phải theo; SSM_PARAMS: tên tham số -> thuộc tính của safety.SSMConfig
SSM_PARAMS = {"ssm_T_r": "T_r", "ssm_a_stop": "a_stop", "ssm_t_s0": "t_s0", "ssm_Z_d": "Z_d", "ssm_Z_r": "Z_r",
              "ssm_v_reduced": "v_reduced", "ssm_entering_is_human": "entering_is_human"}
STOP_ACC, STOP_MAX_MS, STOP_SLOW_MPS, STOP_NEAR_M = 80.0, 300, 0.15, 0.12      # °/s², ms, m/s, m: xem stop_ramp_ms
BRIDGE_PARAMS = ("online_dt_ms", "online_f1_vel_pct", "online_f1_acc_dps2", "handoff_seamless_mode3", "scale_ramp_ms", "scale_stop_ms",
                 "ssm_human_speed", *SSM_PARAMS)


def read_params(node, target, names, timeout=3.0):
    """{tên: giá trị} các tham số của node khác; tham số không có thì giá trị None."""
    from rcl_interfaces.srv import GetParameters
    cli = node.create_client(GetParameters, f"{target}/get_parameters")
    try:
        if not cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"không thấy dịch vụ tham số của {target}")
        rq = GetParameters.Request()
        rq.names = list(names)
        values = node.wait(cli.call_async(rq), timeout=timeout).values
    finally:
        node.destroy_client(cli)
    field = {1: "bool_value", 2: "integer_value", 3: "double_value", 4: "string_value"}
    return {n: getattr(x, field[x.type]) if x.type in field else None for n, x in zip(names, values)}


class OnlineExec:
    def __init__(self, node, params: OnlineParams | None = None, obstacles_topic="/obstacles/json",
                 cam_prefix="cam_obs_", log=print):
        self.node = node
        self.p = params or OnlineParams()
        self.log = log
        self.cam_prefix = cam_prefix
        self.store = ObstacleStore(stale_s=0.5, dynamic_only=True)
        self.pub = node.create_publisher(JointState, "/robot/servo_cmd", 10)
        node.create_subscription(String, "/robot/servo_state", self._on_state, 10)
        node.create_subscription(String, obstacles_topic, self._on_obs, 10)
        self._st_lock = threading.Lock()
        self._state = None
        self.runs = []                    # thống kê mỗi lần chạy (cho thực nghiệm)
        self.use_scale = False            # v0.23: vùng chậm / dừng trên đường khi chuyển giao kiểu dừng êm
        self.scale_ramp_s = 0.25
        self.scale_stop_ms = 100
        self.auto = True                  # chế độ lai (mặc định): chỉ trực tuyến khi có vật cản động ở gần
        self.n_handoff = 0
        self._T = None
        self.log(f"  bộ điều khiển trực tuyến bản {CONTROLLER_REV} ({os.path.dirname(os.path.abspath(__file__))})")
        self._apply_bridge_params()
        self.qlog = os.environ.get("ROBOT7DOF_ONLINE_QLOG")      # CSV điểm đặt: giờ PHÁT trên MCU (số điểm × dt), q1..q7
        self.qt, self.t_det = 0.0, None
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
        """Lấy từ bridge những số mà hai bên phải khớp nhau: chu kỳ phát của MCU, trần vận tốc và gia tốc F1 của driver, cách chuyển giao, cấu
        hình SSM. Vận tốc khớp ≤ trần F1 / 1.3 (như chế độ cũ đặt F1 = 1.3 × đỉnh vận tốc)."""
        p, ssm = self.p, self.p.ssm
        try:
            v = read_params(self.node, "/robot_bridge", BRIDGE_PARAMS)
        except Exception as e:                                   # noqa: BLE001
            self.log(f"  (không đọc được tham số bridge: {e}; dùng 10 ms, F1 100 %)")
            v = {}
        p.dt = int(round(v.get("online_dt_ms") or 10)) / 1000.0
        p.cbf.qd_scale = min(p.cbf.qd_scale, float(v.get("online_f1_vel_pct") or 100.0) / 100.0 / 1.3)
        acc = math.radians(float(v.get("online_f1_acc_dps2") or 0.0))
        if acc > 0.0:                                            # bộ điều khiển không được đòi quá sức driver
            p.a_brake = np.full(kin.N, acc)
            p.a_max = np.minimum(p.a_max, 0.95 * acc)
        for name, attr in SSM_PARAMS.items():
            if v.get(name) is not None:
                setattr(ssm, attr, v[name])
        if v.get("ssm_human_speed") is not None:
            ssm.human.v_fixed = float(v["ssm_human_speed"])
        if v:
            # chuyển giao kiểu dừng êm (mặc định) mới dùng vùng chậm + lệnh dừng trên đường (TRAJ_SCALE); nối tiếp: CBF-QP giả định mỗi
            # điểm phát đúng dt nên không được phát chậm hơn. scale_ramp_ms = 0: tắt
            ramp = v.get("scale_ramp_ms")
            ramp = 250 if ramp is None else int(ramp)
            self.use_scale = not v.get("handoff_seamless_mode3") and ramp > 0 and os.environ.get("ROBOT7DOF_TRAJ_SCALE", "1") != "0"
            self.scale_ramp_s = max(ramp, 1) / 1000.0
            self.scale_stop_ms = int(v.get("scale_stop_ms") or self.scale_stop_ms)
        self.log(f"  (trực tuyến: chu kỳ {1000 * p.dt:.0f} ms, vận tốc khớp ≤ {100 * p.cbf.qd_scale:.0f} % vmax, gia tốc ≤ "
                 f"{math.degrees(p.a_max[0]):.0f} °/s², hãm {math.degrees(p.a_brake[0]):.0f} °/s²; SSM T_r ≥ {1000 * ssm.T_r:.0f} ms, "
                 f"a_dừng {ssm.a_stop:g} m/s²)")

    def prepare(self):
        if self.worker is not None:
            self.worker.prepare()

    def has_moving(self):
        """Có vật cản đang chuyển động (luồng vật cản còn mới) không."""
        obs, _ = self.store.snapshot()
        return any(o.moving for o in obs) and not self.store.stale(self.now())

    def coming(self, q, horizon):
        """Đứng yên ở q thì trong horizon giây tới có vật đang chuyển động nào tới sát không (trước một động tác không ngắt được: đóng / mở kẹp)."""
        obs = [o for o in self.store.snapshot()[0] if o.moving]
        if not obs:
            return False
        if self._T is None:
            self._T = self.node.T_base(self.node.mirror.geom.robot.root)
        Rb, tb = self._T[:3, :3], self._T[:3, 3]
        C, r, _ = robot_spheres(kin.fk_frames(np.asarray(q, float)))
        t = self.now()
        return any(float(np.min(box_distance(C, Rb @ (o.center + o.vel * (t - o.stamp + h)) + tb, o.size / 2.0, Rb @ o.R())[0] - r)) < COMING_M
                   for o in obs for h in np.linspace(0.0, horizon, 11))

    def threat_here(self, q):
        """Robot đang đứng yên ở q: có vật động (không phải người) sắp tới sát không. Người thì đứng yên là đúng (dừng loại 2). Camera đã mất quá BLIND_GIVE_S:
        chỗ thấy lần cuối không còn nói lên điều gì, để chương trình đi tiếp tới chỗ báo lỗi camera."""
        obs = self.store.snapshot()[0]
        return bool(obs) and self.store.blind_s(self.now()) < BLIND_GIVE_S and not any(self.p.ssm.profile_for(o.motion).name == "human" for o in obs) and self.threat([(h, q) for h in (0.0, 0.5, 1.0)])

    def just_seen(self):
        """Có vật vừa hiện ra, camera chưa kịp đo vận tốc."""
        return self.store.just_seen(self.now())

    def tracked(self):
        """Id khối trong Planning Scene của các vật đang chuyển động hoặc vừa đứng lại (vòng trực tuyến xử lý chúng bằng số đo trực tiếp)."""
        return tuple(f"{self.cam_prefix}{o.oid}" for o in self.store.snapshot()[0])

    # ---------------- chế độ lai: có cần chuyển sang trực tuyến không
    def threat(self, poses):
        """poses = [(h giây tới, q)]: robot (mô hình cầu) tại các tư thế sắp tới so với vật cản động dự đoán tới cùng lúc.
        True khi có vật cản động sẽ cách robot < ENGAGE_M (người / vật đi vào từ mép ảnh: < ENGAGE_HUMAN_M).
        Mất luồng camera: vẫn xét các vật thấy lần cuối (dự đoán thêm tối đa 0.5 s), không coi như đường đã trống."""
        obs, _ = self.store.snapshot()
        t = self.now()
        if not obs:
            return False
        if self._T is None:
            mir = self.node.mirror
            self._T = self.node.T_base(mir.geom.robot.root)
        return approaching(obs, t, self._T, poses)

    def clearance(self, poses):
        """Khoảng cách dự đoán nhỏ nhất (m) từ robot (mô hình cầu) tới vật cản động, TRỪ ngưỡng chuyển giao của từng
        vật — âm: đã trong vùng chuyển giao. None: không có vật cản động."""
        obs, _ = self.store.snapshot()
        t = self.now()
        if not obs:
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
        """Hệ số thời gian của vùng chậm theo clearance(): 1 khi xa hơn SLOW_M, giảm tuyến tính tới SLOW_MIN. Mất luồng camera: SLOW_MIN
        (trước 25/12/2026 mất camera làm robot tăng tốc trở lại)."""
        if self.store.blind(self.now()):
            return SLOW_MIN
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
        why = self.store.feed(data, self.now())
        if why:
            self.node.get_logger().warn(f"bỏ một tin /obstacles/json: {why}", throttle_duration_sec=5.0)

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

    def publish(self, q, seq, ack=None):
        self._publish(q, seq, ack)

    def _publish(self, q, seq, ack=None):
        """effort = [ack]: trạng thái mới nhất đã bù lúc tính điểm này, xem servo_guard."""
        m = JointState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = str(seq)
        m.name = [f"joint{i}" for i in range(1, 8)]
        m.position = [float(x) for x in q]
        m.effort = [] if ack is None else [float(ack)]
        self.pub.publish(m)

    # ---------------- chạy một đường
    def run(self, qs, exclude=(), what="", d_plan=None, timeout=None, start=None, t_det=None, rail=None, guard=False):
        """start (chế độ lai, firmware ≥ v0.22): tiếp quản quỹ đạo nạp trước KHÔNG dừng — dict q (rad, điểm cuối MCU còn
        giữ), qd (rad/s), dt (s, chu kỳ của phiên đang chạy), kept (số điểm MCU còn giữ). t_det: lúc phát hiện vật cản động (time.time())."""
        node = self.node
        self.t_det = t_det
        mir = node.mirror
        if t_det is None:                                    # đang né: tiến trình con đã đọc cảnh trong lúc robot dừng (prepare)
            mir.refresh()
        T = node.T_base(mir.geom.robot.root)
        p = copy.deepcopy(self.p)
        if start is not None:
            p.dt = float(start["dt"])
        # vật cản tĩnh: cặp nào trên đường lúc lập đã sát hơn d_s thì riêng cặp đó được sát như vậy. Trước 31/12/2026 hạ d_s của mọi cặp, kể cả
        # biên với vật cản động (d_s động = d_s + z_d)
        if d_plan is not None and d_plan < p.cbf.d_safe:
            with mir.lock:                                   # đọc thẳng bản sao đang có: đang né thì không chờ hỏi lại MoveIt
                p.cbf.tight = tight_pairs(qs, lambda q: mir.geom.distances(q, p.cbf.d_safe, True, tuple(exclude)), p.cbf.d_safe)
        if start is None:
            q0, qs = join_start(qs, node.arm_q(), self.q_cmd)
        else:
            q0 = np.asarray(start["q"], float)
        jump = np.degrees(np.abs(q0 - (q0 if self.q_cmd is None else self.q_cmd)))       # nấc nhảy của lệnh ở chỗ nối đoạn
        res = None
        if self.worker is not None:
            res = self.worker.run(dict(qs=[np.asarray(x, float) for x in qs], p=p, exclude=tuple(exclude), what=what,
                                       d_plan=d_plan, timeout=timeout, start=start, q0=q0, T=T,
                                       secondary=node.far_secondary, cam_prefix=self.cam_prefix, qt=self.qt, t_det=t_det, rail=rail, guard=guard))
            if res is None:                                  # tiến trình riêng hỏng: chạy trong tiến trình từ giờ
                self.log("  (tiến trình điều khiển riêng không trả lời — chuyển sang chạy trong tiến trình)")
                self.worker = None
        if res is None:
            self.mir = mir
            res = control_loop(self, qs, p, exclude, what, d_plan, timeout, start, q0, T, node.far_secondary,
                               self.cam_prefix, rail, guard)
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
                 f"mm{' (' + rec['pair_static'] + ')' if rec['pair_static'] else ''}, T_r {rec['T_r_ms']} ms, mù {rec['blind']} chu kỳ, chờ {rec['t_wait']} s, "
                 + (f"từ lúc phát hiện tới lệnh né đầu tiên {rec['react_ms']} ms, " if rec.get("react_ms") is not None else "") +
                 f"SSM giới hạn {rec['ssm_active']} chu kỳ, "
                 + (f"rút dọc đường thẳng {rec['n_rail'] * p.dt:.2f} s, " if rec.get("n_rail") else "") +
                 f"chủ động né {rec['n_escape'] * p.dt:.2f} s{' (' + rec['escape'] + ')' if rec['escape'] else ''}, giám sát ghi đè {rec['override']}, "
                 f"chu kỳ tính {rec['t_step_ms_mean']}/{rec['t_step_ms_max']} ms, tính bù {rec['late']} lần, "
                 f"bộ đệm MCU thấp nhất {rec['lead_min']} điểm" + rec.get("where", "")
                 + (f" -> {reason}" if reason else ""))
        a, j = np.asarray(rec["a_cmd_dps2"]), int(np.argmax(rec["a_cmd_dps2"]))
        evading = rec["dyn_active"] > 0 or rec["ssm_active"] > 0 or rec["override"] > 0 or rec.get("n_rail", 0) > 0      # né vật cản động: dùng hết gia tốc là đúng
        note = "  <-- LỆNH GIẬT" if jump[:6].max() > 0.05 or (a[j] > 60 and not evading) else ("  (đang né vật cản động)" if a[j] > 60 else "")
        self.log(f"    lệnh [{rec.get('rev', 'mã CŨ')}, hãm {p.ramp_stop_s:g} s]: gia tốc lớn nhất J{j + 1} {a[j]:.0f} °/s², nấc nối J{int(np.argmax(jump)) + 1} "
                 f"{jump.max():.2f}°{note}")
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
            "d_dyn_min_mm": None, "pair_dyn": "", "pair_static": "", "blind": 0, "T_r_ms": 0, "d_static_min_mm": None, "slack_max": 0.0, "slack_static_max": 0.0,
            "ssm_active": 0, "dyn_active": 0, "n_escape": 0, "escape": "", "t_wait": 0.0, "dev_max_deg": 0.0, "t_step_ms_max": 0.0,
            "t_step_ms_mean": 0.0, "late": 0, "lead_min": None, "resync": 0, "override": 0, "lead_mean": None,
            "modes": {}, "qt": qt, "a_cmd_dps2": [0.0] * 7, "rev": CONTROLLER_REV}


class McuLink:
    """Phía máy tính của luồng điểm 100 Hz: điểm nào đã gửi, bridge báo gì về điểm đó, bộ đệm MCU còn bao nhiêu điểm.

    on_state(st)  đọc /robot/servo_state; trả về (giữ yên?, lỗi hoặc None, độ lệch q khi tầng giám sát ghi đè hoặc None)
    lead()        ước lượng số điểm đang chờ trong MCU
    to_make()     số điểm phải tính ngay lần thức này"""

    def __init__(self, dt, lead0):
        now = time.perf_counter()
        self.dt, self.lead0 = dt, lead0
        self.seq0 = self.seq = int(time.time() * 1000) % 1_000_000_000
        self.sent = {}                                       # số thứ tự -> q đã gửi, chưa được báo lại
        self.ack = self.seq0                                 # trạng thái mới nhất đã bù; gửi kèm mỗi điểm để tầng giám sát biết điểm nào còn thiếu bù
        self.t0 = self.t_state = self.rep_t = now            # lúc bắt đầu; lúc có trạng thái mới gần nhất
        self.rep_seq, self.rep_lead = None, 0
        self.lead_hist, self.modes, self.n_override = [], {}, 0
        self.qd_sent = None                                  # vận tốc sau tầng giám sát, chỉ khi tin mới nhất là ghi đè

    def silent(self):
        return time.perf_counter() - self.t_state

    def push(self, q):
        self.seq += 1
        self.sent[self.seq] = q.copy()
        return self.seq

    def on_state(self, st):
        """Trạng thái cũ hoặc không phải của các điểm đang chờ thì bỏ qua."""
        if st is None:
            return False, None, None
        self.rep_lead = st.get("lead", 0)
        if st.get("seq") == self.rep_seq:
            return False, None, None
        self.rep_seq = st.get("seq")
        self.t_state = self.rep_t = time.perf_counter()
        try:
            k = int(self.rep_seq)
        except (TypeError, ValueError):
            return False, None, None
        if k not in self.sent:
            return False, None, None
        mode, q_k = st.get("mode"), self.sent[k]
        self.lead_hist.append(self.rep_lead)
        self.modes[mode] = self.modes.get(mode, 0) + 1
        shift = None
        self.n_override += bool(st.get("override"))
        # So với điểm robot thật sự nhận, kể cả khi điểm này không bị ghi đè: trạng thái đọc theo nhịp nên tin báo ghi đè ngay trước đó có thể đã bị tin
        # này đè mất, và lúc thôi hãm tầng giám sát cho vận tốc tăng lại dần. Tin từ chối (ok = False) không có điểm nào được gửi.
        if st.get("q_sent") is not None and (st.get("override") or st.get("ok", True)):
            dq = np.asarray(st["q_sent"], float) - q_k
            if np.max(np.abs(dq)) > 2e-6:                    # bridge làm tròn 1e-6
                shift = dq
        self.ack = k
        # Các điểm còn đang bay được tính trước khi biết độ lệch này; tầng giám sát cộng nó vào chúng (theo ack), nên trạng thái của chúng sẽ có sẵn
        # độ lệch đó. Không trừ ra thì bên gọi cộng dồn: với D điểm đang bay, sai số theo z^(D+1) − z^D + 1 = 0, phân kỳ từ D = 2 (mô phỏng 31/12: 150°).
        self.sent = {i: q if shift is None else q + shift for i, q in self.sent.items() if i > k}
        qd = st.get("qd_sent")
        self.qd_sent = np.asarray(qd, float) if shift is not None and qd is not None else None
        err = st["err"] if st.get("err") and not st.get("ok", True) else None
        return mode == "stop", err, shift

    def lead(self):
        """lead lần báo cuối + điểm gửi sau lần báo đó − số nhịp đã trôi qua."""
        now = time.perf_counter()
        if self.rep_seq is None:
            return self.lead0 + self.seq - self.seq0 - (now - self.t0) / self.dt
        try:
            after = self.seq - int(self.rep_seq)
        except (TypeError, ValueError):
            after = 0
        return self.rep_lead + after - (now - self.rep_t) / self.dt

    def to_make(self, lead):
        """Giữ bộ đệm ở ~LEAD_TARGET điểm. Bị khựng (GIL, WSL) thì lần thức sau tính bù một loạt ngay, nên bộ đệm
        không cạn trừ khi khựng lâu hơn LEAD_TARGET × dt."""
        if self.silent() > SILENT_HOLD_S:
            return 0                                         # im lâu: thôi gửi (hàng đợi ROS chỉ 50 tin), chờ bridge trả lời
        n = int(min(MAX_BURST, max(0, math.ceil(LEAD_TARGET - lead))))
        if self.seq == self.seq0 or self.silent() > KEEPALIVE_S:
            n = max(n, 1)                                    # điểm đầu / lâu không có trạng thái: vẫn gửi 1 điểm
        return n


def slower(qd, qd_sent):
    """Vận tốc của bộ điều khiển sau khi bị ghi đè. qd_sent là vận tốc của một điểm gửi từ vài nhịp trước: lấy khi nó chậm hơn (đang bị hãm), không lấy khi nó
    nhanh hơn hay ngược chiều, nếu không thì mỗi lần ghi đè xoá mất phần bộ điều khiển đã hãm hoặc đã đổi hướng được trong mấy nhịp đó."""
    qd, qs = np.asarray(qd, float), np.asarray(qd_sent, float)
    return np.where((qd * qs >= 0.0) & (np.abs(qs) < np.abs(qd)), qs, qd)


def tight_pairs(qs, dist_fn, d_safe, n_max=20):
    """dist_fn: như SceneGeom.distances. {tên cặp: biên riêng (m)} của các cặp gần nhau hơn d_safe ở đâu đó trên đường qs (xét ≤ n_max điểm, luôn có hai đầu)."""
    out = {}
    for i in np.unique(np.linspace(0, len(qs) - 1, min(n_max, len(qs))).round().astype(int)):
        for r in dist_fn(np.asarray(qs[i], float)):
            d, name = r[0], f"{r[1]}–{r[4]}"                 # như kin.Proximity.name
            if d < d_safe:
                out[name] = min(out.get(name, d_safe), max(d - 0.002, 0.0))
    return out


def stop_ramp_ms(speed_dps, obs, base_ms, gap=math.inf):
    """Thời gian dừng trên đường lúc chuyển giao (ms). base_ms cố định làm tay đang chạy 30 °/s bị hãm 300 °/s². Mọi vật đều chậm thì kéo dài để
    gia tốc hãm quanh STOP_ACC; có vật nhanh hoặc là người thì giữ base_ms: chậm thêm 0.2 s làm tăng số ca chạm ở 0.2-0.3 m/s (dyn_bench, slowho).
    gap (m): vật gần nhất đang cách robot bao xa. Vật chậm mà đã ở sát (đang đứng cạnh đường bỗng chuyển động) thì không còn giờ để hãm êm: lượt 3
    (31/12/2026), vật 0.1 m/s bắt đầu lao vào khi còn 0.45-1.3 s tới lúc chạm, xem test/loop_suite.py nhóm tinh_dong."""
    if gap < STOP_NEAR_M or any(float(np.linalg.norm(o.vel)) > STOP_SLOW_MPS or o.motion in ("entering", "human") for o in obs):
        return int(base_ms)
    return int(min(max(1000.0 * speed_dps / STOP_ACC, base_ms), STOP_MAX_MS))


def approaching(obs, t, T, poses):
    """Có vật cản động nào sắp tới sát không. poses, ngưỡng: xem OnlineExec.threat. T: world -> base."""
    Rb, tb = T[:3, :3], T[:3, 3]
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


class ClearWait:
    """Bị kẹt vì vật cản động: vẫn chạy QP giữ yên hoặc lùi, chờ vật cách xa đủ 0.5 s (hoặc quá CLEAR_WAIT_S) rồi mới
    trả về để lập lại đường trên cảnh sạch.
    Robot còn đang lùi thì chưa trả về: lệnh cắt ngang lúc đang chạy, rồi gần 1 s không ai canh. Trước 31/12/2026 chỉ xét vật trong 20 cm, nên
    vật lao nhanh còn ở xa 25-45 cm (đã phải né) bị coi là đã đi khỏi."""

    def __init__(self):
        self.t_block = self.t_free = None

    @property
    def active(self):
        return self.t_block is not None

    def start(self, t):
        self.t_block, self.t_free = t, None

    def over(self, t, near, busy=False):
        """near: còn vật ở gần hoặc đang tới. busy: robot đang né hoặc chưa đứng yên."""
        self.t_free = None if near or busy else (t if self.t_free is None else self.t_free)
        return (self.t_free is not None and t - self.t_free > 0.5) or (t - self.t_block > CLEAR_WAIT_S and not busy)


def control_loop(rt, qs, p, exclude, what, d_plan, timeout, start, q0, T, secondary, cam_prefix, rail=None, guard=False):
    """Vòng điều khiển trực tuyến (một đường). rt: môi trường chạy — now(), state(), reset_state(), publish(q, seq),
    store (ObstacleStore), mir (lock, geom, _sync_fingers), idle(giây), qlog, qt. Dùng chung cho chạy trong tiến
    trình (OnlineExec) và tiến trình riêng (online_worker). Trả về (code, reason, q_last, rec).
    guard: robot đang đứng chờ, không có đường nào để đi: chỉ né tại chỗ tới khi vật đi khỏi (ClearWait) rồi trả về."""
    mir = rt.mir
    Rb, tb = T[:3, :3], T[:3, 3]
    excl = tuple(exclude)
    # xuống gắp thì bỏ qua va chạm với chính vật gắp; né tự do thì vật đó là vật cản, nếu không tay né xuống cạnh nó và hất đổ
    excl_flee = tuple(e for e in excl if ":" in e or e.startswith(cam_prefix)) if rail is not None else excl

    def static_fn(q):
        # khối cam_obs_* của chính vật cản động: đã có bản chính xác hơn trong dyn_fn
        ign = (excl_flee if tr is not None and tr.fleeing else excl) + tuple(f"{cam_prefix}{o.oid}" for o in rt.store.snapshot()[0])
        with mir.lock:
            mir._sync_fingers()
            rows = mir.geom.distances(q, p.cbf.d_act if tr is None else tr.reach, True, ign)
        return [kin.Proximity(d, int(k), Rb @ pp + tb, Rb @ n, int(ko), Rb @ po + tb, body, other)
                for d, body, _l, k, other, ko, pp, po, n in rows]

    def dyn_fn(q, t):
        obs, _ = rt.store.snapshot()
        if not obs:
            return []
        with mir.lock:
            return dyn_proximities(mir.geom, q, obs, t, T, max_distance=p.d_act_dyn + 0.05, k_std=2.0,
                                   exclude=excl)

    def boxes_fn(times):
        """Vật cản động dự đoán, để chọn hướng né. Rỗng = không chọn: không có vật động, camera đã mất, hoặc là người (tầng giám sát bắt đứng yên)."""
        obs, _ = rt.store.snapshot()
        if rt.store.blind(rt.now()) or any(p.ssm.profile_for(o.motion).name == "human" for o in obs):
            return []
        return predicted_boxes([o for o in obs if o.oid not in excl], times, T)

    sys.setswitchinterval(0.001)          # luồng lập trước (Python) không giữ GIL lâu làm trễ nhịp 10 ms
    qd0 = None if start is None else np.asarray(start["qd"], float)
    lead0 = 0 if start is None else int(start.get("kept", 0))
    path = [q0] + [np.asarray(x, float) for x in qs]
    tr = None
    tr = OnlineTracker(path, p, static_fn, dyn_fn, secondary=secondary, q0=q0, qd0=qd0, boxes_fn=boxes_fn if p.use_escape else None,
                       rail=None if rail is None or len(rail[0]) < 2 else Rail(*rail))
    dt = p.dt
    link, wait = McuLink(dt, lead0), ClearWait()
    T_r0 = p.ssm.T_r                                         # cấu hình là mức sàn; luồng camera chậm hơn thì lấy số đo
    t_lim = (timeout or (tr.L / max(p.v_path, 1e-3) * 4 + 30.0))
    n_resync = n_late = n_blind = 0
    t_det, t_first = getattr(rt, "t_det", None), None
    lead_min = 99
    code, reason = MoveItErrorCodes.SUCCESS, ""
    if guard:
        code, reason = MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE, "né tại chỗ"
        wait.start(rt.now())
    qf = open(rt.qlog, "a", encoding="utf-8") if rt.qlog else None
    rt.reset_state()
    t_start, t_loop, stop, coming, t_blind = rt.now(), time.perf_counter(), False, False, None
    while not stop:
        t = rt.now()
        if t - t_start > t_lim:
            code, reason = MoveItErrorCodes.TIMED_OUT, "quá thời gian"
            break
        # 1. Bridge báo gì về các điểm đã gửi
        st = rt.state()
        hold, err, shift = link.on_state(st)
        if link.silent() > SILENT_FAIL_S:                    # bridge không trả lời: dừng (MCU tự đứng yên)
            code, reason = MoveItErrorCodes.CONTROL_FAILED, "mất /robot/servo_state từ bridge"
            break
        if shift is not None:                                # tầng giám sát đã ghi đè: đồng bộ lại
            tr.resync(tr.q + shift, tr.qd if link.qd_sent is None else slower(tr.qd, link.qd_sent))
            n_resync += 1
        if err is not None:
            code, reason = MoveItErrorCodes.CONTROL_FAILED, err
            break
        # 2. Camera: thời gian phản ứng đo được, mất luồng thì đứng yên
        p.ssm.T_r = max(T_r0, rt.store.reaction_s() or 0.0)
        # MoveIt im thì vật TĨNH mới không vào được bản sao cảnh (luồng camera ở đây chỉ giữ vật đang động): cũng là không thấy. Trước
        # 31/12/2026 vòng này dùng mãi cảnh cũ mà không biết
        blind = (p.hold_when_blind and rt.store.blind(t)) or mir.lost()
        n_blind += blind
        t_blind = (t if t_blind is None else t_blind) if blind else None
        if not guard and t_blind is not None and t - t_blind > BLIND_GIVE_S and float(np.max(np.abs(tr.qd))) < STILL_RAD_S:
            # đứng yên mà vẫn mù: trả về để bên gọi chờ có hạn và báo đúng lý do. Tới lượt 3 (31/12/2026) đứng ở đây tới hết giờ (90 s) rồi báo TIMED_OUT
            cam = p.hold_when_blind and rt.store.blind(t)
            if cam or not rt.store.snapshot()[0]:                # MoveIt im mà vật động còn đó thì ở lại né tiếp
                code, reason = MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE, "mất luồng camera" if cam else "MoveIt không trả lời cảnh"
                break
        # 3. Tính đủ số điểm để bộ đệm MCU đầy
        lead = link.lead()
        n_make = link.to_make(lead)
        for _ in range(n_make):
            # vật cản dự đoán tới lúc MCU thật sự phát điểm này (sau ~lead điểm), không phải lúc tính
            q_cmd, info = tr.step(t + max(lead, 0.0) * dt, hold=hold or blind or wait.active, calm=not (hold or blind))
            if not np.all(np.isfinite(q_cmd)):                # QP hỏng số: không gửi, MCU phát nốt bộ đệm rồi đứng yên
                code, reason, stop = MoveItErrorCodes.CONTROL_FAILED, "bộ điều khiển sinh ra số không hợp lệ", True
                break
            lead += 1
            seq = link.push(q_cmd)
            rt.publish(q_cmd, seq, link.ack)
            if t_first is None:
                t_first = time.time()
            if qf is not None:
                qf.write(f"{rt.qt + (seq - link.seq0) * dt:.4f}," + ",".join(f"{v:.6f}" for v in q_cmd) + "\n")
            if not wait.active:
                if tr.state == "done":
                    stop = True
                    break
                if tr.state == "blocked":
                    code = MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
                    reason = info.get("reason", "kẹt")
                    wait.start(t)
            if wait.active:
                if tr.k % 5 == 0:
                    coming = approaching(rt.store.snapshot()[0], t, T, [(h, q_cmd) for h in (0.0, 0.5, 1.0)])
                if wait.over(t, info.get("n_dyn", 0) > 0 or coming, tr.fleeing or float(np.max(np.abs(tr.qd))) > STILL_RAD_S):
                    stop = True
                    break
        if stop:
            break
        n_late += n_make > 1                                 # lần thức này phải tính bù
        if st is not None:
            lead_min = min(lead_min, st.get("lead", LEAD_TARGET))
        # 4. Ngủ tới nhịp sau
        t_loop += dt
        rem = t_loop - time.perf_counter()
        if rem > 0:
            rt.idle(rem)
        elif rem < -0.2:
            t_loop = time.perf_counter()
    if qf is not None:
        qf.close()
        rt.qt += (link.seq - link.seq0) * dt + 1.0               # giờ phát trên MCU, các đoạn nối tiếp nhau
    q_last = tr.q.copy()
    s = tr.stats
    under = (st or {}).get("under", 0) if st else 0
    rec = {"what": what, "underruns": under, "code": int(code), "reason": reason, "t": rt.now() - t_start, "steps": tr.k,
           "d_dyn_min_mm": None if s["d_dyn_min"] == math.inf else round(s["d_dyn_min"] * 1000, 1),
           "pair_dyn": s["pair_dyn"], "pair_static": s["pair_static"], "blind": n_blind, "T_r_ms": round(1000 * p.ssm.T_r),
           "d_static_min_mm": None if s["d_static_min"] == math.inf else round(s["d_static_min"] * 1000, 1),
           "slack_max": round(s["slack_max"], 5), "slack_static_max": round(s.get("slack_static_max", 0.0), 6), "ssm_active": s["n_ssm_active"], "dyn_active": s["n_dyn_active"],
           "n_escape": s.get("n_escape", 0), "escape": s.get("escape", ""), "n_rail": s.get("n_rail", 0),
           "t_wait": round(s["t_wait"], 2), "dev_max_deg": round(math.degrees(s["dev_max"]), 1),
           "t_step_ms_max": round(s["t_step_max"] * 1000, 2),
           "t_step_ms_mean": round(s["t_step_sum"] / max(tr.k, 1) * 1000, 2),
           "late": n_late, "lead_min": lead_min, "resync": n_resync, "override": link.n_override,
           "lead_mean": round(float(np.mean(link.lead_hist)), 2) if link.lead_hist else None, "modes": link.modes}
    rec["react_ms"] = None if t_det is None or t_first is None else round(1000 * (t_first - t_det))     # phát hiện -> điểm né đầu tiên
    rec["qt"] = rt.qt
    rec["rev"], rec["a_cmd_dps2"] = CONTROLLER_REV, [round(float(v), 1) for v in np.degrees(s["a_cmd"])]
    return code, reason, q_last, rec
