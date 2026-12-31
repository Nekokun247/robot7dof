"""Chạy một quỹ đạo và canh nó cho tới khi xong. Phần của MovePose, tách riêng ngày 25/12/2026.

    execute ─ _execute ┬─ _check_before_start   cảnh có đổi từ lúc lập đường không
                       ├─ _watch                vòng canh trong lúc chạy, mỗi 30-100 ms
                       │    ├─ _watch_vision    mất luồng camera        -> dừng, báo lập lại
                       │    ├─ _watch_moving    vật cản động tới gần    -> chạy chậm / _handoff_online
                       │    └─ _watch_scene     Planning Scene vừa đổi  -> phần đường còn lại hỏng thì dừng, báo lập lại
                       └─ wait_reached          góc đọc về tới đích và đứng yên

"Báo lập lại" = trả MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE: tầng trên lập đường mới từ chỗ robot đang đứng.
Phép tính thuần (robot ở đâu trên đường, đường còn an toàn không) nằm ở path_monitor.py, có kiểm thử riêng không cần ROS."""
from __future__ import annotations

import contextlib
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field

import numpy as np
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from nav_msgs.msg import Path
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot7dof_bridge import kin
from robot7dof_bridge.arm_const import ARM_JOINTS, REACH_QUIET_S, REACH_TIMEOUT_S, REACH_TOL
from robot7dof_bridge.online_cbf import Rail
from robot7dof_bridge.online_exec import ENGAGE_M, stop_ramp_ms
from robot7dof_bridge.path_monitor import PathProgress, monitor_base, path_invalid
from robot7dof_bridge.pick_safety import STOP_TAG, Stopped
from robot7dof_bridge.path_timing import run_law

REPLAN = MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
CLEAR_TOL = 1e-3          # m: sai số mesh / FCL khi so khoảng cách với biên
MOVED_M = 0.015           # m: vật cùng tên dời ít hơn mức này là nhiễu camera (khối cam_obs_* gửi lại khi lệch > 8 mm)
MONITOR_FAST_S = 0.03     # chu kỳ canh khi cảnh vừa đổi hoặc đang có vật cản động
MONITOR_IDLE_S = 0.1      # chu kỳ canh lúc yên
RECHECK_S = 1.5           # sau mỗi lần cảnh đổi, kiểm lại liên tục trong ngần này giây: các bản sao cảnh cập nhật lệch nhau vài chục ms
SIG_PERIOD_S = 0.2        # dự phòng: hỏi lại chữ ký cảnh, phòng khi mất tin trên topic và để biết move_group còn sống (0.5 tới 31/12/2026)
SIG_SILENT_S = 0.1        # như trên, khi topic im hẳn (robot đang chạy thì MoveIt phải phát góc khớp liên tục, im là hỏng)
WATCH_TIMEOUT_S = 1.0     # robot đang chạy mà MoveIt không trả lời cảnh quá ngần này: coi như không còn canh được, dừng (bình thường vài ms tới 50 ms)
PAUSE_ASK_S = 0.3         # mới trễ ngần này: đứng lại trên đường (TRAJ_SCALE 0, cần --online), có trả lời thì đi tiếp ngay. Đo trên robot ảo: trả lời
#                           trung vị 1-2 ms, chậm nhất 10 ms khi 4 việc nặng tranh 2 nhân CPU
MOVEIT_WAIT_S = 30.0      # MoveIt treo: đứng yên chờ nó sống lại lâu nhất ngần này rồi mới bỏ
BLIND_STOP_S = 0.5        # luồng camera báo hỏng liên tục ngần này giây (sau ngưỡng 0.5 s của chính nó) thì dừng robot
JUST_SEEN_MAX_S = 1.0     # chờ camera đo vận tốc của vật vừa hiện ra lâu nhất ngần này
AHEAD_S = (0.0, 0.3, 0.6, 1.0)     # các mốc dự đoán robot - vật cản động
# công cụ thử: ép chuyển giao một lần sau X giây của đoạn đầu tiên đủ dài (kiểm tra TRAJ_TRIM không cần vật cản)
HANDOFF_QUIET_S = 0.045   # s: J1..J6 không đổi qua hai lần /joint_states (20 ms) là đã đứng; chờ lâu hơn chỉ làm chậm lúc né
HANDOFF_FUT_S = 0.1       # s: chờ move_group báo xong quỹ đạo vừa bỏ, trước khi mở phiên trực tuyến (robot ảo: 6-19 ms; MoveIt treo thì đợi lâu hơn chỉ làm chậm lúc né)
SEND_GOAL_S = 5.0
FORCE_HANDOFF_S = float(os.environ.get("ROBOT7DOF_FORCE_HANDOFF_S", "0") or 0)
DEBUG = os.environ.get("MONITOR_DEBUG", "")


@dataclass
class _Watch:
    """Trạng thái của một lần canh."""
    what: str
    exclude: tuple
    path: PathProgress
    ts: np.ndarray                        # mốc thời gian lập sẵn của từng điểm (s)
    floors: dict                          # vật nào vốn đã sát đường hơn d_s lúc bắt đầu, và sát bao nhiêu (path_floors)
    d_plan: float | None
    dynamic: bool                         # chế độ lai: canh cả vật cản động
    rail: tuple | None = None             # (away, keep): đoạn thẳng quanh vật gắp, xem online_cbf.Rail
    t_check: float = field(default_factory=time.time)      # bắt đầu kiểm đường trước khi chạy: cảnh đổi từ lúc này thì phải kiểm lại
    t0: float = field(default_factory=time.time)
    t_prev: float = field(default_factory=time.time)
    t_change: float = -1e9                # lúc cảnh đổi gần nhất
    t_sig: float = 0.0                    # lúc hỏi chữ ký cảnh gần nhất
    sig_fut: object = None                # câu hỏi đang chờ trả lời
    sig: tuple | None = None
    t_blind: float | None = None          # luồng camera hỏng từ lúc nào
    scale: float = 1.0                    # hệ số tốc độ đã ra lệnh (TRAJ_SCALE)
    t_mute: float | None = None           # đang đứng trên đường vì MoveIt chưa trả lời, từ lúc nào
    handed: bool = False                  # đã dừng hoặc đã giao cho CBF-QP trực tuyến: lỗi từ đây là của phần đó, không phải của việc canh

    def advance(self, q):
        now = time.time()
        k = self.path.update(q, now - self.t_prev)
        self.t_prev = now
        return k


class MotionExec:
    """Mixin của MovePose: cần arm_q(), check_states(), mirror, wait() và các client / publisher tạo trong MovePose.__init__."""

    _warned_silent, paused, online, _guard_t = False, False, None, 0.0

    # ------------------------------------------------ cảnh
    def _on_scene(self, msg):
        if self._mirror is not None:
            self._mirror.on_scene_msg(msg)
        # chỉ quan tâm thay đổi vật cản (world); tin chỉ cập nhật trạng thái khớp có world rỗng
        if msg.world.collision_objects or not msg.is_diff:
            self.scene_evt_t = time.time()
            self.scene_evt.set()

    def _ask_sig(self):
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                     | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        return self.ps_cli.call_async(req)

    def scene_sig(self):
        """Chữ ký của các vật cản trong world (id + vị trí, hướng, kích thước làm tròn): đổi khi vật được thêm, dời, xoá."""
        return self._sig_of(self.wait(self._ask_sig(), timeout=5.0).scene)

    @staticmethod
    def _sig_of(sc):
        items = []
        for o in sc.world.collision_objects:
            p = o.pose
            items.append((o.id, round(p.position.x, 3), round(p.position.y, 3), round(p.position.z, 3),
                          round(p.orientation.z, 3), round(p.orientation.w, 3),
                          tuple(round(d, 3) for pr in o.primitives for d in pr.dimensions),
                          tuple((round(pp.position.x, 3), round(pp.position.y, 3), round(pp.position.z, 3))
                                for pp in o.primitive_poses)))
        return tuple(sorted(items))

    def path_risk(self, qs, exclude):
        """Kiểm cả đường qs trong MỘT lần gọi check_states (C++/FCL): có va chạm không và khoảng cách nhỏ nhất
        robot (gồm gripper, vật đang cầm) – vật cản. Trả về (d_min m hoặc None, có_va_chạm, cặp)."""
        qs = np.asarray(qs, float)
        if len(qs) == 0:
            return None, False, ""
        key = None
        if self.geom_mode == "inproc":
            # cùng đường, cùng cảnh -> dùng lại kết quả (đường vừa kiểm khi lập được kiểm lại lúc bắt đầu chạy)
            self.mirror.refresh()
            key = (hash(qs.tobytes()), qs.shape, tuple(exclude), self.mirror.geom.version)
            hit = self._risk_cache.get(key)
            if hit is not None:
                return hit
        r = self.check_states(list(qs), exclude, stop_at_first=False, compute_distance=True)
        coll = not all(r.valid)
        d = np.asarray(r.min_distance, float) if len(r.min_distance) else np.array([np.inf])
        k = int(np.argmin(d))
        d_min = None if not np.isfinite(d[k]) else float(max(d[k], 0.0))
        pair = r.contact[r.first_invalid] if coll and r.first_invalid >= 0 else (r.min_pair[k] if len(r.min_pair) else "")
        if key is not None:
            if len(self._risk_cache) > 16:
                self._risk_cache.clear()
            self._risk_cache[key] = (d_min, coll, pair)
        return d_min, coll, pair

    def _near_objects(self, qs, exclude):
        """[(khoảng cách m, vật cản, tên cặp)] các vật cản gần hơn d_s ở ≤ 30 tư thế dọc qs. Lấy mẫu đủ dày: so với xét mọi điểm lệch ≤ 0.2 mm."""
        qs = np.asarray(qs, float)
        qs = qs[np.unique(np.linspace(0, len(qs) - 1, min(len(qs), 30)).round().astype(int))]
        d_s = self.cbf_params.d_safe
        if self.geom_mode != "inproc":                           # dịch vụ C++ chỉ trả cặp gần nhất của mỗi tư thế
            r = self.check_states(list(qs), exclude, stop_at_first=False, compute_distance=True)
            return [(float(d), p.split(" ")[-1], p) for d, p in zip(r.min_distance, r.min_pair) if d < d_s]
        return [(r[0], r[4], f"{r[1]}–{r[4]}") for q in qs for r in self.mirror.distances(q, d_s, False, tuple(exclude))]

    def _centers(self):
        """{vật cản: tâm} trong bản sao cảnh, để biết một vật cùng tên có còn ở chỗ cũ không."""
        return self.mirror.geom.world_centers() if self.geom_mode == "inproc" else {}

    def path_floors(self, qs, exclude):
        """{vật cản: (tâm, khoảng cách)} của các vật vốn đã sát đường hơn d_s. Tầng canh chỉ đòi các vật ĐÓ không sát hơn mức này; vật mới, hoặc
        vật cũ đã bị dời quá MOVED_M, vẫn phải cách đủ d_s. Trước 31/12/2026 dùng một số nhỏ nhất chung cho mọi vật: đường có một chỗ sát 4 mm (đích trong góc
        chật) thì vật mới đặt cách đường 5 mm không làm robot dừng."""
        near, c, out = self._near_objects(qs, exclude), self._centers(), {}
        for d, name, _ in near:
            out[name] = (c.get(name), min(d, out.get(name, (None, d))[1]))
        return out

    def path_tight(self, qs, exclude, floors):
        """(khoảng cách, cặp) sát hơn biên nhiều nhất trên qs, hoặc None khi mọi vật còn đủ biên của mình."""
        near, c, worst = self._near_objects(qs, exclude), self._centers(), None
        for d, name, pair in near:
            f, need = floors.get(name), self.cbf_params.d_safe
            if f is not None and (f[0] is None or name not in c or np.linalg.norm(f[0] - c[name]) < MOVED_M):
                need = f[1]
            if d < need - CLEAR_TOL and (worst is None or d < worst[0]):
                worst = (max(d, 0.0), pair)
        return worst

    # ------------------------------------------------ lúc robot đứng yên
    _rail_last, _excl_last = None, ()                             # đoạn thẳng vừa chạy (đang ôm quanh vật thì chỉ được rút dọc nó); exclude của đoạn đó

    def guard_here(self, exclude=None):
        """Robot đang đứng yên (chờ vật rời đi, sắp lập hoặc đang lập đường) mà vật động sắp tới sát: né tại chỗ bằng CBF-QP trực tuyến tới khi vật đi
        khỏi. True khi đã né, tức là robot có thể đã ở chỗ khác. Trước 31/12/2026 chỉ né khi đang chạy: vật lao vào lúc robot chờ là chạm.
        Đang tạm dừng (HMI) thì không: người vận hành bảo đứng yên. Bridge không nhận điểm (sau STOP: ném Stopped) thì 1 s sau mới thử lại."""
        on = self.online
        if on is None or self.paused or time.time() < self._guard_t or not on.threat_here(self.arm_q()):
            return False
        q, rail = self.arm_q(), None
        if self._rail_last is not None:
            qs, away, keep = self._rail_last
            at = Rail(qs, away, keep).locate(q)
            rail = (qs, away, keep) if at is not None and at[2] < keep else None
        print("  >> vật cản động tới gần lúc robot đang đứng chờ: né tại chỗ" + (" (rút dọc đường thẳng)" if rail else ""))
        code = on.run([q], self._excl_last if exclude is None else tuple(exclude), "né tại chỗ", None, t_det=time.time(), rail=rail, guard=True)
        if code != REPLAN:
            self.robot_problem()
            self._guard_t = time.time() + 1.0
        return True

    def wait_moveit(self, budget=MOVEIT_WAIT_S):
        """Đứng yên chờ move_group trả lời lại, vẫn né vật động (luồng camera không đi qua MoveIt). Trả về số giây đã chờ; quá budget thì ném
        RuntimeError. STOP trong lúc chờ: ném Stopped."""
        t0 = t_ask = time.time()
        fut = self._ask_sig()
        while not fut.done():
            time.sleep(0.03)
            self.guard_here()
            now = time.time()
            if now - t0 > budget:
                raise RuntimeError(f"move_group không trả lời {budget:.0f} s")
            if now - t_ask > 2.0:                                   # nó chết rồi mở lại thì câu cũ không bao giờ có trả lời
                self.robot_problem()
                t_ask, fut = now, self._ask_sig()
        dt = time.time() - t0
        if dt > 1.0:
            print(f"  move_group trả lời lại sau {dt:.1f} s")
        if self._mirror is not None:
            self._mirror.invalidate()
        return dt

    # ------------------------------------------------ chạy
    def execute(self, goal, duration, monitor=None):
        """_execute + báo bắt đầu / kết thúc chuyển động cho đồng hồ chu trình (motion_cb), nếu có."""
        self._wait0 = self.wait_since
        self._pause_gate()
        self._show_path(goal.trajectory.joint_trajectory)
        code = self._execute_timed(goal, duration, monitor)
        if code == REPLAN and self.wait_since is None:
            self.wait_since = time.time()                        # vật cản mới chắn đường hoặc mất camera (wait_cam): từ đây robot đứng yên
        self._wait0 = None
        return code

    def _execute_timed(self, goal, duration, monitor):
        cb = self.motion_cb
        if cb is None:
            return self._unless_stopped(self._execute(goal, duration, monitor))
        cb.motion_begin(self.planned_s(goal.trajectory.joint_trajectory, duration))
        try:
            return self._unless_stopped(self._execute(goal, duration, monitor))
        finally:
            cb.motion_end()

    def _pause_gate(self):
        """Đang tạm dừng thì chờ ở đây. STOP trong lúc chờ: robot_problem ném Stopped như mọi chỗ khác. Đường đã lập trước khi chờ vẫn
        được kiểm lại với cảnh hiện tại ngay trước khi chạy (path_risk trong _execute)."""
        self.wait_since, self.wait_cam = None, False             # sắp chuyển động: hết đứng vì vật cản / camera
        if not self.paused:
            return
        print("  (tạm dừng theo lệnh từ màn hình vận hành)", flush=True)
        if self.motion_cb is not None:
            self.motion_cb.pause(True)
        try:
            while self.paused:
                self.robot_problem()
                time.sleep(0.2)
        finally:
            if self.motion_cb is not None:
                self.motion_cb.pause(False)
        print("  (chạy tiếp)", flush=True)

    def _show_path(self, jt, n_max=60):
        """Phát đường đầu công cụ (world, m) của quỹ đạo SẮP chạy. Chỉ để hiển thị: lỗi ở đây không được chặn robot."""
        try:
            if self.path_pub.get_subscription_count() == 0 or not jt.points:
                return
            if self._T_world is None:                            # wait_s = 0: chưa có TF thì bỏ qua lần này, robot không phải chờ
                self._T_world = np.linalg.inv(self.T_base("world", wait_s=0.0))
            idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
            m = Path()
            m.header.frame_id = "world"
            m.header.stamp = self.get_clock().now().to_msg()
            for k in np.unique(np.linspace(0, len(jt.points) - 1, min(n_max, len(jt.points))).round().astype(int)):
                p = (self._T_world @ kin.fk(np.array([jt.points[k].positions[i] for i in idx])))[:3, 3]
                ps = PoseStamped()
                ps.header.frame_id = "world"
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in p)
                ps.pose.orientation.w = 1.0
                m.poses.append(ps)
            self.path_pub.publish(m)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"không phát được quỹ đạo dự tính: {e}", throttle_duration_sec=10.0)

    def planned_s(self, jt, duration):
        """Thời lượng dự tính (s) của một quỹ đạo. Trực tuyến mọi đoạn: robot không chạy theo mốc thời gian của quỹ đạo mà theo
        tốc độ dọc đường v_path."""
        if self.online is None or self.online.auto:
            return float(duration)
        try:
            idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
            return self.online_s([[pt.positions[i] for i in idx] for pt in jt.points])
        except (ValueError, IndexError):
            return float(duration)

    def online_s(self, qs):
        qs = np.asarray(qs, float)
        L = float(np.sum(np.linalg.norm(np.diff(qs, axis=0), axis=1))) if len(qs) > 1 else 0.0
        return L / max(self.online.p.v_path, 1e-3) + 0.5 * self.online.p.ramp_stop_s

    def path_s(self, qs, speed):
        """Thời lượng dự tính của một đường khớp đã lập nhưng chưa chạy (exec_joint_path sẽ dùng đúng luật này)."""
        if qs is None or len(qs) < 2:
            return None
        return self.online_s(qs) if self.online is not None and not self.online.auto else float(run_law(qs, speed)[0][-1])

    def _execute(self, goal, duration, monitor=None):
        """Gửi ExecuteTrajectory, chờ kết quả, rồi chờ góc đọc về tới đích. Trả về mã lỗi MoveIt.
        monitor = {"qs", "ts", "exclude", "what", "d_plan"}: canh vật cản trong lúc chạy (xem đầu file)."""
        jt = goal.trajectory.joint_trajectory
        m = monitor or {}
        self._excl_last = tuple(m.get("exclude", ()))
        self._rail_last = None if m.get("rail") is None or len(m.get("qs", ())) < 2 else (np.asarray(m["qs"], float), *m["rail"])
        if monitor is not None and self.vision_gate is not None:
            self.vision_gate.require(monitor.get("what", ""))             # camera đang hỏng: chờ, quá hạn thì ném Fail
        if monitor is not None and self.scene_alive():                    # vừa né hoặc vừa chờ MoveIt: đường này xuất phát từ chỗ cũ, trên cảnh cũ
            self.wait_since = self._wait0
            return REPLAN
        if self.online is not None and jt.points and all(j in jt.joint_names for j in ARM_JOINTS):
            monitor, code = self._online_or_watch(jt, monitor or {})
            if code is not None:
                return code
        w = None
        if monitor is not None:
            w = self._check_before_start(monitor)
            if w is None:
                self.wait_since = self._wait0                    # chưa nhúc nhích: vẫn là lần chờ cũ
                return REPLAN
        if not self.exe.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("không thấy action execute_trajectory của move_group")
        gh = self._send_goal(goal)
        if not gh.accepted:
            raise RuntimeError("move_group từ chối quỹ đạo")
        fut = gh.get_result_async()
        if w is not None:
            code = self._watch(gh, fut, w, float(duration))
            if code is not None:
                return code
        try:
            res = self.wait(fut, timeout=float(duration) + 60.0)
        except (RuntimeError, TimeoutError):
            self.halt()
            raise
        code = self._explain_control_failed(res.result.error_code.val)
        if code == MoveItErrorCodes.SUCCESS and jt.points:
            end = dict(zip(jt.joint_names, jt.points[-1].positions))
            if all(j in end for j in ARM_JOINTS):
                self.wait_reached([end[j] for j in ARM_JOINTS])
        return code

    def _send_goal(self, goal):
        """Gửi quỹ đạo cho move_group. Không trả lời: ném TimeoutError; lệnh vẫn nằm trong hàng đợi của nó, nên khi nó sống lại và nhận lệnh cũ thì
        huỷ và dừng ngay (nếu không robot tự chạy một đường không ai canh)."""
        sent = self.exe.send_goal_async(goal)
        try:
            return self.wait(sent, timeout=SEND_GOAL_S)
        except (RuntimeError, TimeoutError):
            def late(f):
                with contextlib.suppress(Exception):
                    if f.result().accepted:
                        f.result().cancel_goal_async()
                        self.halt()
            sent.add_done_callback(lambda f: threading.Thread(target=late, args=(f,), daemon=True).start())      # halt() chờ dịch vụ, không chạy trong executor
            self.halt()                                       # không rõ quỹ đạo đã được nhận hay chưa: đừng để robot tự chạy
            raise

    def _online_or_watch(self, jt, monitor):
        """Chế độ trực tuyến (--online): (monitor, None) = chạy quỹ đạo nạp trước rồi canh vật cản động; (_, mã) = đã xử lý xong."""
        idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
        qs = np.array([[pt.positions[i] for i in idx] for pt in jt.points], float)
        ts = np.array([pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in jt.points])
        excl = monitor.get("exclude", ())
        d0, coll, pair = self.path_risk(qs, excl)
        rail, near = monitor.get("rail"), self.online.threat([(0.0, self.arm_q())])
        flee = coll and rail is not None and rail[0] > 0 and bool(self.online.tracked())    # đang ở đầu thấp mà vật động tới: rút lên ngay, đừng đứng lập lại đường
        if coll and not flee:
            print(f"  !! Planning Scene đã đổi sau khi lập đường: đường va chạm ({pair}) -> không chạy, lập lại")
            return monitor, REPLAN
        d_plan = min((d for d in (monitor.get("d_plan"), d0) if d is not None), default=None)
        if not self.online.auto or len(qs) < 2 or flee or near:
            return monitor, self.online.run(qs, excl, monitor.get("what", ""), d_plan, rail=None if rail is None else (qs, *rail),
                                            t_det=time.time() if flee or near else None)
        return dict(monitor, qs=qs, ts=ts, d_plan=d_plan, dynamic=True), None

    # ------------------------------------------------ canh trong lúc chạy
    def _check_before_start(self, monitor):
        """Vật cản có thể xuất hiện SAU khi lập đường nhưng TRƯỚC khi chạy. Trả về _Watch, hoặc None khi đường đã hỏng."""
        t_check, qs, excl, d_s = time.time(), np.asarray(monitor["qs"], float), monitor.get("exclude", ()), self.cbf_params.d_safe
        what, d_plan, sig = monitor.get("what", ""), monitor.get("d_plan"), self.scene_sig()
        d0, coll, pair = self.path_risk(qs, excl)
        old = monitor.get("floors")                              # khoảng cách từng vật lúc lập; không có thì chỉ biết số nhỏ nhất d_plan
        near = None if coll or old is None else self.path_tight(qs, excl, old)
        if near is not None:
            d0, pair = near
        if coll or near is not None or (old is None and d_plan is not None and path_invalid(False, d0, monitor_base(d_s, d_plan, None))):
            self.monitor_events.append(dict(what=what, t_detect_s=0.0, t_check_ms=0.0, collision_ahead=coll, pair=pair, d_stop_mm=None,
                                            d_ahead_mm=None if d0 is None else d0 * 1000, pair_stop="", progress=0.0))
            print("  !! Planning Scene đã đổi sau khi lập đường: đường "
                  + ("va chạm" if coll else f"chỉ cách vật cản {d0 * 1000:.0f} mm") + f" ({pair}) -> không chạy, lập lại")
            return None
        floors = {} if d0 is None or d0 >= d_s else self.path_floors(qs, excl)
        return _Watch(what, excl, PathProgress(qs), np.asarray(monitor["ts"], float), floors, d_plan,
                      bool(monitor.get("dynamic")), monitor.get("rail"), sig=sig, t_check=t_check)

    def _watch(self, gh, fut, w, duration):
        """Vòng canh. None: quỹ đạo tự chạy xong; khác None: đã dừng hoặc đã chuyển sang trực tuyến, trả luôn mã này."""
        w.t0 = w.t_prev = time.time()
        print(f"  (chạy {w.what} có giám sát: {time.strftime('%H:%M:%S')}.{int(w.t0 * 1000) % 1000:03d}, dài {duration:.1f} s)")
        self.scene_evt.clear()
        if self.scene_evt_t >= w.t_check:                           # cảnh đổi trong lúc kiểm và gửi quỹ đạo: kiểm lại ngay
            w.t_change = self.scene_evt_t
        old, m = None, self._mirror
        if m is not None:
            old, m.timeout = m.timeout, PAUSE_ASK_S
        try:
            while not fut.done() and time.time() < w.t0 + duration + 60.0:
                w.advance(self.arm_q())
                code = self._watch_vision(gh, fut, w)
                if code is None and w.dynamic:
                    code = self._watch_moving(gh, fut, w)
                if code is None:
                    try:
                        code = self._watch_scene(gh, fut, w)
                    except TimeoutError:
                        if w.handed:                                # lỗi của phần né / phần dừng, quỹ đạo này đã bỏ: không phải MoveIt trả lời trễ
                            raise
                        self._pause_mute(w)
                    else:
                        self._resume_mute(w)
                if code is not None:
                    return code
        except Stopped:
            raise
        except (RuntimeError, TimeoutError) as e:
            if w.handed:
                self.halt()
                raise
            # Quỹ đạo nằm trong MCU: chương trình này lỗi thì robot VẪN chạy tiếp, chỉ là không còn ai canh. Trước 31/12/2026 lỗi này đi thẳng
            # ra ngoài, pick_place in "lỗi" rồi thoát mà robot vẫn chạy hết đường.
            print(f"  !! không canh được vật cản nữa ({e}) ở {100 * w.path.fraction:.0f} % đường -> DỪNG, lập lại")
            self._stop_and_wait(gh, fut)
            self.wait_moveit()                                      # lập lại ngay thì cũng chỉ gặp đúng lỗi đó
            return REPLAN
        except BaseException:                                       # lỗi lập trình, Ctrl+C: dừng robot trước rồi mới báo
            self.halt()
            raise
        finally:
            if m is not None:
                m.timeout = old
        return None

    def _pause_mute(self, w):
        """MoveIt trả lời trễ: đứng lại trên đường thay vì đi mù tới hết WATCH_TIMEOUT_S. Quá hạn đó: ném TimeoutError, bỏ quỹ đạo."""
        now = time.time()
        if w.t_mute is None:
            w.t_mute = now - PAUSE_ASK_S
            if self.online is not None and self.online.use_scale:
                w.scale = 0.0
                self._traj_scale(0, self._stop_ms(w))
        if now - w.t_mute > WATCH_TIMEOUT_S:
            raise TimeoutError(f"move_group không trả lời cảnh quá {WATCH_TIMEOUT_S:.0f} s")

    def _resume_mute(self, w):
        """Đã trả lời (không còn câu hỏi nào đang chờ) thì đi tiếp."""
        if w.t_mute is None or w.sig_fut is not None or (self._mirror is not None and self._mirror.t_ask is not None):
            return
        w.t_mute = None
        if self.online is not None and self.online.use_scale and not w.dynamic:       # có canh vật động: _watch_moving đặt lại theo khoảng cách ngay sau đây
            w.scale = 1.0
            self._traj_scale(1.0)

    def _watch_vision(self, gh, fut, w):
        """Mất camera: không còn thấy vật cản MỚI, robot không được đi tiếp trên đường cũ."""
        ok, why = (True, "") if self.vision_gate is None else self.vision_gate.state()
        if ok:
            w.t_blind = None
            return None
        w.t_blind = w.t_blind or time.time()
        if time.time() - w.t_blind < BLIND_STOP_S:
            return None
        print(f"  !! mất luồng camera ({why}) ở {100 * w.path.fraction:.0f} % đường -> DỪNG, chờ camera rồi lập lại")
        self._stop_and_wait(gh, fut)
        self.wait_cam = True
        return REPLAN

    def _watch_moving(self, gh, fut, w):
        """Chế độ lai: vật cản động sắp tới gần thì chuyển sang CBF-QP trực tuyến, còn xa thì chỉ chạy chậm lại."""
        q, t_path = self.arm_q(), w.ts[w.path.k]
        ahead = [(h, q if h == 0.0 else np.array([np.interp(t_path + h * w.scale, w.ts, w.path.qs[:, j]) for j in range(7)]))
                 for h in AHEAD_S]
        forced = FORCE_HANDOFF_S and self.online.n_handoff == 0 and time.time() - w.t0 > FORCE_HANDOFF_S
        if self.online.threat(ahead) or forced:
            if self.online.use_scale:                       # dừng TRÊN đường ngay (1 khung UART), rồi mới chuyển giao
                self._traj_scale(0, self._stop_ms(w))
            return self._handoff_online(gh, fut, w)
        if self.online.use_scale and w.t_mute is None:
            tgt = self.online.slow_scale(self.online.clearance(ahead))
            if abs(tgt - w.scale) >= 0.05 or (tgt == 1.0 and w.scale < 1.0):
                w.scale = tgt
                self._traj_scale(tgt)
        return None

    def _watch_scene(self, gh, fut, w):
        """Chờ tin cảnh đổi (hoặc hết chu kỳ); vừa đổi thì kiểm phần đường còn lại."""
        self._detect_change(w)
        if time.time() - w.t_change > RECHECK_S:
            return None
        t_check = time.time()
        k = w.advance(self.arm_q())
        rem = w.path.remaining(self.arm_q())
        c = self.check_states(list(rem), w.exclude, stop_at_first=True, compute_distance=False)       # va chạm trước: nhanh, dừng ở điểm đầu tiên
        coll = c.first_invalid >= 0
        d_rem, pair = (0.0, c.contact[c.first_invalid]) if coll else self.path_tight(rem, w.exclude, w.floors) or (None, "")
        if DEBUG:
            print(f"  [giám sát] cảnh đổi ở {t_check - w.t0:.2f} s, còn {len(rem)} điểm (từ {k}), va chạm={coll}, "
                  f"sát hơn biên={None if d_rem is None else round(d_rem * 1000, 1)} mm {pair}, kiểm mất {1000 * (time.time() - t_check):.0f} ms")
        if not coll and d_rem is None:
            return None
        if w.dynamic and self._moving_or_wait(w):
            # cảnh đổi vì vật cản ĐỘNG: né trực tuyến thay vì dừng rồi lập lại (đường lập trên ảnh chụp của vật đang chạy sẽ sai ngay)
            return self._handoff_online(gh, fut, w)
        self._stop_for_change(gh, fut, w, d_rem, coll, pair)
        return REPLAN

    def _stop_ms(self, w):
        """Thời gian dừng trên đường, theo tốc độ khớp đang chạy và vật cản đang thấy."""
        k = min(max(w.path.k, 1), len(w.ts) - 1)
        v = np.abs(w.path.qs[k] - w.path.qs[k - 1]) / max(w.ts[k] - w.ts[k - 1], 1e-3)
        c = self.online.clearance([(0.0, self.arm_q())])
        return stop_ramp_ms(math.degrees(float(np.max(v))) * w.scale, self.online.store.snapshot()[0], self.online.scale_stop_ms,
                            math.inf if c is None else c + ENGAGE_M)

    def _moving_or_wait(self, w):
        """Vật chắn đường có đang chuyển động không. Vật vừa hiện ra thì khung đầu chưa có vận tốc: dừng trên đường rồi chờ camera đo, vì coi nhầm
        là vật đứng yên thì robot đứng lập lại đường cả chục giây, không né (vật lao vào khuỷu tay, robot ảo, 27/12/2026)."""
        if self.online.has_moving():
            return True
        if not (self.online.use_scale and self.online.just_seen()):
            return False
        self._traj_scale(0, self._stop_ms(w))
        # có hạn: camera đếm lại số hiệu vật liên tục thì "vừa hiện ra" không bao giờ hết. Hết hạn: coi là vật đứng yên, dừng và lập lại đường
        end = time.time() + JUST_SEEN_MAX_S
        while self.online.just_seen() and not self.online.has_moving() and time.time() < end:
            time.sleep(0.01)
        return self.online.has_moving()

    def _detect_change(self, w):
        """Hai nguồn: tin trên /monitored_planning_scene (trễ vài ms), và dự phòng là hỏi chữ ký cảnh mỗi SIG_PERIOD_S."""
        fast = w.dynamic or time.time() - w.t_change < RECHECK_S
        if self.scene_evt.wait(timeout=MONITOR_FAST_S if fast else MONITOR_IDLE_S):
            self.scene_evt.clear()
            w.t_change, w.sig = self.scene_evt_t, None              # chữ ký cũ không còn đúng
            return
        silent = self._mirror is not None and self._mirror.silent() and time.time() - w.t0 > self._mirror.SILENT_S
        if silent and not self._warned_silent and self._mirror.silent(1.5) and time.time() - w.t0 > 1.5:
            self._warned_silent = True
            print("  !! MoveIt không còn phát tin cảnh đổi (/monitored_planning_scene): tự hỏi lại cảnh 10 lần/giây. Nên khởi động lại robot.launch.py")
        # Hỏi không chờ: đứng chờ ở đây (trước 31/12/2026: tới 5 s) thì camera và vật cản động cũng không ai canh.
        if w.sig_fut is not None:
            if not w.sig_fut.done():
                if time.time() - w.t_sig > PAUSE_ASK_S:
                    raise TimeoutError
                return
            fut, w.sig_fut = w.sig_fut, None
            sig = self._sig_of(fut.result().scene)
            if w.sig is not None and sig != w.sig:
                w.t_change = time.time()
                if self._mirror is not None:
                    self._mirror.invalidate()                   # không có tin nào tới: bản sao để kiểm va chạm vẫn là cảnh cũ
            w.sig = sig
        elif time.time() - w.t_sig >= (SIG_SILENT_S if silent else SIG_PERIOD_S):
            w.t_sig, w.sig_fut = time.time(), self._ask_sig()

    def _stop_and_wait(self, gh, fut):
        self.halt()
        t_stop = time.time()
        gh.cancel_goal_async()
        self.wait_reached(None, timeout=10.0, quiet=HANDOFF_QUIET_S, poll=0.01)
        # chờ move_group kết thúc lệnh cũ và robot lắng hẳn, vẫn né vật động từ lúc vừa đứng lại (tới lượt 3 chờ lắng 0.3 s trước rồi mới canh). MoveIt đang treo
        # thì chờ hết hạn: trước 31/12/2026 chờ mù 10 s, vật lao vào lúc đó là chạm (robot ảo, test/exp_standing.sh)
        t_still = time.time()
        while (not fut.done() or time.time() - t_still < REACH_QUIET_S) and time.time() - t_stop < 10.0:
            time.sleep(0.02)
            self.guard_here()
        return t_stop

    def _stop_for_change(self, gh, fut, w, d_rem, coll, pair):
        """Vật cản mới chắn phần đường còn lại: dừng, ghi lại sự kiện."""
        progress, w.handed = w.path.fraction, True
        t_stop = self._stop_and_wait(gh, fut)
        try:
            d_stop, _, pair_stop = self.path_risk(self.arm_q()[None], w.exclude)
        except (RuntimeError, TimeoutError):                       # robot đã dừng; số này chỉ để ghi lại
            d_stop, pair_stop = None, ""
        ev = dict(what=w.what, t_detect_s=w.t_change - w.t0, t_check_ms=(t_stop - w.t_change) * 1000, collision_ahead=coll,
                  d_ahead_mm=None if d_rem is None else d_rem * 1000, pair=pair,
                  d_stop_mm=None if d_stop is None else d_stop * 1000, pair_stop=pair_stop, progress=progress)
        self.monitor_events.append(ev)
        print(f"  !! Planning Scene đổi ở giây {ev['t_detect_s']:.1f} của đoạn: phần đường còn lại "
              + ("va chạm" if coll else f"chỉ cách vật cản {ev['d_ahead_mm']:.0f} mm") + f" ({pair}) -> DỪNG "
              f"{ev['t_check_ms']:.0f} ms sau khi cảnh đổi ở {100 * progress:.0f} % đường, đang cách vật cản "
              + (f"{ev['d_stop_mm']:.0f} mm" if ev["d_stop_mm"] is not None else "> 60 mm"))

    def _traj_scale(self, r, ramp_ms=None):
        d = {"permille": int(round(1000 * min(max(r, 0.0), 1.0)))}
        if ramp_ms is not None:
            d["ramp_ms"] = int(ramp_ms)
        self.scale_pub.publish(String(data=json.dumps(d)))

    def _handoff_online(self, gh, fut, w):
        """Bỏ quỹ đạo nạp trước, chạy nốt phần còn lại bằng CBF-QP trực tuyến.
        Firmware ≥ v0.22 (/robot/handoff, TRAJ_TRIM): MCU chỉ giữ ~0.1 s quỹ đạo phía trước. seamless: CBF-QP nối tiếp từ điểm cuối đó với
        vận tốc đang có, robot không dừng; ngược lại robot dừng êm dọc đường. Firmware cũ: dừng ngay bằng /robot/halt."""
        t_det, w.handed = time.time(), True
        self.online.prepare()
        start, how = None, "dừng"
        info = self._request_handoff()
        if info is None:
            if self.halt():
                gh.cancel_goal_async()
        elif info["seamless"]:
            dts = info["dt_ms"] / 1000.0
            ql, qp = np.radians(info["q_last"]), np.radians(info["q_prev"])
            rate = float(info.get("rate", 1000)) / 1000.0              # đang bị TRAJ_SCALE làm chậm
            start = dict(q=ql, qd=(ql - qp) / dts * rate, dt=dts, kept=info["kept"])
            how = f"nối tiếp (MCU giữ {info['kept']} điểm)"
        else:
            how = f"dừng êm dọc đường sau {info['kept']} điểm"
        with contextlib.suppress(RuntimeError, TimeoutError):           # bình thường xong sau vài ms; MoveIt treo thì không chờ, bridge đã kết thúc quỹ đạo
            self.wait(fut, timeout=HANDOFF_FUT_S)
        if start is None:
            self.wait_reached(None, timeout=3.0, quiet=HANDOFF_QUIET_S, poll=0.01)
        w.advance(self.arm_q() if start is None else start["q"])
        self.online.n_handoff += 1
        print(f"  >> vật cản động tới gần ở giây {t_det - w.t0:.1f} của đoạn ({100 * w.path.fraction:.0f} % đường): "
              f"{how} sau {1000 * (time.time() - t_det):.0f} ms, chạy nốt bằng CBF-QP trực tuyến")
        rest = w.path.qs[w.path.k + 1:]
        return self.online.run(rest if len(rest) else w.path.qs[-1:], w.exclude, w.what, w.d_plan, start=start, t_det=t_det,
                               rail=None if w.rail is None else (w.path.qs, *w.rail))

    def _request_handoff(self):
        """Trả lời của /robot/handoff (dict), hoặc None khi không có dịch vụ / bị từ chối."""
        if not self.handoff_cli.wait_for_service(timeout_sec=0.2):
            return None
        try:
            r = self.wait(self.handoff_cli.call_async(Trigger.Request()), timeout=3.0)
        except (RuntimeError, TimeoutError):
            return None
        if not r.success:
            self.get_logger().warn(f"/robot/handoff: {r.message} -> dừng ngay")
            return None
        return json.loads(r.message)

    # ------------------------------------------------ dừng, chờ, trạng thái robot
    def _unless_stopped(self, code):
        """Chuyển động không thành công vì người dùng STOP: ném Stopped để không nhánh nào thử lại."""
        if code != MoveItErrorCodes.SUCCESS:
            self.robot_problem()
        return code

    def halt(self) -> bool:
        """Phần mềm tự dừng robot (vật cản mới), sẽ lập lại đường rồi đi tiếp."""
        for cli in (self.halt_cli, self.stop_cli):
            if cli.wait_for_service(timeout_sec=0.5):
                try:
                    self.wait(cli.call_async(Trigger.Request()), timeout=2.0)
                    return True
                except (RuntimeError, TimeoutError):                # /robot/halt không trả lời: thử tiếp /robot/stop
                    continue
        return False

    def resume(self):
        """Người dùng vừa chạy một chương trình mới: bỏ trạng thái giữ sau STOP. Không có dịch vụ (Gazebo, bridge cũ): bỏ qua."""
        if self.resume_cli.wait_for_service(timeout_sec=0.5):
            r = self.wait(self.resume_cli.call_async(Trigger.Request()), timeout=2.0)
            if r.message.startswith("đã bỏ giữ"):
                print("  (robot đang được giữ sau lệnh STOP trước: chương trình mới này cho chạy lại)")

    def robot_problem(self, wait_s: float = 0.5):
        """Hỏi bridge: robot chạy được quỹ đạo không. None = được, hoặc không có dịch vụ (mock, Gazebo, bridge cũ).
        Robot đang bị giữ sau STOP: ném Stopped."""
        if not self.ready_cli.wait_for_service(timeout_sec=wait_s):
            return None
        try:
            r = self.wait(self.ready_cli.call_async(Trigger.Request()), timeout=3.0)
        except (RuntimeError, TimeoutError):
            return None
        if not r.success and r.message.startswith(STOP_TAG):
            raise Stopped(r.message)
        return None if r.success else r.message

    def _explain_control_failed(self, code):
        """MoveIt chỉ trả CONTROL_FAILED khi bridge từ chối; lý do thật trước đây chỉ có trong cửa sổ của bridge."""
        if code == MoveItErrorCodes.CONTROL_FAILED:
            why = self.robot_problem()
            if why:
                print(f"  !! {why}")
        return code

    @contextlib.contextmanager
    def no_settle(self):
        """Đoạn chuyển động ngay sau đó là đoạn chuyển động khác (không gắp / nhả): chỉ cần tới đích trong dung sai,
        không chờ đứng yên REACH_QUIET_S (J7 lắng) — bớt ~0.2 s mỗi chỗ nối (rà soát 17/12)."""
        old, self._quiet_override = self._quiet_override, 0.0
        try:
            yield
        finally:
            self._quiet_override = old

    def wait_reached(self, q_goal, tol=REACH_TOL, timeout=REACH_TIMEOUT_S, quiet=None, still_deg=0.1, poll=0.05):
        """Chờ /joint_states báo robot đã ở q_goal (sai lệch <= tol từng khớp) VÀ đứng yên `quiet` giây
        (J7 còn tự hiệu chỉnh vài lần sau khi tới nơi; MoveIt chỉ cho điểm đầu lệch 0.01 rad).
        Trả về sai lệch lớn nhất (rad)."""
        if quiet is None:
            quiet = REACH_QUIET_S if self._quiet_override is None else self._quiet_override
        # None: chỉ chờ đứng yên, xét J1..J6. J7 là servo, số đọc nhiễu ±0.7° (hơn still_deg) dù khớp đứng yên: tính cả J7 thì chờ thừa
        # 0.3 s mỗi lần dừng, đúng lúc vật cản động đang lao tới (đo 26/12/2026)
        nj = 6 if q_goal is None else 7
        q_goal = None if q_goal is None else np.asarray(q_goal, float)
        t_end = time.time() + timeout
        q_prev, t_still = self.arm_q(), time.time()
        while True:
            q = self.arm_q()
            if np.max(np.abs(q - q_prev)[:nj]) > math.radians(still_deg):
                t_still = time.time()
            q_prev = q
            err = np.zeros(7) if q_goal is None else np.abs(q - q_goal)
            if np.all(err <= tol) and time.time() - t_still >= quiet:
                return float(err.max())
            if time.time() > t_end:
                j = int(np.argmax(err))
                self.get_logger().warn(f"sau {timeout:.0f} s robot chưa đứng yên" if q_goal is None else
                                       f"sau {timeout:.0f} s góc đọc về vẫn lệch đích {np.degrees(err[j]):.2f}° "
                                       f"(J{j + 1})")
                return float(err.max())
            time.sleep(poll)
