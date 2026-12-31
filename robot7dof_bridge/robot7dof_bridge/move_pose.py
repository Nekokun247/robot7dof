#!/usr/bin/env python3
"""
move_pose - điều khiển tool_link theo tọa độ Descartes (động học nghịch) qua MoveIt2.

Đơn vị trên dòng lệnh: mm và độ. Góc theo quy ước RPY của URDF: R = Rz(yaw) * Ry(pitch) * Rx(roll),
quay quanh các trục CỐ ĐỊNH của hệ tham chiếu (--frame).

  ros2 run robot7dof_bridge move_pose where
        In tư thế tool_link hiện tại trong cả hai hệ world và base_link.

  ros2 run robot7dof_bridge move_pose go --frame base_link 300 0 200
        Đi tới điểm (300, 0, 200) mm trong hệ base_link, GIỮ NGUYÊN hướng hiện tại của tool.

  ros2 run robot7dof_bridge move_pose go --frame world 300 0 200 180 0 0
        Đi tới vị trí + hướng (roll, pitch, yaw) trong hệ world.

  ros2 run robot7dof_bridge move_pose go --frame base_link --rel 0 0 -50
        Dịch tool 50 mm theo -z của base_link (tương đối so với vị trí hiện tại).

  Tuỳ chọn: --cartesian  đi THẲNG trong không gian Descartes (compute_cartesian_path)
            --plan-only  chỉ lập kế hoạch, không chạy
            --speed 0.2  Velocity/Accel Scaling (0..1)

Cách làm (không phải --cartesian):
  1. /compute_ik: giải IK cho tool_link (có kiểm tra va chạm), hạt giống = tư thế hiện tại
     -> chọn nghiệm gần tư thế hiện tại nhất trong nhiều lần thử (robot 7 bậc có vô số nghiệm).
  2. move_action: lập kế hoạch (OMPL, tránh va chạm) tới bộ góc khớp đó rồi chạy.
"""
from __future__ import annotations

import argparse
import contextlib
import copy
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PlanningScene, RobotState
from moveit_msgs.srv import (
    GetCartesianPath,
    GetMotionPlan,
    GetPlanningScene,
    GetPositionIK,
)
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from robot7dof_scene_tools.srv import CheckStates, ComputeDistances
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from robot7dof_bridge import cbf_qp, geom, kin
from robot7dof_bridge.arm_const import ARM_JOINTS, GROUP, TIP
from robot7dof_bridge.far_move import FarMove
from robot7dof_bridge.motion_exec import MotionExec
from robot7dof_bridge.path_timing import drop_close, run_law
from robot7dof_bridge.pick_const import FINGER, FINGER_MIMIC, FINGER_V
from robot7dof_bridge.pick_safety import STOP_EXIT, Stopped

FRAMES = ("world", "base_link")
GRIP_CHECK_N = 6            # số vị trí ngón kẹp được kiểm va chạm dọc hành trình (gồm chỗ đang đứng)
GRIP_MIN_S = 0.6            # s: thời gian ngắn nhất của một lần đóng / mở
ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if isinstance(v, int) and k.isupper()}


# ---------------------------------------------------------------- quay
def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def mat_to_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(R[2, 0]) < 1 - 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:                                       # pitch = ±90°: gộp roll vào yaw
        r = 0.0
        y = math.atan2(-R[0, 1], R[1, 1])
    return r, p, y


def quat_to_mat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0]
    q[i] = s / 4
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return (q[0], q[1], q[2], (R[k, j] - R[j, k]) / s)


def fmt(p, R):
    r, pi, y = (math.degrees(a) for a in mat_to_rpy(R))
    return (f"x={p[0] * 1000:8.1f}  y={p[1] * 1000:8.1f}  z={p[2] * 1000:8.1f} mm   "
            f"roll={r:7.2f}  pitch={pi:7.2f}  yaw={y:7.2f} °")


# ---------------------------------------------------------------- node
def make_executor():
    """Executor cho luồng nền. Mọi lời gọi dịch vụ / action ở luồng chính chỉ CHỜ (threading.Event), không callback nào
    chặn, nên một luồng là đủ. MultiThreadedExecutor(4) của rclpy (Python) dựng lại wait set mỗi lần đánh thức và
    tranh GIL với luồng chính đang tính CBF-QP / IK: đo trên A01, chiếm phần lớn CPU (09/12/2026).
    ROBOT7DOF_EXECUTOR = single (mặc định) | events (rclpy.experimental.EventsExecutor, nhanh hơn nữa) | multi."""
    kind = os.environ.get("ROBOT7DOF_EXECUTOR", "single")
    if kind == "events":
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except ImportError:
            pass
    if kind == "multi":
        from rclpy.executors import MultiThreadedExecutor
        return MultiThreadedExecutor(num_threads=4)
    return SingleThreadedExecutor()


class MovePose(FarMove, MotionExec, Node):
    def __init__(self, name="move_pose", obey_pause=True):
        super().__init__(name)
        self.rec = None
        self._tl = threading.local()           # trạng thái giả định theo luồng (assume)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.js = None
        self.create_subscription(JointState, "joint_states", self._js, 10)
        # giám sát vật cản bán tĩnh theo SỰ KIỆN: move_group phát mỗi thay đổi cảnh lên topic này (scene_tools cũng
        # nghe chính topic này), nên biết cảnh đổi ngay khi tin tới thay vì chờ chu kỳ hỏi dịch vụ 10 Hz
        self.scene_evt = threading.Event()
        self.scene_evt_t = 0.0
        self.create_subscription(PlanningScene, "/monitored_planning_scene", self._on_scene, 10)
        self.ik = self.create_client(GetPositionIK, "compute_ik")
        self.cart = self.create_client(GetCartesianPath, "compute_cartesian_path")
        self.plan_cli = self.create_client(GetMotionPlan, "plan_kinematic_path")
        self.ps_cli = self.create_client(GetPlanningScene, "get_planning_scene")
        self.handoff_cli = self.create_client(Trigger, "/robot/handoff")   # chế độ lai (firmware ≥ v0.22)
        self.scale_pub = self.create_publisher(String, "/robot/traj_scale", 10)   # v0.23: chậm lại / dừng trên đường
        self.halt_cli = self.create_client(Trigger, "/robot/halt")   # dừng ngay, KHÔNG giữ (rồi lập lại đường và đi tiếp)
        self.resume_cli = self.create_client(Trigger, "/robot/resume")
        self.stop_cli = self.create_client(Trigger, "/robot/stop")   # bridge cũ chưa có /robot/halt. Dừng ngay qua bridge (huỷ goal của MoveIt
                                                                      # ExecuteTrajectory không dừng được robot)
        self.ready_cli = self.create_client(Trigger, "/robot/ready")  # v0.29: vì sao robot không nhận quỹ đạo
        self.monitor_events = []        # các lần giám sát phát hiện vật cản mới chắn đường và dừng robot
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.exe = ActionClient(self, ExecuteTrajectory, "execute_trajectory")
        self.grip_cli = ActionClient(self, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory")
        # robot7dof_scene_tools (C++): FCL của MoveIt trên mesh thật của Planning Scene
        self.dist_cli = self.create_client(ComputeDistances, "/scene_tools/compute_distances")
        self.chk_cli = self.create_client(CheckStates, "/scene_tools/check_states")
        # khoảng cách / va chạm: "inproc" = tính ngay trong tiến trình (geom.py, coal) — mặc định;
        # "service" = gọi dịch vụ scene_tools như trước (đặt biến môi trường ROBOT7DOF_GEOM=service)
        self.geom_mode = os.environ.get("ROBOT7DOF_GEOM", "inproc")
        if self.geom_mode == "inproc" and not geom.HAVE_COAL:
            print("  (chưa cài thư viện coal: pip install coal -> dùng dịch vụ scene_tools, chậm hơn)")
            self.geom_mode = "service"
        self._mirror = None
        self._risk_cache = {}
        self._prepared = None                  # đoạn đi xa lập trước (prepare_joints_cbf)
        # làm mượt đường đi xa sau CBF-QP (smooth.py); ROBOT7DOF_SMOOTH=0 hoặc pick_place --no-smooth để tắt
        self.smooth_far = os.environ.get("ROBOT7DOF_SMOOTH", "1") != "0"
        # bộ lập kế hoạch OMPL cho đoạn đi xa (pick_place --planner); thời gian cho bộ tối ưu tiệm cận
        self.planner = os.environ.get("ROBOT7DOF_PLANNER", "RRTConnect")
        self.planner_time = float(os.environ.get("ROBOT7DOF_PLANNER_TIME", "1.0"))
        self._inproc_ignore = ()               # exclude cho bộ lập kế hoạch trong tiến trình (đặt theo đoạn đi xa)
        self.last_plan_info = None
        # mục tiêu phụ cho đoạn đi xa (follow_path): giới hạn khớp, điểm kỳ dị, các khâu sát nhau; None để tắt
        self.far_secondary = kin.NullWeights(**{**kin.NULL_OFF, "joint_limit": 10.0, "manip": kin.MANIP_GAIN,
                                                "self_coll": 6.0})                  # path_risk: (đường, exclude, phiên bản cảnh) -> kết quả
        self.null_w = kin.NullWeights(manip=kin.MANIP_GAIN)   # trọng số null-space của IK vi phân (gồm tránh kỳ dị)
        # luật lập đoạn đi thẳng: own = IK vi phân + null-space (giai đoạn 4); cbf = CBF-QP (giai đoạn 5, đề xuất);
        # paper = tầng cao bài báo ICMT2025 mở rộng 7 bậc (đối chứng)
        self.line_method = "own"
        self.path_pub = self.create_publisher(Path, "/planned_tcp_path", 2)     # quỹ đạo dự tính cho bản sao số Unity
        # tạm dừng từ Unity (hmi_gateway): giữ robot ở ĐẦU đoạn chuyển động kế tiếp, không cắt ngang đoạn đang chạy
        self.paused = False
        if obey_pause:
            self.create_subscription(Bool, "/hmi/pause", lambda m: setattr(self, "paused", bool(m.data)), QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._T_world = None                   # base_link -> world (đế cố định nên chỉ tra một lần)
        self.motion_cb = None                  # cycle_timer.CycleTimer: đo thời gian chuyển động (chỉ theo dõi)
        self.vision_gate = None                # pick_safety.VisionGate: pick_place gắn vào; None hoặc đang tắt = không canh camera
        self.online = None                     # giai đoạn 3: online_exec.OnlineExec khi chạy pick_place --online
        self._quiet_override = None            # no_settle(): không chờ đứng yên giữa hai đoạn chuyển động liền nhau
        self.cbf_params = cbf_qp.CBFParams()
        self.paper_params = cbf_qp.PaperParams()
        self.last_line = None                   # kin.LineResult của lần đi thẳng gần nhất

    def _js(self, m):
        self.js = m
        if self.rec is not None:                 # ghi lại góc khớp (pick_place: thống kê cả quá trình)
            try:
                d = dict(zip(m.name, m.position))
                self.rec.append([d[j] for j in ARM_JOINTS])
            except KeyError:
                pass

    # chờ future ở luồng spin nền
    @staticmethod
    def wait(fut, timeout=30.0):
        """Chờ future của dịch vụ / action (executor quay ở luồng khác). Đánh thức ngay khi xong bằng callback:
        vòng sleep(0.01) cũ làm mỗi lần gọi mất tối thiểu ~10 ms, gấp ~3 lần thời gian tính của scene_tools."""
        if not fut.done():
            ev = threading.Event()
            fut.add_done_callback(lambda _f: ev.set())
            if not ev.wait(timeout) and not fut.done():
                raise TimeoutError("hết thời gian chờ MoveIt (move_group có đang chạy không?)")
        return fut.result()

    @staticmethod
    def need(cli, what, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"không thấy dịch vụ {what} của move_group (robot.launch.py có đang chạy không?)")

    def pose(self, frame):
        """Tư thế tool_link trong frame: (p[3], R[3x3])."""
        t_end = time.time() + 5.0
        while not self.tf.can_transform(frame, TIP, Time(), Duration(seconds=0.1)):
            if time.time() > t_end:
                raise RuntimeError(f"không có TF {frame} -> {TIP} (robot_state_publisher có đang chạy không?)")
        tr = self.tf.lookup_transform(frame, TIP, Time()).transform
        p = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
        R = quat_to_mat(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)
        return p, R

    def current_state(self):
        t_end = time.time() + 5.0
        while self.js is None:
            if time.time() > t_end:
                raise RuntimeError("không nhận được /joint_states")
            time.sleep(0.05)
        st = RobotState()
        st.joint_state = copy.deepcopy(self.js)
        st.is_diff = True                      # giữ vật đang cầm (attached object) của scene hiện tại
        over = self._assumed()
        if over:                               # luồng lập trước: dùng trạng thái giả định thay cho trạng thái đọc về
            st.joint_state.position = [float(over.get(n, v)) for n, v in zip(st.joint_state.name,
                                                                              st.joint_state.position)]
        return st

    # ------------------------------------------------ lập trước (pipeline): trạng thái giả định theo từng luồng
    def _assumed(self):
        return getattr(self._tl, "joints", None)

    @contextlib.contextmanager
    def assume(self, q=None, joints=None):
        """Trong khối này (CHỈ luồng hiện tại), arm_q() / current_state() / khoảng cách trả về trạng thái giả định:
        q = 7 góc tay, joints = {tên khớp khác: giá trị} (vd. ngón kẹp). Dùng để lập kế hoạch bước sau trong lúc robot
        đang chạy bước trước (lấy điểm cuối của bước trước làm trạng thái đầu)."""
        old = self._assumed()
        d = dict(old or {})
        if q is not None:
            d.update({n: float(v) for n, v in zip(ARM_JOINTS, q)})
        d.update({n: float(v) for n, v in (joints or {}).items()})
        self._tl.joints = d
        try:
            yield
        finally:
            self._tl.joints = old

    def joint_values(self):
        """{tên khớp: giá trị} hiện tại (hoặc giả định của luồng này). Không sao chép tin nhắn (gọi mỗi truy vấn)."""
        js = self.js
        d = dict(zip(js.name, js.position)) if js is not None else {}
        over = self._assumed()
        if over:
            d.update(over)
        return d

    def with_arm(self, q):
        """RobotState hiện tại (gồm vật đang cầm) với 7 khớp tay thay bằng q."""
        st = self.current_state()
        pos = list(st.joint_state.position)
        for i, n in enumerate(st.joint_state.name):
            if n in ARM_JOINTS:
                pos[i] = float(q[ARM_JOINTS.index(n)])
        st.joint_state.position = pos
        return st

    def solve_ik(self, frame, p, R, tries=8, seed=None, perturb=0.5, all_solutions=False, avoid_collisions=True,
                 ghosts=()):
        """Gọi /compute_ik (TRAC-IK, có kiểm tra va chạm) `tries` lần. Lần đầu hạt giống = seed (mặc định tư thế
        hiện tại), các lần sau lệch ngẫu nhiên đều ±perturb rad (kẹp trong giới hạn khớp) để rơi vào nhánh khác.
        Bỏ nghiệm trùng (mọi khớp lệch < 0.02 rad). Trả về nghiệm gần hạt giống nhất (chuẩn 1),
        hoặc mọi nghiệm xếp theo khoảng cách đó (all_solutions). avoid_collisions=False: chỉ để biết đích có tới được không.
        ghosts: khối cam_obs_* là bóng của chính vật gắp. /compute_ik không có danh sách bỏ qua, nên khi không ra nghiệm vì
        ngón kẹp nằm trong khối đó thì giải lại không xét va chạm rồi tự lọc, chỉ bỏ qua đúng các khối này."""
        self.need(self.ik, "compute_ik")
        q0 = self.arm_q() if seed is None else np.asarray(seed, float)
        ori = mat_to_quat(R)
        sols = []
        for k in range(tries):
            rq = GetPositionIK.Request()
            r = rq.ik_request
            r.group_name, r.ik_link_name, r.avoid_collisions = GROUP, TIP, bool(avoid_collisions)
            qs0 = q0 if k == 0 else np.clip(q0 + np.random.uniform(-perturb, perturb, 7), kin.Q_MIN, kin.Q_MAX)
            r.robot_state = self.with_arm(qs0)
            r.timeout = Duration(seconds=0.2).to_msg()
            ps = PoseStamped()
            ps.header.frame_id = frame
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = ori
            r.pose_stamped = ps
            res = self.wait(self.ik.call_async(rq))
            if res.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            qk = np.array([sol[j] for j in ARM_JOINTS])
            if any(np.max(np.abs(qk - qo)) < 0.02 for _, qo in sols):    # trùng nghiệm đã có (mọi khớp lệch < ~1°)
                continue
            sols.append((float(np.abs(qk - q0).sum()), qk))
        sols.sort(key=lambda c: c[0])
        if not sols and ghosts and avoid_collisions:
            raw = self.solve_ik(frame, p, R, tries=tries, seed=seed, perturb=perturb, all_solutions=True, avoid_collisions=False)
            if raw:
                ok = self.check_states(raw, ghosts, stop_at_first=False).valid
                sols = [(0.0, qk) for qk, v in zip(raw, ok) if v]
        if all_solutions:
            return [qk for _, qk in sols]
        return sols[0][1] if sols else None

    def rank_solutions(self, sols, exclude=(), steps=60, with_score=False, top=None, extra=None):
        """Nắn từng nghiệm bằng chuyển động tự thân (giữ dáng gần tư thế hiện tại) rồi xếp hạng theo
        kin.solution_score: (bậc, điểm phạt = thiếu khoảng cách giới hạn + đổi dáng + thiếu khoảng cách tự va chạm).
        top: chấm điểm thô mọi nghiệm trước (một truy vấn khoảng cách mỗi nghiệm), chỉ nắn `top` nghiệm tốt nhất
        (nắn tốn ~60 truy vấn mỗi nghiệm và chỉ làm điểm tốt lên, hiếm khi đảo thứ hạng giữa các nhánh khác nhau).
        extra(q): điểm phạt cộng thêm; khi có thì nắn quanh chính nghiệm đó, không kéo về dáng hiện tại."""
        q0 = self.arm_q()
        fn = self.dist_fn(exclude)

        def score(q):
            tier, pen, info = kin.solution_score(q, q0, fn(q))
            return tier, pen + (0.0 if extra is None else extra(q)), info
        cand = []
        if top is not None and len(sols) > top:
            raw = sorted(((*score(q)[:2], i) for i, q in enumerate(sols)))
            keep = {i for _, _, i in raw[:top]}
            for t_, p_, i in raw[top:]:
                cand.append((t_, p_, np.asarray(sols[i], float), score(sols[i])[2]))
            sols = [sols[i] for i in sorted(keep)]
        for q in sols:
            q1 = self.refine_q(q, exclude, steps=steps, dist_fn=fn, q_ref=q0 if extra is None else q)
            tier, pen, info = score(q1)
            if extra is not None:                             # nắn chỉ biết giới hạn khớp, vật cản, độ khéo léo: có thể làm mất dáng muốn có
                raw = score(q)
                if raw[:2] < (tier, pen):
                    q1, (tier, pen, info) = np.asarray(q, float), raw
            cand.append((tier, pen, q1, info))
        cand.sort(key=lambda c: c[:2])
        if with_score:
            return [(c[2], c[0], c[1], c[3]) for c in cand]
        return [c[2] for c in cand]

    def solve_ik_best(self, frame, p, R, tries=8):
        """IK điểm đích có chọn nhánh: nhiều nghiệm từ TRAC-IK (MoveIt) -> nắn bằng null-space -> xếp hạng."""
        sols = self.solve_ik(frame, p, R, tries=tries, perturb=1.0, all_solutions=True)
        if not sols:
            return None
        return self.rank_solutions(sols[:5])[0]

    def cartesian_fraction(self, frame, p, R, start_q):
        """Chỉ KIỂM TRA: từ bộ góc start_q đi thẳng tới (p, R) được bao nhiêu phần (0..1), có kiểm tra va chạm."""
        self.need(self.cart, "compute_cartesian_path")
        rq = GetCartesianPath.Request()
        rq.header.frame_id = frame
        rq.start_state = self.with_arm(start_q)
        rq.group_name, rq.link_name = GROUP, TIP
        w = Pose()
        w.position.x, w.position.y, w.position.z = map(float, p)
        w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w = mat_to_quat(R)
        rq.waypoints = [w]
        rq.max_step = 0.005
        rq.revolute_jump_threshold = 0.2
        rq.avoid_collisions = True
        return float(self.wait(self.cart.call_async(rq)).fraction)

    # ------------------------------------------------ IK vi phân tự viết (kin.py)
    def arm_q(self):
        js = self.current_state().joint_state
        cur = dict(zip(js.name, js.position))
        return np.array([cur[j] for j in ARM_JOINTS])

    def T_base(self, frame, wait_s: float = 2.0):
        """Ma trận 4×4 đổi toạ độ từ `frame` sang base_link (hệ {0} của bảng DH)."""
        if frame == "base_link":
            return np.eye(4)
        tr = self.tf.lookup_transform("base_link", frame, Time(), Duration(seconds=wait_s)).transform
        T = np.eye(4)
        T[:3, :3] = quat_to_mat(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)
        T[:3, 3] = [tr.translation.x, tr.translation.y, tr.translation.z]
        return T

    # ------------------------------------------------ khoảng cách & va chạm: dịch vụ C++ robot7dof_scene_tools
    @property
    def mirror(self):
        """Bản sao Planning Scene trong tiến trình (geom.SceneMirror), tạo lần đầu khi cần."""
        if self._mirror is None:
            self._mirror = geom.SceneMirror(self, ARM_JOINTS)
        return self._mirror

    def scene_changed(self):
        """Báo cảnh vừa đổi do chính tiến trình này (thêm / gắn / tháo vật): lần tính sau đọc lại cảnh."""
        if self._mirror is not None:
            self._mirror.invalidate()

    def dist_fn(self, exclude=(), max_distance=None):
        """Hàm q -> [kin.Proximity] (hệ base_link) cho IK vi phân. Mỗi lần gọi là một truy vấn khoảng cách trên mesh
        thật: cặp khâu–vật cản (kể cả gripper, vật đang cầm) và cặp khâu–khâu (self_pairs) gần hơn max_distance
        (mặc định: vùng ảnh hưởng của null-space). exclude: id vật bỏ qua (vd. vật sắp gắp).
        Tính trong tiến trình (geom.py) hoặc qua dịch vụ scene_tools (ROBOT7DOF_GEOM=service)."""
        dmax = kin.influence(self.null_w) if max_distance is None else max_distance
        cache = {}

        def T_of(frame):
            if frame not in cache:
                cache[frame] = self.T_base(frame)
            return cache[frame]

        if self.geom_mode == "inproc":
            mir, excl = self.mirror, tuple(exclude)

            def fn_in(q):
                T = T_of(mir.geom.robot.root)
                Rb, tb = T[:3, :3], T[:3, 3]
                return [kin.Proximity(d, int(k), Rb @ p + tb, Rb @ n, int(ko), Rb @ po + tb, body, other)
                        for d, body, _link, k, other, ko, p, po, n in mir.distances(q, dmax, True, excl)]
            return fn_in

        self.need(self.dist_cli, "/scene_tools/compute_distances (chạy robot.launch.py có scene_tools)")

        def fn(q):
            rq = ComputeDistances.Request()
            rq.positions = [float(v) for v in q]
            rq.max_distance, rq.include_self, rq.ignore = float(dmax), True, list(exclude)
            r = self.wait(self.dist_cli.call_async(rq), timeout=5.0)
            if not r.frame:
                raise RuntimeError("scene_tools/compute_distances từ chối yêu cầu (xem log của node scene_tools)")
            T = T_of(r.frame)
            Rb, tb = T[:3, :3], T[:3, 3]
            out = []
            for i in range(len(r.distance)):
                p = Rb @ np.array([r.point[i].x, r.point[i].y, r.point[i].z]) + tb
                p2 = Rb @ np.array([r.other_point[i].x, r.other_point[i].y, r.other_point[i].z]) + tb
                n = Rb @ np.array([r.normal[i].x, r.normal[i].y, r.normal[i].z])
                out.append(kin.Proximity(float(r.distance[i]), int(r.chain[i]), p, n, int(r.other_chain[i]),
                                         p2, r.body[i], r.other[i]))
            return out
        return fn

    def check_states(self, qs, ignore=(), stop_at_first=True, compute_distance=False):
        """Kiểm tra N bộ góc trong MỘT lần gọi (FCL, mesh thật + vật đang cầm + giới hạn khớp + self_pairs).
        Trả về response CheckStates (valid[], contact[], first_invalid, min_distance[], ...)."""
        if self.geom_mode == "inproc":
            return self.mirror.check(qs, ignore, stop_at_first, compute_distance)
        self.need(self.chk_cli, "/scene_tools/check_states (chạy robot.launch.py có scene_tools)")
        rq = CheckStates.Request()
        rq.positions = [float(v) for q in qs for v in q]
        rq.ignore, rq.stop_at_first, rq.compute_distance = list(ignore), stop_at_first, compute_distance
        return self.wait(self.chk_cli.call_async(rq))

    def state_valid(self, q, ignore=()):
        """Bộ góc q có va chạm / vượt giới hạn không. ignore: bỏ qua va chạm có dính tới các vật này."""
        r = self.check_states([q], ignore)
        return bool(r.valid[0]), r.contact[0]

    def robust_valid(self, q, ignore=(), delta_deg=0.2, n=6, seed=0, ghosts=()):
        """q hợp lệ VÀ vẫn hợp lệ khi các khớp lệch ngẫu nhiên ±delta_deg (n mẫu, dấu ngẫu nhiên từng khớp):
        loại nghiệm nằm sát mép va chạm (độ sâu 0), vốn hỏng ngay khi robot thật dừng lệch một chút.
        ignore: vật đang gắp / đang cầm (ngón kẹp cách vật vài mm là bình thường, lệch chút thì chạm).
        ghosts: khối camera là bóng của chính vật, bỏ qua cả ở q đúng."""
        ok, why = self.state_valid(q, ghosts)
        if not ok:
            return ok, why
        rng = np.random.default_rng(seed)
        q = np.asarray(q, float)
        qs = [np.clip(q + np.radians(delta_deg) * rng.choice([-1.0, 1.0], 7), kin.Q_MIN, kin.Q_MAX) for _ in range(n)]
        r = self.check_states(qs, ignore)
        return (True, "") if r.first_invalid < 0 else (False, r.contact[r.first_invalid])

    def refine_q(self, q, exclude=(), steps=100, dist_fn=None, q_ref=None):
        """Chuyển động tự thân: giữ nguyên tool, đẩy khớp khỏi giới hạn và khâu tay khỏi vật cản (Thuật toán 1).
        Dùng để tinh chỉnh nghiệm điểm đích của TRAC-IK. Trả về q mới nếu MoveIt xác nhận không va chạm, không thì q cũ."""
        q = np.asarray(q, float)
        w = kin.NullWeights(**{**self.null_w.__dict__, "cap": max(self.null_w.cap, 0.05), "q_ref": q_ref})
        if not (w.joint_limit or w.obstacle or w.manip or w.self_coll):
            return q
        if dist_fn is None and kin.needs_distance(w):
            dist_fn = self.dist_fn(exclude)
        q1 = kin.self_motion(q, w, dist_fn, steps=steps)
        if np.max(np.abs(q1 - q)) < 1e-6:
            return q
        return q1 if self.state_valid(q1, exclude)[0] else q

    def polish_clearance(self, q, exclude=(), steps=200, gain=15.0, d_infl=0.05):
        """Chuyển động tự thân CHỈ để tăng khoảng cách tới vật cản (bỏ số hạng giữ dáng): robot 7 bậc có một bậc dư, giữ
        nguyên tool vẫn xoay được khuỷu và cổ tay (link5, link6) ra xa vách. Dùng khi mọi nghiệm IK tại điểm đích đều
        sát vật cản < d_s (lỗi S09). Trả về (q mới, d trước, d sau) nếu khoảng cách tăng ≥ 1 mm và không va chạm, không
        thì None."""
        q = np.asarray(q, float)
        w = kin.NullWeights(**{**self.null_w.__dict__, "obstacle": gain, "d_infl": d_infl, "posture": 0.0,
                               "q_ref": None, "cap": 0.05})
        fn = self.dist_fn(exclude)

        def dmin(x):
            return min((y.d for y in fn(x) if not y.is_self), default=d_infl)

        d0 = dmin(q)
        q1 = kin.self_motion(q, w, fn, steps=steps)
        if np.max(np.abs(q1 - q)) < math.radians(1.0) or not self.state_valid(q1, exclude)[0]:
            return None
        d1 = dmin(q1)
        return (q1, d0, d1) if d1 > d0 + 1e-3 else None

    def line_own(self, frame, p, R, start_q=None, exclude=(), check=True, every=1, partial=False, smooth=True, lock=(),
                 one_way=None, quiet=True, give_up=None):
        """Lập đường thẳng (own: IK vi phân tự viết kin.follow_line, Thuật toán 4; cbf / paper: luật vận tốc khớp của
        giai đoạn 5, cbf_qp.track_line — theo self.line_method), rồi kiểm tra va chạm mọi điểm
        trong một lần gọi scene_tools/check_states. Trả về kin.LineResult: ok = bám được hết đường VÀ không va chạm.
        Khi có va chạm, hoặc khi partial=True và đường chỉ bám được một phần, r.qs được cắt còn đoạn đầu đã kiểm tra
        không va chạm và r.fraction là phần quãng đường của đoạn đó (dùng để chạy một phần đường, vd. nhấc vật).
        lock: khớp giữ nguyên góc suốt đoạn; one_way = {khớp: ±1}: chỉ quay một chiều (chỉ có tác dụng với luật "cbf").
        quiet: đường ít đổi chiều khớp nhất (cbf_qp.quiet_line, giải 1-3 lần); False = giải một lần, đủ để biết có đi được không."""
        q0 = self.arm_q() if start_q is None else np.asarray(start_q, float)
        if start_q is None:                                              # lập để chạy ngay từ chỗ đang đứng: hỏng thì _wait_scene so với cảnh này
            self.mark()
        Tg = np.eye(4)
        Tg[:3, :3], Tg[:3, 3] = R, p
        Tg = self.T_base(frame) @ Tg
        w = kin.NullWeights(**{**self.null_w.__dict__, "q_ref": q0})     # giữ dáng cánh tay như lúc bắt đầu
        if self.line_method in ("cbf", "paper"):
            # giai đoạn 5: luật vận tốc khớp, mô phỏng vòng kín trên mô hình với chu kỳ 20 ms (cbf_qp.track_line)
            prm = self.cbf_params if self.line_method == "cbf" else self.paper_params
            fn = self.dist_fn(exclude, max_distance=prm.d_act)
            if self.line_method == "cbf" and quiet:
                r = cbf_qp.quiet_line(q0, Tg, fn, prm, v_lin=0.05, secondary=w, lock=lock, one_way=one_way, give_up=give_up)
            else:
                r = cbf_qp.track_line(q0, Tg, fn, self.line_method, prm, v_lin=0.05,
                                      secondary=w if self.line_method == "cbf" else None, lock=lock, one_way=one_way, give_up=give_up)
        else:
            # smooth: làm trơn đường khớp (kin.smooth_line) cho đường sẽ chạy thật; đường chỉ để kiểm tra trước thì bỏ qua
            fn = self.dist_fn(exclude) if kin.needs_distance(w) else None
            r = kin.follow_line(q0, Tg, weights=w, dist_fn=fn, smooth_passes=20 if smooth else 0)
        if check and (r.ok or partial) and r.qs:
            n = r.info.get("n", max(len(r.qs) - 1, 1))
            idx = list(range(0, len(r.qs), every))
            if idx[-1] != len(r.qs) - 1:
                idx.append(len(r.qs) - 1)
            c = self.check_states([r.qs[i] for i in idx], exclude)
            if c.first_invalid >= 0:
                last_ok = idx[c.first_invalid - 1] if c.first_invalid > 0 else -1
                r.qs = r.qs[:last_ok + 1]
                r.ok, r.fraction = False, max(last_ok, 0) / n
                r.reason = f"va chạm sau {r.fraction * 100:.0f} % quãng đường ({c.contact[c.first_invalid]})"
        self.last_line = r
        return r

    def exec_joint_path(self, qs, speed, monitor=None):
        """Gửi chuỗi bộ góc khớp thành quỹ đạo. Luật thời gian hình thang theo tham số đường (giống TOTG của MoveIt):
        trên mỗi đoạn, khớp "chậm" nhất quyết định thời gian (vận tốc giới hạn × speed), tăng/giảm tốc với gia tốc
        giới hạn × speed; v = a = 0 ở hai đầu. Bridge làm mượt lại (bậc 5 / FIR) như với quỹ đạo của MoveIt."""
        qs = drop_close(qs)
        if len(qs) < 2:
            return MoveItErrorCodes.SUCCESS
        ts, v, a = run_law(qs, speed)
        g = ExecuteTrajectory.Goal()
        jt = g.trajectory.joint_trajectory
        jt.joint_names = list(ARM_JOINTS)
        for t, q, vv, aa in zip(ts, qs, v, a):
            pt = JointTrajectoryPoint()
            pt.positions, pt.velocities, pt.accelerations = [float(x) for x in q], [float(x) for x in vv], [float(x) for x in aa]
            pt.time_from_start = Duration(seconds=float(t)).to_msg()
            jt.points.append(pt)
        return self.execute(g, ts[-1], monitor=None if monitor is None else dict(monitor, qs=qs, ts=ts))

    def settle_to(self, q_goal, min_deg=0.01, max_deg=3.0, speed_dps=2.0):
        """Đoạn chạy chậm nhỏ cuối cùng: đưa robot từ vị trí đọc về hiện tại tới đúng q_goal.
        Quỹ đạo khớp min-jerk, tốc độ đỉnh ≈ speed_dps, gửi thẳng qua ExecuteTrajectory (không lập kế hoạch OMPL:
        MoveIt coi điểm đầu đã nằm trong dung sai đích 1e-3 rad nên không tạo chuyển động).
        Chỉ chạy khi sai lệch lớn nhất J1..J6 nằm trong (min_deg, max_deg]; lệch lớn hơn thì không tự chạy.
        Trả về (đã_chạy, sai_lệch_trước_độ, sai_lệch_sau_độ) của J1..J6."""
        q_goal = np.asarray(q_goal, float)
        q0 = self.arm_q()
        e0 = float(np.degrees(np.max(np.abs(q0[:6] - q_goal[:6]))))
        if e0 <= min_deg:
            return False, e0, e0
        if e0 > max_deg:
            self.get_logger().warn(f"lệch home {e0:.2f}° > {max_deg:.1f}°: không tự chạy đoạn chỉnh cuối")
            return False, e0, e0
        dmax = float(np.degrees(np.max(np.abs(q0 - q_goal))))
        T = max(1.0, 1.875 * dmax / speed_dps)                  # min-jerk: vận tốc đỉnh = 1.875·Δ/T
        g = ExecuteTrajectory.Goal()
        jt = g.trajectory.joint_trajectory
        jt.joint_names = list(ARM_JOINTS)
        for k in range(26):
            s = k / 25
            pos = 10 * s**3 - 15 * s**4 + 6 * s**5
            vel = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
            acc = (60 * s - 180 * s**2 + 120 * s**3) / T**2
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in q0 + pos * (q_goal - q0)]
            pt.velocities = [float(x) for x in vel * (q_goal - q0)]
            pt.accelerations = [float(x) for x in acc * (q_goal - q0)]
            pt.time_from_start = Duration(seconds=s * T).to_msg()
            jt.points.append(pt)
        code = self.execute(g, T)
        e1 = float(np.degrees(np.max(np.abs(self.arm_q()[:6] - q_goal[:6]))))
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().warn(f"đoạn chỉnh cuối không đạt (mã {code})")
        return True, e0, e1

    # ------------------------------------------------ giám sát vật cản bán tĩnh trong lúc chạy
    def go_line(self, frame, p, R, speed, plan_only, engine="own", exclude=()):
        """Đi thẳng tới (p, R). engine = own: IK vi phân tự viết; moveit: compute_cartesian_path."""
        if engine == "moveit":
            return self.go_cartesian(frame, p, R, speed, plan_only)
        r = self.line_own(frame, p, R, exclude=exclude)
        print(f"  đường thẳng (IK vi phân tự viết): {r.fraction * 100:.1f} %, {len(r.qs)} điểm, "
              f"bước khớp lớn nhất {math.degrees(r.max_jump):.2f}°, J7 cách giới hạn ≥ {r.min_j7_margin_deg:.0f}°"
              + r.clear_text())
        if not r.ok:
            print(f"  -> KHÔNG chạy: {r.reason}")
            return MoveItErrorCodes.PLANNING_FAILED
        if plan_only:
            return MoveItErrorCodes.SUCCESS
        return self.exec_joint_path(r.qs, speed)

    def go_joints(self, q, speed, plan_only, group=GROUP, joints=None, replan=True, tol=1e-3):
        """Lập kế hoạch OMPL (tránh va chạm) tới bộ góc q rồi chạy (move_action)."""
        if not self.move.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("không thấy action move_action của move_group")
        if not plan_only:
            self._pause_gate()
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = group
        r.num_planning_attempts, r.allowed_planning_time = 5, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = speed
        c = Constraints()
        for n, v in zip(joints or ARM_JOINTS, q):
            jc = JointConstraint()
            jc.joint_name, jc.position = n, float(v)
            jc.tolerance_above = jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        r.goal_constraints = [c]
        g.planning_options.plan_only = plan_only
        # Vật cản thay đổi trong lúc chạy làm quỹ đạo còn lại va chạm -> MoveIt dừng robot và lập kế hoạch lại
        g.planning_options.replan = replan
        g.planning_options.replan_attempts = 3
        g.planning_options.replan_delay = 0.5
        gh = self.wait(self.move.send_goal_async(g))
        if not gh.accepted:
            raise RuntimeError("move_group từ chối goal")
        code = self._unless_stopped(
            self._explain_control_failed(self.wait(gh.get_result_async(), timeout=180.0).result.error_code.val))
        if code == MoveItErrorCodes.SUCCESS and not plan_only and group == GROUP and joints is None:
            self.wait_reached(q)
        return code

    def move_gripper(self, q, exclude=()):
        """Đưa ngón kẹp tới q (m), gửi thẳng cho gripper_controller. Trả về mã lỗi MoveIt.
        Trước 26/12/2026 đi qua MoveIt (go_joints): MoveIt không nhận danh sách bỏ qua, nên khối cam_obs_* mà camera dựng quanh chính vật gắp
        làm nó báo FAILURE đúng lúc đóng kẹp. Ở đây tự kiểm cả hành trình ngón với cảnh hiện tại, bỏ qua đúng các vật trong exclude."""
        q, now = float(q), self.joint_values()
        q0 = float(now.get(FINGER, q))
        for v in np.linspace(q0, q, GRIP_CHECK_N)[1:]:
            with self.assume(joints={n: v for n in (FINGER, FINGER_MIMIC) if n in now}):
                r = self.check_states([self.arm_q()], exclude)
            if not r.valid[0]:
                print(f"  !! ngón kẹp sẽ chạm khi tới {1000 * v:.1f} mm ({r.contact[0]})")
                return MoveItErrorCodes.GOAL_IN_COLLISION
        self._pause_gate()
        if not self.grip_cli.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("không thấy action gripper_controller/follow_joint_trajectory (robot_bridge có đang chạy không?)")
        g, pt = FollowJointTrajectory.Goal(), JointTrajectoryPoint()
        dur = max(GRIP_MIN_S, 1.875 * abs(q - q0) / FINGER_V)        # 1.875: đỉnh vận tốc của luật min-jerk
        pt.positions, pt.time_from_start = [q], Duration(seconds=dur).to_msg()
        g.trajectory.joint_names, g.trajectory.points = [FINGER], [pt]
        gh = self.wait(self.grip_cli.send_goal_async(g))
        if not gh.accepted:
            return self._unless_stopped(self._explain_control_failed(MoveItErrorCodes.CONTROL_FAILED))
        fut = gh.get_result_async()
        if q > q0 and not (self.geom_mode == "inproc" and self.mirror.geom.attached):       # mở kẹp, tay không cầm gì: cánh tay vẫn né được vật động
            self.guarded(lambda: self.wait(fut, timeout=dur + 30.0))
        res = self.wait(fut, timeout=dur + 30.0).result
        if res.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            return MoveItErrorCodes.SUCCESS
        if res.error_string:
            print(f"  !! gripper: {res.error_string}")
        return self._unless_stopped(MoveItErrorCodes.CONTROL_FAILED)

    def plan_joints(self, q, speed, tol=1e-3, planner=None, time_s=None, attempts=None):
        """Chỉ LẬP kế hoạch OMPL tới bộ góc q (không chạy). Trả về (mã lỗi, mảng N×7 các điểm khớp của đường).
        planner: "RRTConnect" (mặc định, self.planner) | "RRTstar" | "BITstar" (ompl_planning.yaml); time_s: thời gian
        cho phép (bộ tối ưu tiệm cận chạy hết thời gian này); attempts: số lần lập song song (lấy đường ngắn nhất)."""
        planner = planner or self.planner
        if planner == "BITstar" or planner.startswith("ompl:"):
            return self._plan_inproc(q, planner.split(":")[-1], time_s)
        if not self.move.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("không thấy action move_action của move_group")
        optimal = planner in ("RRTstar",)
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = GROUP
        r.planner_id = planner
        r.num_planning_attempts = attempts if attempts is not None else (1 if optimal else 5)
        r.allowed_planning_time = time_s if time_s is not None else (self.planner_time if optimal else 5.0)
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = speed
        c = Constraints()
        for n, v in zip(ARM_JOINTS, q):
            jc = JointConstraint()
            jc.joint_name, jc.position = n, float(v)
            jc.tolerance_above = jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        r.goal_constraints = [c]
        # trạng thái đầu ghi rõ (diff trên cảnh hiện tại): trong luồng lập trước đây là trạng thái GIẢ ĐỊNH (assume),
        # không phải vị trí robot đang chạy mà move_group tự lấy khi để trống
        r.start_state = self.current_state()
        g.planning_options.plan_only = True
        gh = self.wait(self.move.send_goal_async(g))
        if not gh.accepted:
            raise RuntimeError("move_group từ chối goal")
        res = self.wait(gh.get_result_async(), timeout=180.0).result
        code = res.error_code.val
        jt = res.planned_trajectory.joint_trajectory
        if code == MoveItErrorCodes.SUCCESS and jt.points:
            idx0 = [list(jt.joint_names).index(n) for n in ARM_JOINTS]
            p0 = np.array([jt.points[0].positions[i] for i in idx0])
            if np.abs(p0 - self.arm_q()).max() > 1e-3:          # move_group bỏ qua start_state: không dùng
                code, jt = MoveItErrorCodes.FAILURE, jt.__class__()
        if (code != MoveItErrorCodes.SUCCESS or not jt.points) and self.plan_cli.wait_for_service(timeout_sec=2.0):
            # một số bản MoveIt trả FAILURE (99999) cho move_action khi plan_only: thử dịch vụ plan_kinematic_path,
            # trạng thái đầu = trạng thái hiện tại (gồm vật đang cầm)
            rq = GetMotionPlan.Request()
            rq.motion_plan_request = r
            rq.motion_plan_request.start_state = self.current_state()
            sr = self.wait(self.plan_cli.call_async(rq), timeout=60.0)
            mr = sr.motion_plan_response
            self.get_logger().warn(f"move_action (plan_only) trả {code}; plan_kinematic_path trả {mr.error_code.val}")
            code, jt = mr.error_code.val, mr.trajectory.joint_trajectory
        if code != MoveItErrorCodes.SUCCESS or not jt.points:
            return code, None
        idx = [list(jt.joint_names).index(n) for n in ARM_JOINTS]
        return code, np.array([[pt.positions[i] for i in idx] for pt in jt.points])

    def _plan_inproc(self, q, planner, time_s=None):
        """OMPL trong tiến trình (ompl_plan.py) + kiểm va chạm geom.py, từ arm_q() (trạng thái giả định nếu có).
        BIT* chỉ chạy được theo đường này (move_group Jazzy không có BIT*). Trả về như plan_joints."""
        from robot7dof_bridge import ompl_plan
        if self.geom_mode != "inproc":
            raise RuntimeError("lập kế hoạch trong tiến trình cần geom (coal)")
        t = time_s if time_s is not None else (self.planner_time if planner != "RRTConnect" else 5.0)
        valid = self.mirror.valid_fn(self._inproc_ignore)
        path, info = ompl_plan.plan(self.arm_q(), np.asarray(q, float), valid, kin.Q_MIN, kin.Q_MAX, planner, t)
        self.last_plan_info = info
        if path is None:
            return MoveItErrorCodes.PLANNING_FAILED, None
        return MoveItErrorCodes.SUCCESS, path

    # ------------------------------------------------ đoạn đi xa: lập một lần / lập trước
    def go_cartesian(self, frame, p, R, speed, plan_only):
        self.need(self.cart, "compute_cartesian_path")
        rq = GetCartesianPath.Request()
        rq.header.frame_id = frame
        rq.start_state = self.current_state()
        rq.group_name, rq.link_name = GROUP, TIP
        w = Pose()
        w.position.x, w.position.y, w.position.z = map(float, p)
        w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w = mat_to_quat(R)
        rq.waypoints = [w]
        rq.max_step = 0.005                    # 5 mm giữa hai điểm IK
        rq.revolute_jump_threshold = 0.2       # một khớp nhảy > 0.2 rad (11°) giữa hai điểm 5 mm = IK lật nghiệm -> cắt
        rq.avoid_collisions = True
        rq.max_velocity_scaling_factor = rq.max_acceleration_scaling_factor = speed
        res = self.wait(self.cart.call_async(rq))
        print(f"  đường thẳng: đi được {res.fraction * 100:.1f} % quãng đường")
        if res.fraction < 0.999:
            print("  -> KHÔNG chạy: đường thẳng bị chặn (giới hạn khớp, va chạm hoặc điểm kỳ dị). "
                  "Bỏ --cartesian để MoveIt tự tìm đường.")
            return MoveItErrorCodes.PLANNING_FAILED
        if plan_only:
            return MoveItErrorCodes.SUCCESS
        g = ExecuteTrajectory.Goal()
        g.trajectory = res.solution
        pts = res.solution.joint_trajectory.points
        dur = pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9 if pts else 0.0
        return self.execute(g, dur)


def main():
    ap = argparse.ArgumentParser(prog="move_pose", description="Điều khiển tool_link theo tọa độ Descartes")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("where", help="in tư thế tool_link hiện tại trong world và base_link")
    nl = sub.add_parser("null", help="chuyển động tự thân: giữ nguyên tool, chỉ đổi tư thế cánh tay trong "
                                     "không gian null (kéo khớp khỏi giới hạn, khâu xa vật cản)")
    nl.add_argument("--plan-only", action="store_true")
    nl.add_argument("--speed", type=float, default=0.2)
    g = sub.add_parser("go", help="đi tới tư thế: x y z [roll pitch yaw] (mm, độ)")
    g.add_argument("--frame", choices=FRAMES, default="base_link")
    g.add_argument("--rel", action="store_true", help="giá trị là độ dời so với tư thế hiện tại")
    g.add_argument("--cartesian", action="store_true", help="đi thẳng trong không gian Descartes")
    g.add_argument("--line", choices=["own", "moveit"], default="own",
                   help="với --cartesian: own = IK vi phân tự viết (mặc định), moveit = compute_cartesian_path")
    g.add_argument("--plan-only", action="store_true")
    g.add_argument("--speed", type=float, default=0.2)
    g.add_argument("vals", type=float, nargs="+", metavar="x y z [roll pitch yaw]")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)       # Ctrl+C: còn phải gọi được lệnh dừng (xem pick_place)
    node = MovePose()
    ex = make_executor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if a.cmd == "where":
            for f in FRAMES:
                p, R = node.pose(f)
                print(f"{f:>9} -> {TIP}:  {fmt(p, R)}")
            return 0

        if a.cmd == "null":
            q0 = node.arm_q()
            w = kin.NullWeights(cap=0.01)
            fn = node.dist_fn()
            q1 = kin.self_motion(q0, w, fn, steps=300)
            m0, m1 = kin.joint_margins_deg(q0), kin.joint_margins_deg(q1)
            c = node.check_states([q0, q1], stop_at_first=False, compute_distance=True)
            print("  góc khớp trước (độ): " + "  ".join(f"{math.degrees(v):7.2f}" for v in q0))
            print("  góc khớp sau   (độ): " + "  ".join(f"{math.degrees(v):7.2f}" for v in q1))
            print(f"  khớp gần giới hạn nhất: {m0.min():.1f}° -> {m1.min():.1f}°   J7: {m0[6]:.1f}° -> {m1[6]:.1f}°")
            for what, d, pr in (("robot gần vật cản nhất", c.min_distance, c.min_pair),
                                ("hai khâu gần nhau nhất", c.min_self_distance, c.min_self_pair)):
                if d[0] < 1e6:                     # không có cặp nào: +inf (bản cũ: DBL_MAX)
                    print(f"  {what}: {d[0] * 1000:.0f} mm ({pr[0]}) -> {d[1] * 1000:.0f} mm ({pr[1]})")
            e = kin.pose_error(kin.fk(q0), kin.fk(q1))
            print(f"  tool lệch: {np.linalg.norm(e[:3]) * 1000:.3f} mm, {math.degrees(np.linalg.norm(e[3:])):.3f}°")
            # đường đi: nội suy trong không gian khớp rồi kéo từng điểm về đúng tư thế tool
            Td = kin.fk(q0)
            path = []
            for s_ in np.linspace(0, 1, 30):
                q = q0 + (q1 - q0) * s_
                for _ in range(10):
                    F = kin.fk_frames(q)
                    e = kin.pose_error(Td, F[-1])
                    if np.linalg.norm(e[:3]) < 1e-4:
                        break
                    q = np.clip(q + kin.dls_step(q, kin.jacobian(F), e, 1e-8)[0], kin.Q_MIN, kin.Q_MAX)
                path.append(q)
            c = node.check_states(path)
            if c.first_invalid >= 0:
                print(f"  -> KHÔNG chạy: va chạm trên đường đi ({c.contact[c.first_invalid]})")
                return 1
            if a.plan_only:
                return 0
            node.resume()
            code = node.exec_joint_path(path, a.speed)
            print(f"  kết quả: {ERR.get(code, code)}")
            return 0 if code == MoveItErrorCodes.SUCCESS else 1

        if len(a.vals) not in (3, 6):
            print("cần 3 số (x y z) hoặc 6 số (x y z roll pitch yaw)")
            return 2
        node.current_state()
        if not a.plan_only:
            node.resume()
        p0, R0 = node.pose(a.frame)
        xyz = np.array(a.vals[:3]) / 1000.0
        if a.rel:
            p = p0 + xyz
            R = rpy_to_mat(*np.radians(a.vals[3:])) @ R0 if len(a.vals) == 6 else R0
        else:
            p = xyz
            R = rpy_to_mat(*np.radians(a.vals[3:])) if len(a.vals) == 6 else R0
        print(f"hiện tại ({a.frame}): {fmt(p0, R0)}")
        print(f"đích     ({a.frame}): {fmt(p, R)}")

        if a.cartesian:
            code = node.go_line(a.frame, p, R, a.speed, a.plan_only, engine=a.line)
        else:
            q = node.solve_ik_best(a.frame, p, R)
            if q is None:
                print("  -> KHÔNG có nghiệm IK: điểm ngoài tầm với, vượt giới hạn khớp, hoặc va chạm.")
                return 1
            print("  nghiệm IK (độ): " + "  ".join(f"{math.degrees(v):7.2f}" for v in q)
                  + f"   (khớp gần giới hạn nhất cách {kin.joint_margins_deg(q).min():.0f}°)")
            code = node.go_joints(q, a.speed, a.plan_only)
        print(f"  kết quả: {ERR.get(code, code)}")
        if code == MoveItErrorCodes.SUCCESS and not a.plan_only:
            time.sleep(0.3)
            p1, R1 = node.pose(a.frame)
            dp = np.linalg.norm(p1 - p) * 1000
            dth = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R.T @ R1) - 1) / 2))))
            print(f"tới nơi  ({a.frame}): {fmt(p1, R1)}")
            print(f"  sai lệch: vị trí {dp:.2f} mm, hướng {dth:.2f}°")
        return 0 if code == MoveItErrorCodes.SUCCESS else 1
    except Stopped as e:
        print(f"\nDỪNG: {e}")
        return STOP_EXIT
    except (RuntimeError, TimeoutError) as e:
        print(f"lỗi: {e}")
        return 1
    except KeyboardInterrupt:
        node.halt()
        print("\nDỪNG: người dùng huỷ")
        return 1
    finally:
        ex.shutdown()
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
