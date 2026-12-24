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
import json
import sys
import threading
import time

import numpy as np
import rclpy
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

from robot7dof_bridge import cbf_plan, cbf_qp, geom, kin, smooth, timing
from robot7dof_bridge.pick_safety import STOP_EXIT, STOP_TAG, Stopped
from robot7dof_bridge.trajectory import DEFAULT_VMAX

GROUP = "arm"
TIP = "tool_link"
FRAMES = ("world", "base_link")
ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]
ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if isinstance(v, int) and k.isupper()}
VMAX = np.radians(DEFAULT_VMAX)          # rad/s: giới hạn vận tốc khớp (= URDF = firmware)
AMAX = np.full(7, 1.0)                   # rad/s²: giới hạn gia tốc (joint_limits.yaml của MoveIt)
# Sau khi quỹ đạo báo xong, góc đọc về của robot thật còn cũ một lúc (J7 không được đọc trong lúc chạy quỹ đạo,
# J1–J6 cũ tới ~200 ms). Chờ tới khi góc đọc về khớp đích (trong mức này) rồi mới làm bước tiếp theo.
REACH_TOL = np.radians([1.5] * 6 + [3.0])
REACH_TIMEOUT_S = 3.0
# đứng yên bao lâu thì coi là đã tới (J7 servo còn tự chỉnh sau khi tới). 0.4 s tới 12/12/2026; telemetry 20 ms nên
# 0.2 s = 10 mẫu liên tiếp không đổi > 0.1°. Đặt ROBOT7DOF_REACH_QUIET=0.4 nếu robot thật còn rung sau khi dừng.
# làm mượt đường đi xa: đỉnh sau khi cắt tắt phải cách vật cản thêm ngần này để còn chỗ bo góc
SMOOTH_SLACK = 0.003
# đoạn đi xa lập trước được dùng nếu tư thế đầu thật lệch tư thế giả định không quá mức này
PREP_TOL = np.radians([0.5] * 6 + [1.0])
REACH_QUIET_S = float(os.environ.get("ROBOT7DOF_REACH_QUIET", "0.2"))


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


# công cụ thử: ép chuyển giao một lần sau X giây của đoạn đầu tiên đủ dài (kiểm tra TRAJ_TRIM không cần vật cản)
FORCE_HANDOFF_S = float(os.environ.get("ROBOT7DOF_FORCE_HANDOFF_S", "0") or 0)


def remaining_path(qs, ts, q_now, t_elapsed, back=5):
    """Phần đường CÒN LẠI khi đang chạy: điểm gần q_now nhất (chuẩn ∞), nhưng không lùi quá `back` điểm so với điểm
    lẽ ra đã tới theo thời gian (đường có thể đi qua gần một điểm cũ hai lần). Trả về (k, các bộ góc từ q_now)."""
    qs, ts, q_now = np.asarray(qs, float), np.asarray(ts, float), np.asarray(q_now, float)
    k = int(np.argmin(np.max(np.abs(qs - q_now), axis=1)))
    k = max(k, int(np.searchsorted(ts, min(t_elapsed, ts[-1]))) - back, 0)
    rem = np.vstack([q_now, qs[k + 1:]]) if k + 1 < len(qs) else q_now[None]
    return k, rem


def time_law(qs, speed):
    """Luật thời gian hình thang theo tham số đường của exec_joint_path: (ts, v, a) cho các điểm qs (N×7, rad).
    Tách riêng để công cụ đo (planner_bench) ước lượng thời gian chạy mà không gửi quỹ đạo."""
    qs = np.asarray(qs, float)
    vmax, amax = VMAX, AMAX
    sp = min(max(speed, 0.02), 1.0)
    seg = np.max(np.abs(np.diff(qs, axis=0)) / vmax, axis=1)       # độ dài đoạn tính bằng "giây ở 100 % tốc độ"
    p = np.concatenate([[0.0], np.cumsum(seg)])
    D = max(p[-1], 1e-9)
    v_s, a_s = sp, sp * float(np.min(amax / vmax))                  # vận tốc, gia tốc theo tham số p
    t_acc = v_s / a_s
    if D < v_s * t_acc:                                             # không kịp đạt vận tốc đỉnh: tam giác
        t_acc = math.sqrt(D / a_s)
        v_s = a_s * t_acc
        T = 2 * t_acc
    else:
        T = 2 * t_acc + (D - v_s * t_acc) / v_s

    # t(p) viết thẳng công thức. Trước 24/12 tra ngược bảng 4001 điểm rồi ép các điểm cách nhau >= 1 ms bằng cách đẩy lùi từng điểm:
    # chỗ đường có hàng trăm điểm rất sát nhau thì thời gian bị đẩy trễ dần rồi phải "đuổi kịp" trong vài ms -> gai vận tốc gấp
    # nhiều lần giới hạn (S03: J7 494 °/s), bridge lấy đỉnh đó làm giới hạn và nén cả đoạn đi.
    p1 = 0.5 * a_s * t_acc ** 2
    ts = np.where(p < p1, np.sqrt(2.0 * p / a_s),
                  np.where(p > D - p1, T - np.sqrt(np.maximum(2.0 * (D - p) / a_s, 0.0)), t_acc + (p - p1) / v_s))
    ts[0], ts[-1] = 0.0, max(T, 0.2)
    dt = np.diff(ts)
    if np.any(dt < 1e-6):                                            # điểm trùng nhau: giãn 1 µs, các điểm sau dời theo
        ts = np.concatenate([[0.0], np.cumsum(np.maximum(dt, 1e-6))])
    v = np.gradient(qs, ts, axis=0)
    v[0] = v[-1] = 0.0
    a = np.gradient(v, ts, axis=0)
    a[0] = a[-1] = 0.0
    return ts, v, a


def run_law(qs, speed):
    """Luật thời gian thật sự gửi đi: hình thang của time_law, giãn ra ở chỗ cong để không khớp nào phải tăng tốc quá sức driver."""
    qs = np.asarray(qs, float)
    ts, v, a = time_law(qs, speed)
    t2, _ = timing.slow_corners(ts, np.degrees(qs))
    if t2[-1] <= ts[-1] * (1.0 + 1e-9):
        return ts, v, a
    v = np.gradient(qs, t2, axis=0)
    v[0] = v[-1] = 0.0
    a = np.gradient(v, t2, axis=0)
    a[0] = a[-1] = 0.0
    return t2, v, a


def monitor_base(d_safe, d_plan, d_now):
    """Ngưỡng khoảng cách của tầng giám sát: min(d_s, khoảng cách của đường lúc lập, lúc bắt đầu chạy). Đường được
    phép sát hơn d_s (vd. đoạn hạ vật có d_s nới) thì không bị dừng oan vì chính khoảng cách đó."""
    return min([d for d in (d_safe, d_plan, d_now) if d is not None])


def path_invalid(collision, d_rem, base, tol=1e-3):
    """Phần đường còn lại hỏng khi va chạm, hoặc khoảng cách nhỏ nhất < base − tol (1 mm: sai số mesh / FCL)."""
    return bool(collision) or (d_rem is not None and d_rem < base - tol)


MONITOR_FAST_S = 0.03     # chu kỳ kiểm lại phần đường còn lại ngay sau khi cảnh đổi
RECHECK_S = 1.5           # kiểm lại liên tục trong ngần này giây sau mỗi lần cảnh đổi

class MovePose(Node):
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

    def solve_ik(self, frame, p, R, tries=8, seed=None, perturb=0.5, all_solutions=False):
        """Gọi /compute_ik (TRAC-IK, có kiểm tra va chạm) `tries` lần. Lần đầu hạt giống = seed (mặc định tư thế
        hiện tại), các lần sau lệch ngẫu nhiên đều ±perturb rad (kẹp trong giới hạn khớp) để rơi vào nhánh khác.
        Bỏ nghiệm trùng (mọi khớp lệch < 0.02 rad). Trả về nghiệm gần hạt giống nhất (chuẩn 1),
        hoặc mọi nghiệm xếp theo khoảng cách đó (all_solutions)."""
        self.need(self.ik, "compute_ik")
        q0 = self.arm_q() if seed is None else np.asarray(seed, float)
        ori = mat_to_quat(R)
        sols = []
        for k in range(tries):
            rq = GetPositionIK.Request()
            r = rq.ik_request
            r.group_name, r.ik_link_name, r.avoid_collisions = GROUP, TIP, True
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
        if all_solutions:
            return [qk for _, qk in sols]
        return sols[0][1] if sols else None

    def rank_solutions(self, sols, exclude=(), steps=60, with_score=False, top=None):
        """Nắn từng nghiệm bằng chuyển động tự thân (giữ dáng gần tư thế hiện tại) rồi xếp hạng theo
        kin.solution_score: (bậc, điểm phạt = thiếu khoảng cách giới hạn + đổi dáng + thiếu khoảng cách tự va chạm).
        top: chấm điểm thô mọi nghiệm trước (một truy vấn khoảng cách mỗi nghiệm), chỉ nắn `top` nghiệm tốt nhất
        (nắn tốn ~60 truy vấn mỗi nghiệm và chỉ làm điểm tốt lên, hiếm khi đảo thứ hạng giữa các nhánh khác nhau)."""
        q0 = self.arm_q()
        fn = self.dist_fn(exclude)
        cand = []
        if top is not None and len(sols) > top:
            raw = sorted(((*kin.solution_score(q, q0, fn(q))[:2], i) for i, q in enumerate(sols)))
            keep = {i for _, _, i in raw[:top]}
            for t_, p_, i in raw[top:]:
                cand.append((t_, p_, np.asarray(sols[i], float), kin.solution_score(sols[i], q0, fn(sols[i]))[2]))
            sols = [sols[i] for i in sorted(keep)]
        for q in sols:
            q1 = self.refine_q(q, exclude, steps=steps, dist_fn=fn, q_ref=q0)
            tier, pen, info = kin.solution_score(q1, q0, fn(q1))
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

    def robust_valid(self, q, ignore=(), delta_deg=0.2, n=6, seed=0):
        """q hợp lệ VÀ vẫn hợp lệ khi các khớp lệch ngẫu nhiên ±delta_deg (n mẫu, dấu ngẫu nhiên từng khớp):
        loại nghiệm nằm sát mép va chạm (độ sâu 0), vốn hỏng ngay khi robot thật dừng lệch một chút.
        ignore: vật đang gắp / đang cầm (ngón kẹp cách vật vài mm là bình thường, lệch chút thì chạm)."""
        ok, why = self.state_valid(q)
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

    def line_own(self, frame, p, R, start_q=None, exclude=(), check=True, every=1, partial=False, smooth=True):
        """Lập đường thẳng (own: IK vi phân tự viết kin.follow_line, Thuật toán 4; cbf / paper: luật vận tốc khớp của
        giai đoạn 5, cbf_qp.track_line — theo self.line_method), rồi kiểm tra va chạm mọi điểm
        trong một lần gọi scene_tools/check_states. Trả về kin.LineResult: ok = bám được hết đường VÀ không va chạm.
        Khi có va chạm, hoặc khi partial=True và đường chỉ bám được một phần, r.qs được cắt còn đoạn đầu đã kiểm tra
        không va chạm và r.fraction là phần quãng đường của đoạn đó (dùng để chạy một phần đường, vd. nhấc vật)."""
        q0 = self.arm_q() if start_q is None else np.asarray(start_q, float)
        Tg = np.eye(4)
        Tg[:3, :3], Tg[:3, 3] = R, p
        Tg = self.T_base(frame) @ Tg
        w = kin.NullWeights(**{**self.null_w.__dict__, "q_ref": q0})     # giữ dáng cánh tay như lúc bắt đầu
        if self.line_method in ("cbf", "paper"):
            # giai đoạn 5: luật vận tốc khớp, mô phỏng vòng kín trên mô hình với chu kỳ 20 ms (cbf_qp.track_line)
            prm = self.cbf_params if self.line_method == "cbf" else self.paper_params
            fn = self.dist_fn(exclude, max_distance=prm.d_act)
            r = cbf_qp.track_line(q0, Tg, fn, self.line_method, prm, v_lin=0.05,
                                  secondary=w if self.line_method == "cbf" else None)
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
        qs = np.asarray(qs, float)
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
    def _on_scene(self, msg):
        if self._mirror is not None:
            self._mirror.on_scene_msg(msg)
        # chỉ quan tâm thay đổi vật cản (world); tin chỉ cập nhật trạng thái khớp có world rỗng
        if msg.world.collision_objects or not msg.is_diff:
            self.scene_evt_t = time.time()
            self.scene_evt.set()

    def scene_sig(self):
        """Chữ ký của các vật cản trong world (id + vị trí, hướng, kích thước làm tròn): đổi khi vật được thêm, dời, xoá."""
        from moveit_msgs.msg import PlanningSceneComponents
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                     | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        sc = self.wait(self.ps_cli.call_async(req), timeout=5.0).scene
        items = []
        for o in sc.world.collision_objects:
            p = o.pose
            items.append((o.id, round(p.position.x, 3), round(p.position.y, 3), round(p.position.z, 3),
                          round(p.orientation.z, 3), round(p.orientation.w, 3),
                          tuple(round(d, 3) for pr in o.primitives for d in pr.dimensions),
                          tuple((round(pp.position.x, 3), round(pp.position.y, 3), round(pp.position.z, 3))
                                for pp in o.primitive_poses)))
        return tuple(sorted(items))

    def path_risk(self, qs, exclude, quick=False):
        """Kiểm cả đường qs trong MỘT lần gọi check_states (C++/FCL): có va chạm không và khoảng cách nhỏ nhất
        robot (gồm gripper, vật đang cầm) – vật cản. Trả về (d_min m hoặc None, có_va_chạm, cặp)."""
        qs = np.asarray(qs, float)
        if len(qs) == 0:
            return None, False, ""
        key = None
        if not quick and self.geom_mode == "inproc":
            # cùng đường, cùng cảnh -> dùng lại kết quả (đường vừa kiểm khi lập được kiểm lại lúc bắt đầu chạy)
            self.mirror.refresh()
            key = (hash(qs.tobytes()), qs.shape, tuple(exclude), self.mirror.geom.version)
            hit = self._risk_cache.get(key)
            if hit is not None:
                return hit
        if quick:                                   # giám sát: kiểm va chạm trước (nhanh, dừng ở điểm đầu tiên)
            c = self.check_states(list(qs), exclude, stop_at_first=True, compute_distance=False)
            if c.first_invalid >= 0:
                return 0.0, True, c.contact[c.first_invalid]
            if len(qs) > 30:                        # khoảng cách: lấy mẫu ≤ 30 điểm
                qs = qs[np.unique(np.linspace(0, len(qs) - 1, 30).round().astype(int))]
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

    def execute(self, goal, duration, monitor=None):
        """_execute + báo bắt đầu / kết thúc chuyển động cho đồng hồ chu trình (motion_cb), nếu có."""
        self._pause_gate()
        self._show_path(goal.trajectory.joint_trajectory)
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

    def _unless_stopped(self, code):
        """Chuyển động không thành công vì người dùng STOP: ném Stopped để không nhánh nào thử lại."""
        if code != MoveItErrorCodes.SUCCESS:
            self.robot_problem()
        return code

    def halt(self) -> bool:
        """Phần mềm tự dừng robot (vật cản mới), sẽ lập lại đường rồi đi tiếp."""
        for cli in (self.halt_cli, self.stop_cli):
            if cli.wait_for_service(timeout_sec=0.5):
                self.wait(cli.call_async(Trigger.Request()), timeout=2.0)
                return True
        return False

    def resume(self):
        """Người dùng vừa chạy một chương trình mới: bỏ trạng thái giữ sau STOP. Không có dịch vụ (Gazebo, bridge cũ): bỏ qua."""
        if self.resume_cli.wait_for_service(timeout_sec=0.5):
            r = self.wait(self.resume_cli.call_async(Trigger.Request()), timeout=2.0)
            if r.message.startswith("đã bỏ giữ"):
                print("  (robot đang được giữ sau lệnh STOP trước: chương trình mới này cho chạy lại)")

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
        """Gửi ExecuteTrajectory, chờ kết quả (thời hạn = thời gian quỹ đạo + 60 s), rồi chờ góc đọc về tới đích.
        monitor = {"qs", "ts", "exclude", "what"}: giám sát vật cản bán tĩnh. Khi Planning Scene đổi (vật cản mới xuất
        hiện / bị dời) trong lúc chạy, kiểm phần đường CÒN LẠI; nếu có va chạm, hoặc khoảng cách nhỏ nhất giảm xuống
        dưới min(d_s, khoảng cách lúc bắt đầu) − 1 mm, huỷ quỹ đạo (robot dừng) và trả về
        MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE để tầng trên lập lại từ vị trí đang đứng."""
        jt0 = goal.trajectory.joint_trajectory
        if self.online is not None and jt0.points and all(j in jt0.joint_names for j in ARM_JOINTS):
            # giai đoạn 3: bám đường bằng CBF-QP trực tuyến 100 Hz (vật cản động), không gửi cả quỹ đạo
            idx = [list(jt0.joint_names).index(j) for j in ARM_JOINTS]
            qs = np.array([[pt.positions[i] for i in idx] for pt in jt0.points], float)
            mon = monitor or {}
            excl = mon.get("exclude", ())
            d0, coll0, pair0 = self.path_risk(qs, excl)
            if coll0:
                print(f"  !! Planning Scene đã đổi sau khi lập đường: đường va chạm ({pair0}) -> không chạy, lập lại")
                return MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
            d_plan = mon.get("d_plan")
            d_plan = d0 if d_plan is None else (min(d_plan, d0) if d0 is not None else d_plan)
            ts = np.array([pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in jt0.points])
            if not self.online.auto or len(qs) < 2 or self.online.threat([(0.0, self.arm_q())]):
                return self.online.run(qs, excl, mon.get("what", ""), d_plan)
            # chế độ LAI: chưa có vật cản động ở gần -> chạy quỹ đạo nạp trước (mượt) và theo dõi; vật cản động tới gần
            # -> dừng, chạy nốt phần còn lại bằng CBF-QP trực tuyến (vòng lặp giám sát bên dưới)
            monitor = dict(mon, qs=qs, ts=ts, d_plan=d_plan, dyn_watch=True)
        if not self.exe.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("không thấy action execute_trajectory của move_group")
        base = None
        if monitor is not None:
            sig0 = self.scene_sig()
            qs_m, ts_m = np.asarray(monitor["qs"], float), np.asarray(monitor["ts"], float)
            d0, coll0, pair0 = self.path_risk(qs_m, monitor.get("exclude", ()))
            d_plan = monitor.get("d_plan")                      # khoảng cách lúc lập đường (nếu biết)
            if coll0 or (d_plan is not None and path_invalid(False, d0, monitor_base(self.cbf_params.d_safe, d_plan, None))):
                # vật cản mới xuất hiện SAU khi lập đường nhưng TRƯỚC khi chạy: không chạy, báo lập lại
                ev = {"what": monitor.get("what", ""), "t_detect_s": 0.0, "t_check_ms": 0.0, "collision_ahead": coll0,
                      "d_ahead_mm": None if d0 is None else d0 * 1000, "pair": pair0, "d_stop_mm": None,
                      "pair_stop": "", "progress": 0.0}
                self.monitor_events.append(ev)
                print("  !! Planning Scene đã đổi sau khi lập đường: đường " + ("va chạm" if coll0 else
                      f"chỉ cách vật cản {d0 * 1000:.0f} mm") + f" ({pair0}) -> không chạy, lập lại")
                return MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
            base = monitor_base(self.cbf_params.d_safe, None, d0)
        gh = self.wait(self.exe.send_goal_async(goal))
        if not gh.accepted:
            raise RuntimeError("move_group từ chối quỹ đạo")
        fut = gh.get_result_async()
        if monitor is not None:
            t0, t_end, last, t_change = time.time(), time.time() + float(duration) + 60.0, 0.0, -1e9
            print(f"  (chạy {monitor.get('what', '')} có giám sát: {time.strftime('%H:%M:%S')}"
                  f".{int(t0 * 1000) % 1000:03d}, dài {float(duration):.1f} s)")
            self.scene_evt.clear()
            sc = dict(t_wall=t0, t_path=0.0, rate=1.0, tgt=1.0, n_slow=0)     # hệ số thời gian đã ra lệnh (v0.23)
            while not fut.done() and time.time() < t_end:
                # hai nguồn báo cảnh đổi: (1) tin trên /monitored_planning_scene (sự kiện, trễ vài ms); (2) dự phòng:
                # hỏi chữ ký cảnh qua dịch vụ get_planning_scene mỗi 0.5 s (khi topic không có / mất tin)
                in_window = time.time() - t_change < RECHECK_S
                if monitor.get("dyn_watch"):
                    now = time.time()
                    # thời gian TRÊN QUỸ ĐẠO (v0.23): MCU có thể đang phát chậm lại; mô hình dốc giống firmware
                    dt_w, sc["t_wall"] = now - sc["t_wall"], now
                    stp = dt_w / max(self.online.scale_ramp_s, 1e-3)
                    sc["rate"] = (min(sc["tgt"], sc["rate"] + stp) if sc["rate"] < sc["tgt"]
                                  else max(sc["tgt"], sc["rate"] - stp))
                    sc["t_path"] += dt_w * sc["rate"]
                    t_el = sc["t_path"]
                    ahead = [(h, np.array([np.interp(t_el + h * sc["rate"], ts_m, qs_m[:, j]) for j in range(7)]))
                             for h in (0.0, 0.3, 0.6, 1.0)]
                    ahead[0] = (0.0, self.arm_q())
                    forced = FORCE_HANDOFF_S and self.online.n_handoff == 0 and now - t0 > FORCE_HANDOFF_S
                    if self.online.threat(ahead) or forced:
                        if self.online.use_scale:               # dừng TRÊN đường ngay (1 khung UART), rồi mới chuyển giao
                            self._traj_scale(0, self.online.scale_stop_ms)
                        return self._handoff_online(gh, fut, monitor, qs_m, ts_m, t0, t_path=t_el)
                    if self.online.use_scale:                   # vùng chậm
                        tgt = self.online.slow_scale(self.online.clearance(ahead))
                        if abs(tgt - sc["tgt"]) >= 0.05 or (tgt == 1.0 and sc["tgt"] < 1.0):
                            sc["tgt"] = tgt
                            sc["n_slow"] += int(tgt < 1.0)
                            self._traj_scale(tgt)
                got = self.scene_evt.wait(timeout=MONITOR_FAST_S if (in_window or monitor.get("dyn_watch")) else 0.1)
                if got:
                    self.scene_evt.clear()
                    t_change = self.scene_evt_t
                    sig0 = None                                     # chữ ký cũ không còn đúng
                elif time.time() - last >= 0.5:
                    last = time.time()
                    try:
                        sig = self.scene_sig()
                    except Exception as e:                      # noqa: BLE001
                        if os.environ.get("MONITOR_DEBUG"):
                            print(f"  [giám sát] lỗi đọc Planning Scene: {type(e).__name__}: {e}")
                        continue
                    if os.environ.get("MONITOR_DEBUG") == "2":
                        print(f"  [giám sát] {time.time() - t0:.2f} s: {len(sig)} vật")
                    if sig0 is None:
                        sig0 = sig
                    elif sig != sig0:
                        sig0, t_change = sig, time.time()
                # dịch vụ khoảng cách (scene_tools) áp tin cảnh mới sau move_group vài chục ms: sau mỗi lần cảnh đổi,
                # kiểm lại liên tục (chu kỳ MONITOR_FAST_S) trong RECHECK_S giây chứ không chỉ một lần
                if time.time() - t_change > RECHECK_S:
                    continue
                t_det = time.time()
                k, rem = remaining_path(qs_m, ts_m, self.arm_q(), t_det - t0)
                d_rem, coll, pair = self.path_risk(rem, monitor.get("exclude", ()), quick=True)
                bad = path_invalid(coll, d_rem, base)
                if os.environ.get("MONITOR_DEBUG"):
                    print(f"  [giám sát] cảnh đổi ở {t_det - t0:.2f} s, còn {len(rem)} điểm (từ {k}), va chạm={coll}, "
                          f"d={None if d_rem is None else round(d_rem * 1000, 1)} mm, nền={base * 1000:.1f} mm, "
                          f"kiểm mất {1000 * (time.time() - t_det):.0f} ms")
                if not bad:
                    continue
                if monitor.get("dyn_watch") and self.online.has_moving():
                    # chế độ lai: cảnh đổi vì vật cản ĐỘNG (camera đưa nó vào Planning Scene) -> né trực tuyến thay vì
                    # dừng rồi lập lại (đường lập trên ảnh chụp của vật đang chạy sẽ sai ngay sau đó)
                    return self._handoff_online(gh, fut, monitor, qs_m, ts_m, t0)
                self.halt()
                t_stop = time.time()
                gh.cancel_goal_async()
                try:
                    self.wait(fut, timeout=10.0)
                except (RuntimeError, TimeoutError):
                    pass
                self.wait_reached(None, timeout=10.0)
                q_stop = self.arm_q()
                d_stop, _, pair_stop = self.path_risk(q_stop[None], monitor.get("exclude", ()))
                ev = {"what": monitor.get("what", ""), "t_detect_s": t_change - t0, "t_check_ms": (t_stop - t_change) * 1000,
                      "collision_ahead": coll, "d_ahead_mm": None if d_rem is None else d_rem * 1000, "pair": pair,
                      "d_stop_mm": None if d_stop is None else d_stop * 1000, "pair_stop": pair_stop,
                      "progress": k / max(len(qs_m) - 1, 1)}
                self.monitor_events.append(ev)
                print(f"  !! Planning Scene đổi ở giây {ev['t_detect_s']:.1f} của đoạn: phần đường còn lại "
                      + ("va chạm" if coll else f"chỉ cách vật cản {ev['d_ahead_mm']:.0f} mm") + f" ({pair}) -> DỪNG "
                      f"{ev['t_check_ms']:.0f} ms sau khi cảnh đổi ở {100 * ev['progress']:.0f} % đường, đang cách vật cản "
                      + (f"{ev['d_stop_mm']:.0f} mm" if ev["d_stop_mm"] is not None else "> 60 mm"))
                return MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
        code = self._explain_control_failed(self.wait(fut, timeout=float(duration) + 60.0).result.error_code.val)
        jt = goal.trajectory.joint_trajectory
        if code == MoveItErrorCodes.SUCCESS and jt.points:
            end = dict(zip(jt.joint_names, jt.points[-1].positions))
            if all(j in end for j in ARM_JOINTS):
                self.wait_reached([end[j] for j in ARM_JOINTS])
        return code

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

    def _traj_scale(self, r, ramp_ms=None):
        d = {"permille": int(round(1000 * min(max(r, 0.0), 1.0)))}
        if ramp_ms is not None:
            d["ramp_ms"] = int(ramp_ms)
        self.scale_pub.publish(String(data=json.dumps(d)))

    def _handoff_online(self, gh, fut, monitor, qs_m, ts_m, t0, t_path=None):
        """Chế độ lai: vật cản động tới gần khi đang chạy quỹ đạo nạp trước -> chuyển sang CBF-QP trực tuyến.
        Firmware ≥ v0.22 (/robot/handoff, TRAJ_TRIM): MCU chỉ giữ ~0.2 s quỹ đạo phía trước, CBF-QP nối tiếp từ điểm
        cuối đó với vận tốc đang có — robot KHÔNG dừng (chế độ phát FB), hoặc dừng êm dọc đường (chế độ 3 F1/FC).
        Firmware cũ: dừng ngay bằng /robot/stop như tầng giám sát bán tĩnh."""
        t_det = time.time()
        start, how = None, "dừng"
        if self.handoff_cli.wait_for_service(timeout_sec=0.2):
            try:
                r = self.wait(self.handoff_cli.call_async(Trigger.Request()), timeout=3.0)
            except (RuntimeError, TimeoutError):
                r = None
            if r is not None and r.success:
                info = json.loads(r.message)
                if info["seamless"]:
                    dts = info["dt_ms"] / 1000.0
                    ql, qp = np.radians(info["q_last"]), np.radians(info["q_prev"])
                    rate = float(info.get("rate", 1000)) / 1000.0           # v0.23: đang bị TRAJ_SCALE làm chậm
                    start = dict(q=ql, qd=(ql - qp) / dts * rate, dt=dts, kept=info["kept"])
                    how = f"nối tiếp (MCU giữ {info['kept']} điểm)"
                else:
                    how = f"dừng êm dọc đường sau {info['kept']} điểm"
            elif r is not None:
                self.get_logger().warn(f"/robot/handoff: {r.message} -> dừng ngay")
        if how == "dừng" and self.halt():
            gh.cancel_goal_async()
        try:
            self.wait(fut, timeout=10.0)
        except (RuntimeError, TimeoutError):
            pass
        tp = (t_det - t0) if t_path is None else t_path          # thời gian trên quỹ đạo (đã trừ phần phát chậm)
        if start is None:
            self.wait_reached(None, timeout=3.0, quiet=0.1)
            q_from, t_from = self.arm_q(), tp
        else:
            q_from, t_from = start["q"], tp + start["kept"] * start["dt"]
        k, rem = remaining_path(qs_m, ts_m, q_from, t_from)
        self.online.n_handoff += 1
        print(f"  >> vật cản động tới gần ở giây {t_det - t0:.1f} của đoạn ({100 * k / max(len(qs_m) - 1, 1):.0f} % đường): "
              f"{how} sau {1000 * (time.time() - t_det):.0f} ms, chạy nốt bằng CBF-QP trực tuyến")
        rest = rem[1:] if len(rem) > 1 else rem
        return self.online.run(rest, monitor.get("exclude", ()), monitor.get("what", ""), monitor.get("d_plan"),
                               start=start)

    @contextlib.contextmanager
    def no_settle(self):
        """Đoạn chuyển động ngay sau đó là đoạn chuyển động khác (không gắp / nhả): chỉ cần tới đích trong dung sai,
        không chờ đứng yên REACH_QUIET_S (J7 lắng) — bớt ~0.2 s mỗi chỗ nối (rà soát 17/12)."""
        old, self._quiet_override = self._quiet_override, 0.0
        try:
            yield
        finally:
            self._quiet_override = old

    def wait_reached(self, q_goal, tol=REACH_TOL, timeout=REACH_TIMEOUT_S, quiet=None, still_deg=0.1):
        """Chờ /joint_states báo robot đã ở q_goal (sai lệch <= tol từng khớp) VÀ đứng yên `quiet` giây
        (J7 còn tự hiệu chỉnh vài lần sau khi tới nơi; MoveIt chỉ cho điểm đầu lệch 0.01 rad).
        Trả về sai lệch lớn nhất (rad)."""
        if quiet is None:
            quiet = REACH_QUIET_S if self._quiet_override is None else self._quiet_override
        q_goal = None if q_goal is None else np.asarray(q_goal, float)     # None: chỉ chờ đứng yên
        t_end = time.time() + timeout
        q_prev, t_still = self.arm_q(), time.time()
        while True:
            q = self.arm_q()
            if np.max(np.abs(q - q_prev)) > math.radians(still_deg):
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
            time.sleep(0.05)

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

    def go_joints_cbf(self, q, speed, mode, exclude=(), params=None, tries=3, log=print):
        """Tới bộ góc q bằng đường đã qua CBF-QP (cbf_qp.follow_path), chạy bằng exec_joint_path.
        mode "cbf":      CBF-QP một mình bám đường thẳng trong không gian khớp q_hiện_tại -> q (KHÔNG dùng OMPL);
        mode "cbf+plan": ba tầng của cbf_plan (CBF-QP thẳng -> điểm vòng -> CBF-RRT), KHÔNG dùng OMPL;
        mode "ompl+cbf": lập đường OMPL rồi dùng CBF-QP làm bộ lọc an toàn dọc đường đó (giữ ≥ d_s với vật cản).
        Bị chặn: "cbf" trả về lỗi; "ompl+cbf" lập OMPL lại (tối đa `tries`), vẫn chặn thì chạy đường OMPL thô kèm cảnh
        báo. Trả về (mã lỗi, dict số liệu)."""
        prm = copy.copy(params or self.cbf_params)
        q = np.asarray(q, float)
        fn = self.dist_fn(exclude, max_distance=prm.d_act)
        # điểm đích đã nằm trong biên d_s (vd. tư thế chờ chọn ở cảnh rất chật): hạ biên của đoạn này cho tới được đích
        dg = [x.d for x in fn(q)]
        if dg and min(dg) < prm.d_safe:
            d_new = max(min(dg) - 0.002, 0.002)
            log(f"  đích cách vật cản {min(dg) * 1000:.1f} mm < d_s {prm.d_safe * 1000:.0f} mm: đoạn này dùng "
                f"d_s = {d_new * 1000:.1f} mm")
            prm.d0, prm.e_track = d_new, 0.0
        stat = {"mode": mode, "replans": 0}
        cg = self.check_states([q], exclude)
        if not all(cg.valid):                       # OMPL chỉ trả FAILURE (99999) khi đích va chạm: báo rõ hơn
            log(f"  đích va chạm với cảnh hiện tại ({cg.contact[0]}): không lập đường")
            stat["goal_in_collision"] = cg.contact[0]
            return MoveItErrorCodes.GOAL_IN_COLLISION, stat
        if os.environ.get("ROBOT7DOF_DUMP_FAR") and self._assumed() is None:
            self._dump_far(q, mode, exclude)
        last_raw = None
        n_try, k = {"ompl+cbf": tries, "cbf+plan": 2}.get(mode, 1), -1
        while k + 1 < n_try:
            k += 1
            q0 = self.arm_q()
            prep = self._take_prepared(q, mode, exclude, q0) if k == 0 else None
            if prep is not None:
                # đoạn này đã được lập trước trong lúc robot chạy bước trước (từ tư thế giả định rất gần q0)
                r, ref = prep["r"], prep["ref"]
                for line in prep["logs"]:
                    log(line)
                stat.update(prep["stat"])
                last_raw = ref if mode == "ompl+cbf" else last_raw
            else:
                one = self._plan_cbf_once(q, speed, mode, prm, fn, stat, log, k, exclude=exclude, retry=k - stat["replans"])
                if one is None:
                    continue
                r, ref = one
                last_raw = ref if mode == "ompl+cbf" else last_raw
            if not r.ok:
                continue
            # kiểm va chạm + khoảng cách cả đường một lần; lúc bắt đầu chạy, giám sát dùng lại kết quả này
            _d, coll, pair = self.path_risk(np.asarray(r.qs, float), exclude)
            if coll:
                log(f"  đường đã lọc va chạm ({pair}) -> bỏ")
                stat["ok"] = False
                continue
            code = self.exec_joint_path(r.qs, speed, monitor={"exclude": exclude, "what": f"đi xa ({mode})",
                                                              "d_plan": r.info.get("d_min")})
            if code == MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE and stat["replans"] < 3:
                stat["replans"] += 1                           # vật cản mới chắn đường: lập lại từ vị trí đang đứng
                n_try += 1
                log(f"  -> lập lại đoạn đi xa từ vị trí đang đứng (lần {stat['replans']})")
                continue
            if code == MoveItErrorCodes.SUCCESS:
                self.wait_reached(q)
            return code, stat
        if mode == "ompl+cbf" and last_raw is not None:
            log("  CẢNH BÁO: không lọc được đường OMPL bằng CBF-QP, chạy đường OMPL thô (không có biên d_s)")
            stat["fallback"] = True
            return self.go_joints(q, speed, False), stat
        return MoveItErrorCodes.PLANNING_FAILED, stat

    def _dump_far(self, q, mode, exclude):
        """Ghi bài toán đi xa (đầu, đích, exclude, vật đang cầm) thành một dòng JSON vào $ROBOT7DOF_DUMP_FAR, để
        test/planner_bench.py chạy lại cùng bài toán với nhiều bộ lập kế hoạch."""
        import json
        from moveit_msgs.msg import PlanningSceneComponents as C
        from moveit_msgs.srv import GetPlanningScene
        rq = GetPlanningScene.Request()
        rq.components.components = C.ROBOT_STATE_ATTACHED_OBJECTS
        sc = self.wait(self.ps_cli.call_async(rq), timeout=5.0).scene
        att = []
        for a in sc.robot_state.attached_collision_objects:
            co = a.object
            if not co.primitives:
                continue
            T = geom.pose_T(co.pose) @ (geom.pose_T(co.primitive_poses[0]) if co.primitive_poses else np.eye(4))
            att.append({"id": co.id, "link": a.link_name, "type": int(co.primitives[0].type),
                        "dims": [float(x) for x in co.primitives[0].dimensions], "T": T.tolist(),
                        "touch": list(a.touch_links)})
        rec = {"start": [float(x) for x in self.arm_q()], "goal": [float(x) for x in q], "mode": mode,
               "exclude": list(exclude), "attached": att}
        with open(os.environ["ROBOT7DOF_DUMP_FAR"], "a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")

    # ------------------------------------------------ đoạn đi xa: lập một lần / lập trước
    def _plan_cbf_once(self, q, speed, mode, prm, fn, stat, log, k=0, exclude=(), retry=0):
        """Một lần lập đoạn đi xa từ arm_q() tới q: (OMPL nếu ompl+cbf) + bộ lọc CBF-QP. Trả về (r, ref) hoặc None
        (OMPL không lập được). r.ok = False khi CBF-QP không đi hết đường (đã in lý do).
        retry (cbf+plan): số lần đường lập trên CÙNG một bài toán đã bị bỏ, không tính các lần lập lại vì cảnh đổi."""
        q0 = self.arm_q()
        if mode == "cbf+plan":
            return self._plan_cbf_tiers(q0, np.asarray(q, float), speed, prm, fn, stat, log, exclude, retry, k)
        if mode == "cbf":
            ref = np.array([q0, q])
        else:
            self._inproc_ignore = tuple(exclude)
            code, path = self.plan_joints(q, speed)
            if code != MoveItErrorCodes.SUCCESS:
                log(f"  OMPL lần {k + 1} không lập được ({code})")
                return None
            ref = np.vstack([q0, path[1:]])
            dr = cbf_qp.path_clearance(ref, fn)
            stat["raw_clear_mm"] = None if dr[2] is None else dr[2] * 1000
            stat["raw_clear_pair"] = dr[3]
        t0 = time.perf_counter()
        r = cbf_qp.follow_path(ref, fn, prm, secondary=self.far_secondary)
        stat.update({"t_filter_s": time.perf_counter() - t0, "ok": r.ok, "reason": r.reason,
                     "progress": r.fraction, "clear_mm": None if r.min_clear is None else r.min_clear * 1000,
                     "clear_pair": r.min_clear_pair, "dev_max_deg": r.info["dev_max_deg"],
                     "len_ref_rad": r.info["path_len_rad"],
                     "len_out_rad": float(np.sum(np.linalg.norm(np.diff(np.asarray(r.qs), axis=0), axis=1)))})
        if not r.ok:
            log(f"  CBF-QP ({mode}) dừng ở {100 * r.fraction:.0f} % đường: {r.reason}; "
                f"cặp sát biên: {r.info['near_at_end'] or 'không'}, còn lệch đích {r.info['err_end_deg']:.2f}°")
        elif self.smooth_far:
            self._smooth_result(r, prm, stat, log, exclude=exclude)
        return r, ref

    def _plan_cbf_tiers(self, q0, q, speed, prm, fn, stat, log, exclude, retry, k=0):
        """Bộ lập đường tự viết (cbf_plan): không gọi OMPL ở bất kỳ tầng nào."""
        if self.geom_mode != "inproc":
            raise RuntimeError("--global cbf+plan cần geom trong tiến trình (coal); bỏ ROBOT7DOF_GEOM=service")
        g, T = self.mirror.geom, self.T_base(self.mirror.geom.robot.root)
        boxes = [cbf_plan.Box(n, T[:3, :3] @ c + T[:3, 3], T[:3, :3] @ R, h)
                 for n, c, R, h in g.world_boxes() if n not in exclude]
        ok = self.mirror.clear_fn(prm.d_safe - 1e-4, prm.d_safe - 1e-4, exclude)
        shape = None
        if self.smooth_far:
            m_min = min(0.5, kin.manip_rel(q0), kin.manip_rel(q)) - 0.02     # không sát điểm kỳ dị hơn hai đầu (và không cần hơn 0.5)
            ds = prm.d_safe - 1e-4
            d0, d1 = (min((x.d for x in fn(x_)), default=1.0) for x_ in (q0, q))
            shape = cbf_plan.Shape(lambda p: bool(np.all(p >= kin.Q_MIN) and np.all(p <= kin.Q_MAX))
                                   and all(kin.manip_rel(x) >= m_min for x in p[::4])
                                   and smooth.path_ok_ends(p, ok, ds, d0, d1, lambda d: self.mirror.clear_fn(d, d, exclude)),
                                   lambda p: float(run_law(p, speed)[0][-1]), urgent=k > retry)
        pl = cbf_plan.plan(q0, q, fn, prm, boxes, hang=g.hang_below(q0, kin.fk(q0)[:3, 3], T), ok=ok, secondary=self.far_secondary,
                           seed=retry, only_tree=retry > 0, shape=shape)
        r = pl.r if pl.r is not None else pl.r1
        ref = np.array([q0, q])
        stat.update({"t_filter_s": pl.t, "ok": pl.r is not None, "reason": "" if pl.r is not None else r.reason, "progress": r.fraction,
                     "clear_mm": None if r.min_clear is None else r.min_clear * 1000, "clear_pair": r.min_clear_pair,
                     "dev_max_deg": r.info["dev_max_deg"], "len_ref_rad": float(np.linalg.norm(q - q0)),
                     "len_out_rad": smooth.path_len(r.qs), "tier": pl.tier, "tier_how": pl.how, "n_sample": pl.n_sample, "shaped": pl.shaped, "t_run_s": pl.cost})
        if pl.r is None:
            r.ok = False
            log(f"  CBF-QP (cbf+plan) không tìm được đường: thẳng dừng ở {100 * r.fraction:.0f} % ({r.reason}; "
                f"{r.info['near_at_end'] or 'không cặp nào sát biên'}), {pl.n_via} điểm vòng, {pl.n_sample} mẫu CBF-RRT, {pl.t:.1f} s")
            return r, ref
        how = {1: "tầng 1, đi thẳng được", 2: "thẳng bị chặn -> tầng 2, " + (f"uốn từ '{pl.how}' (so {pl.n_shape} đường)" if pl.n_via == 0
               else f"điểm vòng '{pl.how}' (thử {pl.n_via})"), 3: f"thẳng và điểm vòng bị chặn -> tầng 3, CBF-RRT ({pl.how})"}[pl.tier]
        log(f"  lập đường CBF-QP, không OMPL: {how}, {pl.t:.2f} s")
        if pl.shaped:
            d = r.info["d_min"]
            log(f"  uốn đường: dài {np.degrees(smooth.path_len(r.qs)):.0f}°, tổng góc đổi hướng {smooth.turn_deg(r.qs):.0f}°, chạy dự tính {pl.cost:.2f} s, "
                f"cách vật cản ≥ {1000 * d:.0f} mm" if d is not None else f"  uốn đường: chạy dự tính {pl.cost:.2f} s, không vật nào gần")
        elif self.smooth_far:
            self._smooth_result(r, prm, stat, log, exclude=exclude)
        return r, ref

    def _smooth_result(self, r, prm, stat, log, exclude=()):
        """Làm mượt đường đi xa đã lọc CBF (smooth.py): cắt tắt + bo góc, giữ khoảng cách ≥ min(d_s, d nhỏ nhất của
        đường cũ) với vật cản và giữa các khâu. Đường mới ngắn hơn, ít gấp khúc -> bridge không phải kéo chậm."""
        if self.geom_mode != "inproc":
            return
        t0 = time.perf_counter()
        qs = np.asarray(r.qs, float)
        c = self.mirror.check(qs, exclude, stop_at_first=False, compute_distance=True)
        if not all(c.valid):
            return
        dw = min([d for d in c.min_distance if np.isfinite(d)], default=prm.d_safe)
        ds_ = min([d for d in c.min_self_distance if np.isfinite(d)], default=prm.d_safe)
        d_w, d_s = min(prm.d_safe, dw) - 1e-4, min(prm.d_safe, ds_) - 1e-4
        # khả năng thao tác: đường mới không được sát điểm kỳ dị hơn đường cũ (và không cần hơn manip_on = 0.5)
        # (gần hai đầu đường — 10 % chiều dài — chỉ cần ≥ min cả đường: tư thế đầu / đích có thể vốn thấp)
        mr = np.array([kin.manip_rel(x) for x in qs])
        L = smooth.path_len(qs)
        dq0 = np.linalg.norm(qs - qs[0], axis=1)
        dq1 = np.linalg.norm(qs - qs[-1], axis=1)
        inner = (dq0 > 0.1 * L) & (dq1 > 0.1 * L)
        m_all = min(0.5, float(mr.min())) - 1e-3
        m_in = min(0.5, float(mr[inner].min())) - 1e-3 if inner.any() else m_all
        c_ok = self.mirror.clear_fn(d_w, d_s, exclude)
        c_strict = self.mirror.clear_fn(d_w + SMOOTH_SLACK, d_s + SMOOTH_SLACK, exclude)

        def m_ok(x):
            near_end = min(np.linalg.norm(x - qs[0]), np.linalg.norm(x - qs[-1])) <= 0.1 * L
            return kin.manip_rel(x) >= (m_all if near_end else m_in)

        def ok(x):
            return m_ok(x) and c_ok(x)

        def ok_strict(x):
            return m_ok(x) and c_strict(x)
        new, info = smooth.smooth_path(qs, ok, ok_strict=ok_strict)
        if not info["used"]:
            return
        d_new, coll, _ = self.path_risk(new, exclude)
        if coll:
            return
        r.qs = new
        r.info["d_min"] = d_new
        info["t_s"] = time.perf_counter() - t0
        stat["smooth"] = info
        log(f"  làm mượt đường đi xa: dài {np.degrees(info['len_in']):.0f}° -> {np.degrees(info['len_out']):.0f}°, "
            f"tổng góc đổi hướng {info['turn_in']:.0f}° -> {info['turn_out']:.0f}°, góc gấp lớn nhất "
            f"{info['kink_in']:.0f}° -> {info['kink_out']:.0f}°, {info['n_vertex']} đỉnh, bo góc "
            f"{'Chaikin %d lần' % info['chaikin'] if info['chaikin'] else '%d góc (Bézier)' % info['blend']}, cách vật cản ≥ {1000 * (d_new if d_new is not None else 0):.0f} mm "
            f"({1000 * info['t_s']:.0f} ms)")

    def prepare_joints_cbf(self, q, speed, mode, exclude=(), params=None):
        """Lập trước (KHÔNG chạy) đoạn đi xa tới q, xuất phát từ arm_q() của luồng gọi — thường là tư thế giả định
        (assume) = điểm cuối của bước robot đang chạy. go_joints_cbf dùng lại ở lần lập đầu tiên nếu đích, exclude,
        cảnh và tư thế đầu thật (lệch ≤ PREP_TOL) khớp; không thì tự lập lại như thường."""
        if mode not in ("cbf", "ompl+cbf", "cbf+plan"):
            return
        prm = copy.copy(params or self.cbf_params)
        q = np.asarray(q, float)
        fn = self.dist_fn(exclude, max_distance=prm.d_act)
        dg = [x.d for x in fn(q)]
        if dg and min(dg) < prm.d_safe:            # giống go_joints_cbf: đích đã trong biên -> hạ biên đoạn này
            prm.d0, prm.e_track = max(min(dg) - 0.002, 0.002), 0.0
        logs, stat = [], {}
        one = self._plan_cbf_once(q, speed, mode, prm, fn, stat, logs.append, exclude=exclude)
        if one is None or not one[0].ok:
            return
        self._prepared = dict(q0=self.arm_q(), q=q, mode=mode, excl=tuple(exclude), r=one[0], ref=one[1],
                              stat=stat, logs=logs, version=self._scene_version(), d_safe=prm.d_safe)

    def _scene_version(self):
        if self.geom_mode != "inproc":
            return None
        self.mirror.refresh()
        return self.mirror.geom.version

    def _take_prepared(self, q, mode, exclude, q0):
        p, self._prepared = self._prepared, None
        if p is None or p["mode"] != mode or p["excl"] != tuple(exclude) or not np.allclose(p["q"], q, atol=1e-9):
            return None
        if self.geom_mode != "inproc" or p["version"] != self._scene_version():
            print("  (bỏ đoạn đi xa đã lập trước: Planning Scene đã đổi)")
            return None
        dq = np.abs(np.asarray(q0) - p["q0"])
        if np.any(dq > PREP_TOL):
            print(f"  (bỏ đoạn đi xa đã lập trước: tư thế đầu thật lệch {np.degrees(dq.max()):.2f}°)")
            return None
        r = p["r"]
        qs = np.asarray(r.qs, float).copy()
        qs[0] = q0                                  # nối từ vị trí thật (lệch ≤ PREP_TOL); kiểm lại cả đường sau đó
        r.qs = qs
        p["logs"].insert(0, "  (đoạn đi xa đã lập trong lúc robot chạy bước trước)")
        return p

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
