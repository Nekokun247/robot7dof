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
import copy
import math
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

GROUP = "arm"
TIP = "tool_link"
FRAMES = ("world", "base_link")
ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]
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
class MovePose(Node):
    def __init__(self):
        super().__init__("move_pose")
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.js = None
        self.create_subscription(JointState, "joint_states", self._js, 10)
        self.ik = self.create_client(GetPositionIK, "compute_ik")
        self.cart = self.create_client(GetCartesianPath, "compute_cartesian_path")
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.exe = ActionClient(self, ExecuteTrajectory, "execute_trajectory")

    def _js(self, m):
        self.js = m

    # chờ future ở luồng spin nền
    @staticmethod
    def wait(fut, timeout=30.0):
        t_end = time.time() + timeout
        while not fut.done():
            if time.time() > t_end:
                raise TimeoutError("hết thời gian chờ MoveIt (move_group có đang chạy không?)")
            time.sleep(0.01)
        return fut.result()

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
        return st

    def solve_ik(self, frame, p, R, tries=8):
        """Giải IK nhiều lần, giữ nghiệm có tổng |Δq| nhỏ nhất so với tư thế hiện tại."""
        self.ik.wait_for_service(timeout_sec=10.0)
        cur = dict(zip(self.js.name, self.js.position))
        q0 = np.array([cur[j] for j in ARM_JOINTS])
        best = None
        for k in range(tries):
            rq = GetPositionIK.Request()
            r = rq.ik_request
            r.group_name, r.ik_link_name, r.avoid_collisions = GROUP, TIP, True
            r.robot_state = self.current_state()
            if k > 0:                          # các lần sau: hạt giống lệch ngẫu nhiên để tìm nghiệm khác
                js = r.robot_state.joint_state
                pos = list(js.position)
                for i, n in enumerate(js.name):
                    if n in ARM_JOINTS:
                        pos[i] += float(np.random.uniform(-0.5, 0.5))
                js.position = pos
            r.timeout = Duration(seconds=0.2).to_msg()
            ps = PoseStamped()
            ps.header.frame_id = frame
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
            q = mat_to_quat(R)
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
            r.pose_stamped = ps
            res = self.wait(self.ik.call_async(rq))
            if res.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            qs = np.array([sol[j] for j in ARM_JOINTS])
            cost = float(np.abs(qs - q0).sum())
            if best is None or cost < best[0]:
                best = (cost, qs)
        return None if best is None else best[1]

    def go_joints(self, q, speed, plan_only, group=GROUP, joints=None, replan=True, tol=1e-3):
        self.move.wait_for_server(timeout_sec=10.0)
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
        return self.wait(gh.get_result_async(), timeout=120.0).result.error_code.val

    def go_cartesian(self, frame, p, R, speed, plan_only):
        self.cart.wait_for_service(timeout_sec=10.0)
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
        self.exe.wait_for_server(timeout_sec=10.0)
        g = ExecuteTrajectory.Goal()
        g.trajectory = res.solution
        gh = self.wait(self.exe.send_goal_async(g))
        return self.wait(gh.get_result_async(), timeout=120.0).result.error_code.val


def main():
    ap = argparse.ArgumentParser(prog="move_pose", description="Điều khiển tool_link theo tọa độ Descartes")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("where", help="in tư thế tool_link hiện tại trong world và base_link")
    g = sub.add_parser("go", help="đi tới tư thế: x y z [roll pitch yaw] (mm, độ)")
    g.add_argument("--frame", choices=FRAMES, default="base_link")
    g.add_argument("--rel", action="store_true", help="giá trị là độ dời so với tư thế hiện tại")
    g.add_argument("--cartesian", action="store_true", help="đi thẳng trong không gian Descartes")
    g.add_argument("--plan-only", action="store_true")
    g.add_argument("--speed", type=float, default=0.2)
    g.add_argument("vals", type=float, nargs="+", metavar="x y z [roll pitch yaw]")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = MovePose()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if a.cmd == "where":
            for f in FRAMES:
                p, R = node.pose(f)
                print(f"{f:>9} -> {TIP}:  {fmt(p, R)}")
            return 0

        if len(a.vals) not in (3, 6):
            print("cần 3 số (x y z) hoặc 6 số (x y z roll pitch yaw)")
            return 2
        node.current_state()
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
            code = node.go_cartesian(a.frame, p, R, a.speed, a.plan_only)
        else:
            q = node.solve_ik(a.frame, p, R)
            if q is None:
                print("  -> KHÔNG có nghiệm IK: điểm ngoài tầm với, vượt giới hạn khớp, hoặc va chạm.")
                return 1
            print("  nghiệm IK (độ): " + "  ".join(f"{math.degrees(v):7.2f}" for v in q))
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
    except (RuntimeError, TimeoutError) as e:
        print(f"lỗi: {e}")
        return 1
    finally:
        ex.shutdown()
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
