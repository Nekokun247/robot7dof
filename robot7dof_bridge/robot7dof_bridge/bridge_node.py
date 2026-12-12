#!/usr/bin/env python3
"""
bridge_node.py - node ROS2 (Jazzy) nối MoveIt2 với robot thật (STM32) hoặc robot ảo (SimLink).

Thay thế ros2_control khi chạy robot thật: cung cấp ĐÚNG các tên mà MoveIt đang dùng ở chế độ mock,
nên moveit_controllers.yaml giữ nguyên.

  /joint_states                                (sensor_msgs/JointState, rad / m)  joint1..7 + right_joint, left_joint
  /robot_bridge/desired_joint_states           (sensor_msgs/JointState, rad)      điểm quỹ đạo MCU đang phát
  /arm_controller/follow_joint_trajectory      (control_msgs/FollowJointTrajectory) joint1..7
  /gripper_controller/follow_joint_trajectory  (control_msgs/FollowJointTrajectory) right_joint (m) -> xung servo
  /gripper_us                                  (std_msgs/UInt16, µs 1400..2300)    lệnh gripper trực tiếp
  /robot/home, /robot/park, /robot/stop        (std_srvs/Trigger)

Tham số:
  port (/dev/ttyUSB0), baud (921600), sim (false), rate_hz (50), dt_ms (20)
  joint_names ([joint1..joint7]), finger_joint (right_joint), finger_mimic (left_joint)
  gripper_map_us, gripper_map_mm          - bảng quy đổi xung servo <-> độ mở MỖI NGÓN (right_joint, mm),
                                            nội suy tuyến tính từng đoạn. Mặc định đo trên gripper thật:
                                            1500 µs = 30 mm (khe 60), 1800 µs = 25 mm (khe 50, lúc khởi động), 2300 µs = 5 mm (khe 10)
  gripper_time_ms (400)                   - thời gian đóng/mở tối thiểu
  goal_tol_deg (1.0), goal_tol_j7_deg (2.5) - sai lệch cho phép khi kết thúc quỹ đạo
  settle_timeout_s (0.4), stale_s (0.5), require_homed (true)
  Tất cả nằm trong config/bridge.yaml (launch tự nạp).

Dựa trên tools/ros2_bridge_node.py (firmware v0.17). Thay đổi so với tools/: traj_runner.py đổi self._stop ->
self._stop_evt (trùng hàm nội bộ Thread._stop, làm node chết ở goal thứ 2 trên Python 3.12);
robot_bridge.py thêm self.last_traj.
"""
from __future__ import annotations

import math
import os
import sys
import time

import numpy as np

# các module của firmware (robot_bridge, pc_tool, traj_runner, trajectory, sim_link) import theo tên trần
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy                                                         # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup             # noqa: E402
from rclpy.executors import MultiThreadedExecutor                    # noqa: E402
from rclpy.node import Node                                          # noqa: E402

from control_msgs.action import FollowJointTrajectory               # noqa: E402
from sensor_msgs.msg import JointState                               # noqa: E402
from std_msgs.msg import UInt16                                      # noqa: E402
from std_srvs.srv import Trigger                                     # noqa: E402

from robot_bridge import RobotBridge                                 # noqa: E402

DEG = math.pi / 180.0
US_MIN, US_MAX = 1400, 2300                                          # giới hạn gripper trong firmware


class RobotBridgeNode(Node):
    def __init__(self):
        super().__init__("robot_bridge")
        dp = self.declare_parameter
        dp("port", "/dev/ttyUSB0")
        dp("baud", 921600)
        dp("sim", False)
        dp("joint_names", [f"joint{i}" for i in range(1, 8)])
        dp("rate_hz", 50.0)
        dp("dt_ms", 20)
        dp("driver_vel_factor", 1.3)       # F1: vmax driver = hệ số x đỉnh vận tốc quỹ đạo (traj_runner)
        dp("driver_acc_factor", 3.0)       # F1: gia tốc driver = hệ số x gia tốc bảng khớp (traj_runner)
        dp("timing", "moveit")             # moveit | quintic | scurve | fir | auto
        dp("quintic_max_ratio", 1.5)
        dp("fir_width_ms", 200)
        dp("fir_max_dev_deg", 0.5)
        dp("finger_joint", "right_joint")
        dp("finger_mimic", "left_joint")
        dp("gripper_map_us", [1500, 1800, 2300])
        dp("gripper_map_mm", [30.0, 25.0, 5.0])
        dp("gripper_time_ms", 400)
        dp("goal_tol_deg", 1.0)            # sai lệch cho phép J1..J6 khi kết thúc quỹ đạo
        dp("goal_tol_j7_deg", 2.5)         # J7 (servo, telemetry nhiễu ±1°)
        dp("settle_timeout_s", 0.4)        # chờ tối đa sau điểm cuối để vị trí đọc về kịp cập nhật
        dp("stale_s", 0.5)                 # telemetry cũ hơn mức này = mất liên lạc
        dp("j7_deadband_deg", 1.5)         # J7 đứng yên: chỉ cập nhật khi lệch quá mức nhiễu của servo
        dp("require_homed", True)          # robot thật: từ chối quỹ đạo khi chưa homing (robot ảo bỏ qua)

        p = lambda n: self.get_parameter(n).value                    # noqa: E731
        self.names = list(p("joint_names"))
        self.finger, self.mimic = p("finger_joint"), p("finger_mimic")
        mu = [float(x) for x in p("gripper_map_us")]
        mm = [float(x) for x in p("gripper_map_mm")]
        if len(mu) != len(mm) or len(mu) < 2:
            raise ValueError("gripper_map_us và gripper_map_mm phải cùng số phần tử (>= 2)")
        order = np.argsort(mu)
        self.map_us = np.array(mu)[order]                    # xung tăng dần
        self.map_m = np.array(mm)[order] / 1000.0            # độ mở mỗi ngón (m), giảm dần khi xung tăng
        self.fmin, self.fmax = float(self.map_m.min()), float(self.map_m.max())
        self.grip_ms = int(p("gripper_time_ms"))
        import traj_runner                                           # hai hệ số F1/FC của firmware chế độ 3
        traj_runner.DRIVER_VEL_FACTOR = float(p("driver_vel_factor"))
        traj_runner.DRIVER_ACC_FACTOR = float(p("driver_acc_factor"))
        sim = bool(p("sim"))
        self.sim = sim
        self.tol = [float(p("goal_tol_deg"))] * 6 + [float(p("goal_tol_j7_deg"))]
        self.settle_s = float(p("settle_timeout_s"))
        self.stale_s = float(p("stale_s"))
        self.require_homed = bool(p("require_homed")) and not sim
        self.j7_db = float(p("j7_deadband_deg"))
        self.j7_hold = None                  # góc J7 đang phát khi đứng yên (lọc nhiễu PRAD ±1°)

        try:
            self.br = RobotBridge(p("port"), int(p("baud")), sim=sim, dt=int(p("dt_ms")) / 1000.0,
                                  timing=str(p("timing")))
        except Exception as e:                                       # noqa: BLE001
            self.get_logger().fatal(f"không mở được cổng {p('port')}: {e}")
            raise
        self.br.quintic_max_ratio = float(p("quintic_max_ratio"))
        self.br.fir_width_s = int(p("fir_width_ms")) / 1000.0
        self.br.fir_max_dev_deg = float(p("fir_max_dev_deg"))
        self.cb = ReentrantCallbackGroup()

        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.pub_des = self.create_publisher(JointState, "~/desired_joint_states", 10)   # quỹ đạo MCU đang phát
        self.create_timer(1.0 / float(p("rate_hz")), self._publish, callback_group=self.cb)
        self.create_subscription(UInt16, "gripper_us", self._grip_topic, 10, callback_group=self.cb)
        self.create_service(Trigger, "robot/home", self._srv_home, callback_group=self.cb)
        self.create_service(Trigger, "robot/park", self._srv_park, callback_group=self.cb)
        self.create_service(Trigger, "robot/stop", self._srv_stop, callback_group=self.cb)
        self.arm_as = ActionServer(
            self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory",
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cb)
        self.grip_as = ActionServer(
            self, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory",
            execute_callback=self._execute_gripper, goal_callback=self._goal_gripper,
            cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cb)
        self._warned_no_tlm = False
        self._warned_stale = False
        self._t0 = time.time()
        self.get_logger().info(f"F1: vel x{traj_runner.DRIVER_VEL_FACTOR}, acc x{traj_runner.DRIVER_ACC_FACTOR}, "
                               f"dt {int(p('dt_ms'))} ms, timing {p('timing')}")
        self.get_logger().info(f"robot_bridge sẵn sàng ({'ROBOT ẢO' if sim else p('port')})")

    # ------------------------------------------------------------ đổi đơn vị gripper
    def us_to_m(self, us: int) -> float:
        """Xung servo -> độ mở mỗi ngón (m), nội suy từng đoạn theo bảng gripper_map."""
        return float(np.interp(us, self.map_us, self.map_m))

    def m_to_us(self, q: float) -> int:
        """Độ mở mỗi ngón (m) -> xung servo. Bảng giảm dần theo xung nên nội suy trên bảng đảo."""
        q = min(max(q, self.fmin), self.fmax)
        us = float(np.interp(q, self.map_m[::-1], self.map_us[::-1]))
        return int(round(min(max(us, US_MIN), US_MAX)))

    # ------------------------------------------------------------ /joint_states
    def _publish(self):
        s = self.br.state()
        if not s.stamp:
            if not self._warned_no_tlm and time.time() - self._t0 > 3.0:
                self.get_logger().warn("chưa nhận được telemetry: kiểm tra cổng UART / nguồn STM32")
                self._warned_no_tlm = True
            return
        if time.time() - s.stamp > 2 * self.stale_s:
            if not self._warned_stale:
                self.get_logger().error("MẤT telemetry từ MCU: kiểm tra cáp / nguồn STM32 (không phát /joint_states cũ)")
                self._warned_stale = True
            return
        if self._warned_stale:
            self.get_logger().info("telemetry đã trở lại")
            self._warned_stale = False
        g = self.us_to_m(s.gripper_us) if s.gripper_us else self.fmin
        q = list(s.position_deg)
        v = list(s.velocity_dps)
        # J7 (servo): vị trí đọc về nhiễu ±1° kể cả khi đứng yên, lớn hơn dung sai điểm xuất phát
        # của MoveIt (0.01 rad = 0.57°) -> Execute bị từ chối ngẫu nhiên. Khi không chạy quỹ đạo: giữ giá trị,
        # chỉ cập nhật khi lệch quá j7_deadband_deg. Khi đang chạy: dùng giá trị đọc về.
        if self.br.busy():
            self.j7_hold = None
        else:
            if self.j7_hold is None or abs(q[6] - self.j7_hold) > self.j7_db:
                self.j7_hold = q[6]
            q[6], v[6] = self.j7_hold, 0.0
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = self.names + [self.finger, self.mimic]
        m.position = [x * DEG for x in q] + [g, g]
        m.velocity = [x * DEG for x in v] + [0.0, 0.0]
        self.pub.publish(m)

    # ------------------------------------------------------------ services
    def _srv_home(self, _req, res):
        st, _ = self.br.home()
        res.success, res.message = st == "OK", f"homing: {st}"
        return res

    def _srv_park(self, _req, res):
        st, _ = self.br.link.home_seq("park")
        res.success, res.message = st == "OK", f"về 0: {st}"
        return res

    def _srv_stop(self, _req, res):
        self.br.cancel()
        res.success, res.message = True, "đã dừng"
        return res

    def _grip_topic(self, msg):
        st, _ = self.br.gripper(int(msg.data), self.grip_ms)
        if st != "OK":
            self.get_logger().warn(f"gripper {msg.data} µs: {st}")

    # ------------------------------------------------------------ arm: FollowJointTrajectory
    def _goal(self, goal):
        s = self.br.state()
        if not s.stamp or time.time() - s.stamp > self.stale_s:
            self.get_logger().error("từ chối goal: không có telemetry mới từ MCU")
            return GoalResponse.REJECT
        if self.require_homed and not s.homed:
            self.get_logger().error("từ chối goal: robot CHƯA HOMING (bật công tắc START hoặc gọi /robot/home)")
            return GoalResponse.REJECT
        if self.br.busy():
            self.get_logger().warn("đang chạy quỹ đạo khác: từ chối goal mới")
            return GoalResponse.REJECT
        missing = [n for n in self.names if n not in goal.trajectory.joint_names]
        if missing:
            self.get_logger().error(f"goal thiếu khớp {missing}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        tr = gh.request.trajectory
        idx = [tr.joint_names.index(n) for n in self.names]
        times, pos, vel, acc = [], [], [], []
        have_vel = all(len(pt.velocities) == len(tr.joint_names) for pt in tr.points)
        have_acc = have_vel and all(len(pt.accelerations) == len(tr.joint_names) for pt in tr.points)
        for pt in tr.points:
            times.append(pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9)
            pos.append([pt.positions[i] / DEG for i in idx])
            if have_vel:
                vel.append([pt.velocities[i] / DEG for i in idx])
            if have_acc:
                acc.append([pt.accelerations[i] / DEG for i in idx])
        res = FollowJointTrajectory.Result()
        if len(times) == 1:                                          # 1 điểm: thêm điểm hiện tại ở t = 0
            times, pos, vel, acc = [0.0, max(times[0], 0.5)], [self.br.state().position_deg, pos[0]], [], []
        elif not times:
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            gh.abort()
            return res
        if times[0] > 0.0:                                           # điểm đầu không ở t = 0
            times = [0.0] + times
            pos = [self.br.state().position_deg] + pos
            vel = ([[0.0] * len(self.names)] + vel) if vel else []
            acc = ([[0.0] * len(self.names)] + acc) if acc else []

        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = self.names

        def progress(t, _total):
            tt = self.br.last_traj
            des = None
            if tt is not None:                                       # điểm MCU vừa phát (để đo sai lệch bám)
                des = [float(np.interp(t, tt._t, tt._q[:, j])) * DEG for j in range(len(self.names))]
                d = JointState()
                d.header.stamp = self.get_clock().now().to_msg()
                d.name = self.names
                d.position = des
                self.pub_des.publish(d)
            s = self.br.state()
            fb.actual.positions = [q * DEG for q in s.position_deg]
            if des is not None:
                fb.desired.positions = des
                fb.error.positions = [a - b for a, b in zip(des, fb.actual.positions)]
            fb.actual.time_from_start.sec = int(t)
            fb.actual.time_from_start.nanosec = int((t - int(t)) * 1e9)
            gh.publish_feedback(fb)

        try:
            self.br.execute(times, pos, vel or None, acc or None, on_progress=progress, wait=False)
            self.get_logger().info(f"arm: {len(tr.points)} điểm, {times[-1]:.2f} s, {self.br.interp}")
        except Exception as e:                                       # noqa: BLE001
            self.get_logger().error(f"không chạy được quỹ đạo: {e}")
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            res.error_string = str(e)
            gh.abort()
            return res

        while self.br.result() is None:
            if gh.is_cancel_requested:
                self.br.cancel()
                self.br.wait(2.0)
                gh.canceled()
                res.error_string = "đã huỷ"
                return res
            time.sleep(0.02)

        ok, msg = self.br.result()
        res.error_string = msg
        if ok:
            err = self._settle(pos[-1])                              # đối chiếu vị trí thật với điểm cuối
            bad = [(self.names[j], e) for j, e in enumerate(err) if e > self.tol[j]]
            if bad:
                txt = ", ".join(f"{n} lệch {e:.2f}°" for n, e in bad)
                res.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                res.error_string = f"không tới đích: {txt}"
                gh.abort()
                self.get_logger().error(f"arm: {res.error_string}")
                return res
            self.j7_hold = pos[-1][6]                                # J7 đã tới đích: phát đúng góc đích
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            gh.succeed()
            self.get_logger().info(f"arm: xong - {msg.splitlines()[0]}; sai lệch cuối lớn nhất {max(err):.2f}°")
        else:
            res.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            gh.abort()
            self.get_logger().error(f"arm: lỗi - {msg}")
        return res

    def _settle(self, goal_deg):
        """Chờ tới khi vị trí đọc về nằm trong dung sai, tối đa settle_timeout_s.
        Lúc đang chạy quỹ đạo firmware chỉ đọc vị trí mỗi ~200 ms, nên ngay sau điểm cuối telemetry có thể còn cũ."""
        t_end = time.time() + self.settle_s
        while True:
            q = self.br.state().position_deg
            err = [abs(a - b) for a, b in zip(q, goal_deg)]
            if all(e <= tol for e, tol in zip(err, self.tol)) or time.time() >= t_end:
                return err
            time.sleep(0.02)

    # ------------------------------------------------------------ gripper: FollowJointTrajectory
    def _goal_gripper(self, goal):
        tr = goal.trajectory
        if self.finger not in tr.joint_names or not tr.points:
            self.get_logger().error(f"goal gripper phải có khớp {self.finger}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute_gripper(self, gh):
        tr = gh.request.trajectory
        i = tr.joint_names.index(self.finger)
        last = tr.points[-1]
        q = last.positions[i]
        dur = last.time_from_start.sec + last.time_from_start.nanosec * 1e-9
        t_ms = max(self.grip_ms, int(dur * 1000))
        us = self.m_to_us(q)
        res = FollowJointTrajectory.Result()
        st, _ = self.br.gripper(us, t_ms)
        if st != "OK":
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            res.error_string = f"servo gripper từ chối: {st}"
            gh.abort()
            return res
        self.get_logger().info(f"gripper: {self.finger} = {q * 1000:.1f} mm -> {us} µs, {t_ms} ms")
        t_end = time.time() + t_ms / 1000.0 + 0.1                    # servo không báo tới đích: chờ hết thời gian
        while time.time() < t_end:
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            time.sleep(0.02)
        res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        gh.succeed()
        return res

    def destroy_node(self):
        try:
            self.br.close()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = RobotBridgeNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
