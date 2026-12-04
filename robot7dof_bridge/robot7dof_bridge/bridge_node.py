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
  finger_min, finger_max (0.0, 0.025 m)   - giới hạn right_joint trong URDF
  gripper_us_at_min, gripper_us_at_max    - xung servo khi right_joint = finger_min / finger_max
                                            (mặc định: 0 mm = 2300 µs = đóng hết, 25 mm = 1500 µs = mở như lúc khởi động;
                                             khớp SRDF: gripper_close = 0, gripper_open = 0.025)
  gripper_time_ms (400)                   - thời gian đóng/mở tối thiểu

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
        dp("finger_joint", "right_joint")
        dp("finger_mimic", "left_joint")
        dp("finger_min", 0.0)
        dp("finger_max", 0.025)
        dp("gripper_us_at_min", 2300)
        dp("gripper_us_at_max", 1500)
        dp("gripper_time_ms", 400)

        p = lambda n: self.get_parameter(n).value                    # noqa: E731
        self.names = list(p("joint_names"))
        self.finger, self.mimic = p("finger_joint"), p("finger_mimic")
        self.fmin, self.fmax = float(p("finger_min")), float(p("finger_max"))
        self.us_min, self.us_max = int(p("gripper_us_at_min")), int(p("gripper_us_at_max"))
        self.grip_ms = int(p("gripper_time_ms"))
        sim = bool(p("sim"))

        try:
            self.br = RobotBridge(p("port"), int(p("baud")), sim=sim, dt=int(p("dt_ms")) / 1000.0)
        except Exception as e:                                       # noqa: BLE001
            self.get_logger().fatal(f"không mở được cổng {p('port')}: {e}")
            raise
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
        self._t0 = time.time()
        self.get_logger().info(f"robot_bridge sẵn sàng ({'ROBOT ẢO' if sim else p('port')})")

    # ------------------------------------------------------------ đổi đơn vị gripper
    def us_to_m(self, us: int) -> float:
        if self.us_max == self.us_min:
            return self.fmin
        r = (us - self.us_min) / (self.us_max - self.us_min)
        return self.fmin + min(max(r, 0.0), 1.0) * (self.fmax - self.fmin)

    def m_to_us(self, q: float) -> int:
        r = (q - self.fmin) / (self.fmax - self.fmin)
        us = self.us_min + min(max(r, 0.0), 1.0) * (self.us_max - self.us_min)
        return int(round(min(max(us, US_MIN), US_MAX)))

    # ------------------------------------------------------------ /joint_states
    def _publish(self):
        s = self.br.state()
        if not s.stamp:
            if not self._warned_no_tlm and time.time() - self._t0 > 3.0:
                self.get_logger().warn("chưa nhận được telemetry: kiểm tra cổng UART / nguồn STM32")
                self._warned_no_tlm = True
            return
        g = self.us_to_m(s.gripper_us) if s.gripper_us else self.fmin
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = self.names + [self.finger, self.mimic]
        m.position = [q * DEG for q in s.position_deg] + [g, g]
        m.velocity = [v * DEG for v in s.velocity_dps] + [0.0, 0.0]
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
        times, pos, vel = [], [], []
        have_vel = all(len(pt.velocities) == len(tr.joint_names) for pt in tr.points)
        for pt in tr.points:
            times.append(pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9)
            pos.append([pt.positions[i] / DEG for i in idx])
            if have_vel:
                vel.append([pt.velocities[i] / DEG for i in idx])
        res = FollowJointTrajectory.Result()
        if len(times) == 1:                                          # 1 điểm: thêm điểm hiện tại ở t = 0
            times, pos, vel = [0.0, max(times[0], 0.5)], [self.br.state().position_deg, pos[0]], []
        elif not times:
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            gh.abort()
            return res
        if times[0] > 0.0:                                           # điểm đầu không ở t = 0
            times = [0.0] + times
            pos = [self.br.state().position_deg] + pos
            vel = ([[0.0] * len(self.names)] + vel) if vel else []

        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = self.names

        def progress(t, _total):
            tt = self.br.last_traj
            if tt is not None:                                       # điểm MCU vừa phát (để đo sai lệch bám)
                d = JointState()
                d.header.stamp = self.get_clock().now().to_msg()
                d.name = self.names
                d.position = [float(np.interp(t, tt._t, tt._q[:, j])) * DEG for j in range(len(self.names))]
                self.pub_des.publish(d)
            s = self.br.state()
            fb.actual.positions = [q * DEG for q in s.position_deg]
            fb.actual.time_from_start.sec = int(t)
            fb.actual.time_from_start.nanosec = int((t - int(t)) * 1e9)
            gh.publish_feedback(fb)

        self.get_logger().info(f"arm: {len(tr.points)} điểm, {times[-1]:.2f} s")
        try:
            self.br.execute(times, pos, vel or None, on_progress=progress, wait=False)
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
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            gh.succeed()
            self.get_logger().info(f"arm: xong - {msg.splitlines()[0]}")
        else:
            res.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            gh.abort()
            self.get_logger().error(f"arm: lỗi - {msg}")
        return res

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
