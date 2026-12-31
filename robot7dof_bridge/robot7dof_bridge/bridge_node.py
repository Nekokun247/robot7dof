#!/usr/bin/env python3
"""
bridge_node.py - node ROS2 (Jazzy) nối MoveIt2 với robot thật (STM32) hoặc robot ảo (SimLink).

Thay thế ros2_control khi chạy robot thật: cung cấp ĐÚNG các tên mà MoveIt đang dùng ở chế độ mock,
nên moveit_controllers.yaml giữ nguyên.

  /joint_states                                (sensor_msgs/JointState, rad / m)  joint1..7 + right_joint, left_joint
  /robot_bridge/desired_joint_states           (sensor_msgs/JointState, rad)      điểm quỹ đạo MCU đang phát
  /arm_controller/follow_joint_trajectory      (control_msgs/FollowJointTrajectory) joint1..7
  /gripper_controller/follow_joint_trajectory  (control_msgs/FollowJointTrajectory) right_joint (m) -> xung servo
  /robot/estop                                 (std_msgs/Bool)   true = như dịch vụ /robot/stop. Dành cho Unity: ROS-TCP-Endpoint không
                                               chuyển được yêu cầu Trigger (rỗng), và topic thì gửi lặp lại được tới khi thấy "held"
  /gripper_us                                  (std_msgs/UInt16, µs 1500..2300)    lệnh gripper trực tiếp
  /robot/home, /robot/park, /robot/stop        (std_srvs/Trigger)
  /robot/stop         v0.32.1: dừng và GIỮ: từ chối mọi lệnh chuyển động tới khi /robot/resume, /robot/home, /robot/park, hoặc
                      người dùng chạy một chương trình mới (pick_place, move_pose tự gọi resume lúc bắt đầu)
  /robot/halt         chỉ dừng chuyển động đang chạy, không giữ: cho tầng giám sát vật cản (dừng rồi lập lại đường)
  /robot/ready        (std_srvs/Trigger)             v0.29: chạy được quỹ đạo không; message = vì sao không
  /robot/blackbox     (std_srvs/Trigger)             v0.30: tải hộp đen MCU (~5 s gần nhất) về ~/robot7dof_logs; sự cố thì tự tải
  /robot/servo_cmd    (sensor_msgs/JointState, rad)  giai đoạn 3: điểm đặt trực tuyến 100 Hz của online_exec; effort = [ack], xem servo_guard
  /robot/servo_state  (std_msgs/String JSON)         q_sent (sau tầng giám sát SSM), mode, lead bộ đệm MCU, ...
  /obstacles/json     (std_msgs/String JSON)         vật cản động cho tầng giám sát SSM (servo_guard.py)

Dấu thời gian (firmware >= v0.30): khi robot chạy, /joint_states mang thời điểm ĐO thật và 6 khớp được nội suy về cùng thời điểm đó;
/robot_bridge/desired_joint_states mang lúc MCU gửi điểm. Khi đứng yên: giờ phát, như trước.

Tham số:
  port (/dev/ttyUSB0), baud (460800 = pc_tool.DEFAULT_BAUD, firmware >= v0.24), sim (false), rate_hz (50), dt_ms (20)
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
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup  # noqa: E402
from rclpy.duration import Duration                                  # noqa: E402
from rclpy.executors import MultiThreadedExecutor                    # noqa: E402
from rclpy.node import Node                                          # noqa: E402

from control_msgs.action import FollowJointTrajectory               # noqa: E402
from sensor_msgs.msg import JointState                               # noqa: E402
from std_msgs.msg import Bool, String, UInt16                              # noqa: E402
from std_srvs.srv import Trigger                                     # noqa: E402

from robot_bridge import PATIENCE_S, RobotBridge                     # noqa: E402
from pc_tool import DEFAULT_BAUD, MR_J7, MR_NOT_HOMED, rc, reason_text   # noqa: E402

import json                                                          # noqa: E402
import threading                                                     # noqa: E402

from robot7dof_bridge.arm_const import BASE_XYZ_M                              # noqa: E402
from robot7dof_bridge.dyn_obstacles import ObstacleStore   # noqa: E402
from robot7dof_bridge.hmi_reason import block_code                              # noqa: E402
from robot7dof_bridge.safety import SSMConfig                                   # noqa: E402
from robot7dof_bridge.servo_guard import ServoGuard                             # noqa: E402

DEG = math.pi / 180.0
TRIM_DEG = 1.5            # °: góc đọc về vượt giới hạn khớp không quá mức này là nhiễu (servo J7 ±0.7°), không phải khớp đi quá


def trim_to_limits(q_deg):
    """Kéo góc đọc về vào trong giới hạn khớp khi nó chỉ vượt vì nhiễu. Khớp đứng ĐÚNG giới hạn mà số đọc nhích ra ngoài 0.1° thì MoveIt và phần kiểm
    va chạm đều coi trạng thái đang đứng là không hợp lệ: không lập được đường nào, không mở được kẹp, robot kẹt tới khi có người xoay tay
    (26/12/2026, J7 ở -125°). Vượt nhiều hơn TRIM_DEG thì để nguyên cho người dùng thấy."""
    return [min(max(x, lo), hi) if lo - TRIM_DEG <= x <= hi + TRIM_DEG else x for x, lo, hi in zip(q_deg, rc.QMIN_DEG, rc.QMAX_DEG)]
BRIDGE_REV = "v1.0.0"
NEED_FW = (0, 32, 0)
US_MIN, US_MAX = rc.GRIP_MIN_US, rc.GRIP_MAX_US                      # giới hạn gripper của firmware


INFO_STATE = ["UNKNOWN", "NO_DRIVER", "NOT_HOMED", "HOMING", "PARKING", "READY", "RUN"]     # cùng số với MgState (motion_gate.h)


def robot_info(s, sim: bool, busy: bool, stale_s: float, require_homed: bool, now=None) -> dict:
    """Trạng thái cho màn hình giám sát, CHỈ lấy từ telemetry đã nhận: không gửi gì xuống UART, không chờ.
    (/robot/ready đầy đủ hơn vì hỏi thêm MCU, nhưng có thể chờ tới gần 1 s nên không gọi định kỳ được.)"""
    now = time.time() if now is None else now
    out = {"sim": bool(sim), "state": "NO_TELEMETRY", "ready": False, "why": "", "code": "", "homed": False, "grip": 0, "gripper_us": 0}
    if not s.stamp or now - s.stamp > stale_s:
        out["why"], out["code"] = "không có telemetry mới từ MCU: kiểm tra cáp UART / nguồn STM32", "NO_TELEMETRY"
        return out
    raw = s.raw or {}
    ms, sysf = raw.get("motion_state", 0), raw.get("sys", 0)
    block = raw.get("motion_block", 0) if ms else 0
    if ms and ms < len(INFO_STATE):
        st = INFO_STATE[ms]
    elif sysf & 0x80:                                            # firmware < v0.29 không báo motion_state
        st = "PARKING"
    elif sysf & 0x20:
        st = "HOMING"
    else:
        st = "RUN" if busy else ("READY" if s.homed or not require_homed else "NOT_HOMED")
    if not s.homed and st == "NOT_HOMED":
        block = block or MR_NOT_HOMED
    j7_ok = bool((s.online >> 6) & 1)
    out.update(state=st, homed=bool(s.homed), grip=int(raw.get("grip_state", 0)), gripper_us=int(s.gripper_us or 0))
    if st == "READY" and not block and not j7_ok:
        block = MR_J7
    out["ready"] = st == "READY" and not block
    if not out["ready"] and block:
        out["why"], out["code"] = reason_text(block), block_code(block)
    return out


INFO_HOLD_S = 1.0


class InfoHold:
    """Chỉ đổi sang trạng thái LỖI khi lỗi kéo dài INFO_HOLD_S: một nhịp đọc hụt (J7, driver, gói telemetry) tự hết, v0.32 cũng
    chờ như vậy trước khi báo. Trạng thái không phải lỗi (homing, đang chạy, chưa homing...) và lệnh STOP (held) hiện ngay.
    Chỉ dùng cho hiển thị."""

    def __init__(self, hold_s: float = INFO_HOLD_S):
        self.hold_s, self.shown, self.t_bad = hold_s, None, None

    @staticmethod
    def is_fault(d):
        if d.get("held"):                                        # người dùng STOP: không phải nhịp đọc hụt, không được chờ
            return False
        return d["state"] in ("NO_TELEMETRY", "NO_DRIVER") or (d["state"] == "READY" and not d["ready"])

    def update(self, d, now):
        if not self.is_fault(d):
            self.t_bad = None
        else:
            self.t_bad = now if self.t_bad is None else self.t_bad
            if self.shown is not None and not self.is_fault(self.shown) and now - self.t_bad < self.hold_s:
                return self.shown
        self.shown = d
        return d


class RobotBridgeNode(Node):
    def __init__(self):
        super().__init__("robot_bridge")
        from rcl_interfaces.msg import ParameterDescriptor
        _dyn = ParameterDescriptor(dynamic_typing=True)
        # mọi tham số nhận cả số nguyên lẫn số thực (ghi "50" hay "50.0" trong bridge.yaml đều được); nơi dùng tự ép kiểu
        dp = lambda name, value: self.declare_parameter(name, value, _dyn)          # noqa: E731
        dp("port", "/dev/ttyUSB0")
        dp("baud", DEFAULT_BAUD)
        dp("sim", False)
        dp("joint_names", [f"joint{i}" for i in range(1, 8)])
        dp("rate_hz", 50.0)
        dp("dt_ms", 20)
        dp("driver_vel_factor", 1.3)       # F1: vmax driver = hệ số x đỉnh vận tốc quỹ đạo (traj_runner)
        dp("driver_acc_factor", 3.0)       # F1: gia tốc driver = hệ số x gia tốc bảng khớp (traj_runner)
        dp("driver_smooth", 0)             # v0.31: MCU làm mượt điểm (0 = tắt, 1..4)
        dp("driver_lead_pct", 0)           # v0.31: MCU gửi đích trước theo quãng hãm (0 = tắt, 100 = đúng quãng)
        dp("driver_acc_min_factor", 1.0)   # v0.31: sàn gia tốc F1 khi gửi đích trước, x bảng khớp
        dp("timing", "moveit")             # moveit | quintic | scurve | fir | auto
        dp("quintic_max_ratio", 1.5)
        dp("fir_width_ms", 200)
        dp("fir_max_dev_deg", 0.5)
        dp("finger_joint", "right_joint")
        dp("finger_mimic", "left_joint")
        dp("gripper_map_us", [1500, 1800, 2020, 2300])
        dp("gripper_map_mm", [30.0, 25.0, 14.0, 5.0])
        dp("gripper_time_ms", 400)
        dp("goal_tol_deg", 1.0)            # sai lệch cho phép J1..J6 khi kết thúc quỹ đạo
        dp("goal_tol_j7_deg", 2.5)         # J7 (servo, telemetry nhiễu ±1°)
        dp("settle_timeout_s", 1.0)        # chờ tối đa sau điểm cuối để vị trí vào dung sai (vào là đi tiếp ngay). v0.32: 0.4 -> 1.0
        dp("stale_s", 0.5)                 # telemetry cũ hơn mức này = mất liên lạc
        dp("j7_deadband_deg", 1.5)         # J7 đứng yên: chỉ cập nhật khi lệch quá mức nhiễu của servo
        dp("require_homed", True)          # robot thật: từ chối quỹ đạo khi chưa homing (robot ảo bỏ qua)
        # giai đoạn 3: điểm đặt trực tuyến + tầng giám sát SSM (ISO 10218-2:2025)
        dp("online_dt_ms", 10)
        dp("online_prefill", 2)
        dp("online_idle_s", 0.25)
        dp("handoff_keep_s", 0.1)         # chế độ lai (v0.22): giữ lại bao nhiêu giây quỹ đạo khi chuyển sang trực tuyến
        dp("scale_ramp_ms", 250)          # v0.23 TRAJ_SCALE: dốc 1000 <-> 0 ‰ của vùng chậm (0 = tắt hệ số thời gian)
        dp("scale_stop_ms", 100)          # v0.23: dốc khi chuyển giao kiểu dừng êm (gia tốc thật còn bị trần F1 của driver)
        dp("handoff_seamless_mode3", False)   # F1 của phiên = 1.3 x đỉnh quỹ đạo -> mặc định dừng êm thay vì nối
        dp("online_f1_acc_factor", 3.0)   # gia tốc F1 = hệ số × gia tốc bảng khớp (chỉ phiên trực tuyến)
        dp("online_f1_acc_dps2", 0.0)     # v0.31: > 0: gia tốc F1 chung (°/s²) cho J1..J6 thay cho hệ số trên
        dp("online_f1_vel_pct", 100.0)    # % vmax: tốc độ trần F1 của driver trong phiên trực tuyến (xem bridge.yaml)
        dp("ssm_enable", True)
        dp("ssm_T_r", 0.15)                # s: thời gian phản ứng toàn hệ (camera -> MCU); đo lại trên robot thật
        dp("ssm_a_stop", 0.5)              # m/s²: gia tốc dừng Descartes, như bridge.yaml (stop_test)
        dp("ssm_t_s0", 0.02)
        dp("ssm_Z_d", 0.010)
        dp("ssm_Z_r", 0.005)
        dp("ssm_v_reduced", 0.25)          # m/s (ISO 10218-1:2025 lớp I)
        dp("ssm_resume_s", 0.5)
        dp("ssm_entering_is_human", True)  # vật đi vào từ mép ảnh: hồ sơ người (K = 2 m/s, ISO 13855)
        dp("ssm_human_speed", 2.0)
        dp("ssm_a_brake", 4.0)             # rad/s²: giảm tốc khớp khi dừng bảo vệ
        dp("obstacles_topic", "/obstacles/json")
        dp("obstacles_stale_s", 0.5)
        dp("base_xyz_m", list(BASE_XYZ_M))   # world -> base_link (robot7dof_description: BASE_X/Y/Z)
        dp("base_yaw_deg", 0.0)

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
        traj_runner.DRIVER_LEAD_PCT = int(min(120, max(0, p("driver_lead_pct"))))
        traj_runner.DRIVER_SMOOTH = int(min(4, max(1 if traj_runner.DRIVER_LEAD_PCT else 0, p("driver_smooth"))))
        traj_runner.DRIVER_ACC_MIN_FACTOR = float(p("driver_acc_min_factor"))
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
        self.br.on_log = lambda m, bad: (self.get_logger().error if bad else self.get_logger().info)(m)
        self._last_stamp = 0.0
        self.br.quintic_max_ratio = float(p("quintic_max_ratio"))
        self.ho_keep = float(p("handoff_keep_s"))
        self.ho_seam3 = bool(p("handoff_seamless_mode3"))
        self.scale_ramp_ms = int(p("scale_ramp_ms"))
        self.br.fir_width_s = int(p("fir_width_ms")) / 1000.0
        self.br.fir_max_dev_deg = float(p("fir_max_dev_deg"))
        self.cb = ReentrantCallbackGroup()

        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.pub_des = self.create_publisher(JointState, "~/desired_joint_states", 10)   # quỹ đạo MCU đang phát
        self.create_timer(1.0 / float(p("rate_hz")), self._publish, callback_group=self.cb)
        self.create_subscription(UInt16, "gripper_us", self._grip_topic, 10, callback_group=self.cb)
        self.create_subscription(Bool, "robot/estop", self._estop_topic, 10, callback_group=self.cb)
        self.create_service(Trigger, "robot/home", self._srv_home, callback_group=self.cb)
        self.create_service(Trigger, "robot/park", self._srv_park, callback_group=self.cb)
        self.create_service(Trigger, "robot/stop", self._srv_stop, callback_group=self.cb)       # người dùng: dừng và GIỮ
        self.create_service(Trigger, "robot/resume", self._srv_resume, callback_group=self.cb)   # bỏ giữ (không chuyển động)
        self.create_service(Trigger, "robot/halt", self._srv_halt, callback_group=self.cb)       # phần mềm: chỉ dừng, không giữ
        self.create_service(Trigger, "robot/ready", self._srv_ready, callback_group=self.cb)
        self.create_service(Trigger, "robot/blackbox", self._srv_blackbox, callback_group=self.cb)
        self.create_service(Trigger, "robot/handoff", self._srv_handoff, callback_group=self.cb)
        # v0.23: chậm lại / dừng NGAY trên quỹ đạo nạp trước đang chạy (đường đi giữ nguyên) - JSON {"permille", "ramp_ms"}
        self.create_subscription(String, "robot/traj_scale", self._traj_scale, 10, callback_group=self.cb)
        self.arm_as = ActionServer(
            self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory",
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cb)
        self.grip_as = ActionServer(
            self, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory",
            execute_callback=self._execute_gripper, goal_callback=self._goal_gripper,
            cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cb)
        # bản sao số Unity: robot thật / ảo + trạng thái robot. Phát lặp 5 Hz vì ROS-TCP-Endpoint không nhận tin latched.
        self.info_hold = InfoHold()
        self.pub_info = self.create_publisher(String, "robot/info", 1)
        self.create_timer(0.2, self._publish_info, callback_group=self.cb)
        # ---- giai đoạn 3
        self.on_dt_ms, self.on_prefill = int(p("online_dt_ms")), int(p("online_prefill"))
        self.on_idle = float(p("online_idle_s"))
        self.on_f1 = float(p("online_f1_vel_pct"))
        self.on_f1_acc = float(p("online_f1_acc_factor"))
        self.on_f1_acc_abs = float(p("online_f1_acc_dps2"))
        cfg = SSMConfig(T_r=float(p("ssm_T_r")), a_stop=float(p("ssm_a_stop")), t_s0=float(p("ssm_t_s0")),
                        Z_d=float(p("ssm_Z_d")), Z_r=float(p("ssm_Z_r")), v_reduced=float(p("ssm_v_reduced")),
                        resume_s=float(p("ssm_resume_s")), entering_is_human=bool(p("ssm_entering_is_human")))
        cfg.human.v_fixed = float(p("ssm_human_speed"))
        bx = [float(v) for v in p("base_xyz_m")]
        yaw = math.radians(float(p("base_yaw_deg")))
        T_wb = np.eye(4)
        T_wb[:3, :3] = [[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]
        T_wb[:3, 3] = bx
        self.obs_store = ObstacleStore(stale_s=float(p("obstacles_stale_s")))
        self.guard = ServoGuard(cfg, self.obs_store, np.linalg.inv(T_wb), dt=self.on_dt_ms / 1000.0,
                                a_brake=self._guard_brake(), enable=bool(p("ssm_enable")))
        self._guard_lock = threading.Lock()
        self.pub_servo = self.create_publisher(String, "robot/servo_state", 10)
        # điểm đặt phải xử lý ĐÚNG THỨ TỰ: nhóm loại trừ (một luồng) + bỏ điểm cũ theo số thứ tự. Trước đây nhóm
        # Reentrant + 4 luồng: khi máy chậm, tin đến dồn cục và bị xử lý đảo thứ tự -> điểm nhảy lùi/tiến 2 bước,
        # MCU từ chối "nhảy quá xa", robot giật.
        self.create_subscription(JointState, "robot/servo_cmd", self._servo_cmd, 50,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self._last_seq = None
        self.create_subscription(String, str(p("obstacles_topic")), self._obstacles, 10, callback_group=self.cb)
        self._servo_err_t = 0.0
        self._warned_no_tlm = False
        self._warned_stale = False
        self._t0 = time.time()
        self.get_logger().info(f"F1: vel x{traj_runner.DRIVER_VEL_FACTOR}, acc x{traj_runner.DRIVER_ACC_FACTOR}, "
                               f"dt {int(p('dt_ms'))} ms, timing {p('timing')}")
        on = traj_runner.DRIVER_SMOOTH or traj_runner.DRIVER_LEAD_PCT
        self.get_logger().info(f"v0.31: làm mượt {traj_runner.DRIVER_SMOOTH}, gửi đích trước {traj_runner.DRIVER_LEAD_PCT} %, sàn gia tốc "
                               f"x{traj_runner.DRIVER_ACC_MIN_FACTOR}, trực tuyến "
                               + (f"{self.on_f1_acc_abs:.0f} °/s²" if self.on_f1_acc_abs > 0 else f"x{self.on_f1_acc}") + ("" if on else " (tắt)"))
        threading.Thread(target=self._report_fw, daemon=True).start()
        self.get_logger().info(f"robot_bridge sẵn sàng ({'ROBOT ẢO' if sim else p('port')})")

    def _report_fw(self):
        """In phiên bản firmware đang chạy trên MCU, để biết chắc đã nạp đúng bản."""
        if self.sim:
            return
        try:
            self.br.wait_state(10.0)
            st, m = self.br.link.motion_status()
            fw = m["fw"] if st == "OK" and m else "cũ hơn 0.29"
            ok = st == "OK" and m and tuple(int(x) for x in fw.split(".")) >= NEED_FW
            txt = f"firmware MCU {fw}, bridge {BRIDGE_REV}"
            if ok and fw != rc.FW_VERSION:                           # v0.33: git pull rồi mà quên nạp (hoặc ngược lại)
                self.get_logger().warn(f"{txt}; mã nguồn trên máy này là firmware {rc.FW_VERSION}: hãy nạp lại nếu muốn chạy bản mới")
            elif ok:
                self.get_logger().info(txt)
            else:
                self.get_logger().warn(txt + ": hãy nạp firmware mới, nếu không gói bị mất chỉ được cứu một phần")
        except Exception as e:                                       # noqa: BLE001 - chỉ để thông báo
            self.get_logger().warn(f"chưa đọc được phiên bản firmware: {e}")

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
        stamp, busy = time.time(), self.br.busy()
        q = list(s.position_deg)
        v = list(s.velocity_dps)
        if busy and s.meas_stamp and stamp - s.meas_stamp < 0.3:     # v0.30: vị trí + thời điểm ĐO, cả 6 khớp cùng lúc
            stamp, q = s.meas_stamp, list(s.meas_deg)
        stamp = max(stamp, self._last_stamp + 2e-6)                  # luôn tăng: TF bỏ các mẫu trùng / lùi thời gian
        self._last_stamp = stamp
        # J7 (servo): vị trí đọc về nhiễu ±1° kể cả khi đứng yên, lớn hơn dung sai điểm xuất phát
        # của MoveIt (0.01 rad = 0.57°) -> Execute bị từ chối ngẫu nhiên. Khi không chạy quỹ đạo: giữ giá trị,
        # chỉ cập nhật khi lệch quá j7_deadband_deg. Khi đang chạy: dùng giá trị đọc về.
        if busy:
            self.j7_hold = None
        else:
            if self.j7_hold is None or abs(q[6] - self.j7_hold) > self.j7_db:
                self.j7_hold = q[6]
            q[6], v[6] = self.j7_hold, 0.0
        m = JointState()
        m.header.stamp = self._ros_time(stamp)
        m.name = self.names + [self.finger, self.mimic]
        m.position = [x * DEG for x in trim_to_limits(q)] + [g, g]
        m.velocity = [x * DEG for x in v] + [0.0, 0.0]
        self.pub.publish(m)

    def _publish_info(self):
        d = robot_info(self.br.state(), self.sim, self.br.busy(), self.stale_s, self.require_homed)
        d["held"] = bool(self.br.hold)                               # v0.32.1: đang bị giữ sau STOP
        if self.br.hold:
            d.update(ready=False, why=self.br.hold, code="ESTOP" if d["code"] == "ESTOP" else "STOPPED")
        self.pub_info.publish(String(data=json.dumps(self.info_hold.update(d, time.monotonic()), ensure_ascii=False)))

    def _ros_time(self, t_pc: float):
        """time.time() -> dấu thời gian ROS (đúng cả khi đồng hồ ROS khác đồng hồ máy)"""
        return (self.get_clock().now() - Duration(seconds=max(0.0, time.time() - t_pc))).to_msg()

    # ------------------------------------------------------------ giai đoạn 3: điểm đặt trực tuyến
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _obstacles(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        why = self.obs_store.feed(data, self._now())
        if why:
            self.get_logger().warn(f"bỏ một tin vật cản: {why}", throttle_duration_sec=5.0)

    def _guard_brake(self):
        """rad/s²: tầng giám sát không được tính là hãm nhanh hơn mức driver làm được."""
        a = float(self.get_parameter("ssm_a_brake").value)
        return min(a, math.radians(self.on_f1_acc_abs)) if self.on_f1_acc_abs > 0 else a

    def _read_online_acc(self):
        """Mỗi phiên trực tuyến mới đọc lại gia tốc F1: đổi được bằng `ros2 param set /robot_bridge online_f1_acc_dps2 60.0`
        khi launch đang chạy. F1 là cấu hình của cả phiên nên không đổi giữa phiên."""
        v = float(self.get_parameter("online_f1_acc_dps2").value)
        v = 0.0 if v <= 0 else min(540.0, max(40.0, v))
        if v != self.on_f1_acc_abs:
            self.on_f1_acc_abs = v
            self.guard.a_brake = self._guard_brake()
            self.get_logger().info(f"phiên trực tuyến: gia tốc F1 {v:.0f} °/s²" if v else f"phiên trực tuyến: gia tốc F1 x{self.on_f1_acc}")

    def _servo_cmd(self, msg):
        try:
            idx = [list(msg.name).index(n) for n in self.names]
            q = np.array([msg.position[i] for i in idx], float)
        except (ValueError, IndexError):
            return
        try:
            seq = int(msg.header.frame_id)
        except ValueError:
            seq = None
        eff = list(msg.effort)                                     # [trạng thái mới nhất bộ điều khiển đã bù], xem servo_guard; trống: bên gửi không theo dõi
        ack = int(eff[0]) if len(eff) == 1 and math.isfinite(eff[0]) else None
        t = self._now()
        refuse = self.br.hold                                      # đã STOP: báo cho bộ điều khiển trực tuyến dừng hẳn
        if not refuse and not np.all(np.isfinite(q)) and not self.br.online_active():
            refuse = "điểm đặt có số không hợp lệ"                 # giữa phiên thì để tầng giám sát hãm êm
        if refuse:
            self.pub_servo.publish(String(data=json.dumps({"seq": msg.header.frame_id, "t": t, "q_sent": [float(x) for x in q], "ok": False,
                                                           "mode": "stop", "override": False, "lead": 0, "played": 0, "state": 0,
                                                           "under": 0, "err": refuse})))
            return
        with self._guard_lock:
            new_session = not self.br.online_active()
            if seq is not None and self._last_seq is not None and not new_session \
                    and 0 < self._last_seq - seq < 1_000_000:
                return                                             # điểm cũ đến muộn: bỏ
            self._last_seq = seq
            if new_session:
                self._read_online_acc()
                ad = self.br.adopt_pending()
                if ad is not None:                                 # tiếp quản quỹ đạo nạp trước: bắt đầu từ điểm cuối
                    dts = ad["dt_ms"] / 1000.0                     # MCU còn giữ, với vận tốc đang có
                    ql, qp = np.radians(ad["q_last"]), np.radians(ad["q_prev"])
                    self.guard.set_dt(dts)
                    self.guard.reset(ql, (ql - qp) / dts)
                else:
                    self.guard.set_dt(self.on_dt_ms / 1000.0)
                    self.guard.reset(q)                            # phiên mới: tầng giám sát bắt đầu từ điểm đầu
            try:
                q_out, info = self.guard.filter(q, t, seq, ack)
            except Exception as e:                             # noqa: BLE001 - tầng giám sát lỗi: giữ yên (an toàn)
                q_out = self.guard.hold()
                info = {"mode": "stop", "override": True, "err": str(e)}
                if time.time() - self._servo_err_t > 1.0:
                    self._servo_err_t = time.time()
                    self.get_logger().error(f"tầng giám sát lỗi ({e}): giữ yên robot")
            ok, why = self.br.servo_push(np.degrees(q_out), self.on_dt_ms, self.on_prefill, self.on_idle,
                                           self.on_f1, self.on_f1_acc, self.on_f1_acc_abs)
            if info.get("lost"):                                   # đang hãm; bộ điều khiển trực tuyến phải dừng và lập lại
                ok, why = False, info["lost"]
            if self.br.hold:                                       # STOP xen vào giữa: phiên vừa mở phải đóng ngay
                self.br.cancel()
                ok, why = False, self.br.hold
            # SLS trên MCU (firmware ≥ v0.21) khi có NGƯỜI trong tầm (hồ sơ người, ISO 13855): lớp chặn tốc độ thứ ba,
            # độc lập với PC. Vật cản thường thì không: robot cần tốc độ để lùi tránh.
            qd_out = [round(float(x), 5) for x in self.guard.qd] if info.get("override") else None
            va, mode = info.get("v_allow"), info.get("mode")
            if info.get("human") and mode == "stop":
                self.br.servo_vlim(5)
            elif info.get("human") and va is not None:
                self.br.servo_vlim(int(100 * min(1.0, max(va, 0.0) / max(self.guard.cfg.v_robot_max, 1e-6))))
            else:
                self.br.servo_vlim(100)
        st = self.br.servo_status()
        if not ok and time.time() - self._servo_err_t > 1.0:
            self._servo_err_t = time.time()
            self.get_logger().warn(f"điểm đặt trực tuyến bị bỏ: {why}")
        out = {"seq": msg.header.frame_id, "t": t, "q_sent": [round(float(x), 6) for x in q_out], "ok": bool(ok),
               "qd_sent": qd_out,
               "mode": info.get("mode"), "override": bool(info.get("override")), "v_allow": info.get("v_allow"),
               "d_min": info.get("d_min"), "stale": bool(info.get("stale", False)),
               "lead": st.get("lead", 0) + st.get("queued", 0),
               "played": st.get("played", 0), "state": st.get("state", 0), "under": st.get("underruns", 0), "err": why or st.get("err", "")}
        self.pub_servo.publish(String(data=json.dumps(out)))

    # ------------------------------------------------------------ services
    def _srv_home(self, _req, res):
        self.br.resume()                                             # người dùng ra lệnh rõ ràng: bỏ giữ sau STOP
        st, _ = self.br.home()
        res.success, res.message = st == "OK", f"homing: {st}"
        return res

    def _srv_park(self, _req, res):
        self.br.resume()
        st, _ = self.br.home("park")
        res.success, res.message = st == "OK", f"về 0: {st}"
        return res

    def _traj_scale(self, msg):
        try:
            d = json.loads(msg.data)
            pm = int(min(max(int(d.get("permille", 1000)), 0), 1000))
            ramp = int(d.get("ramp_ms", self.scale_ramp_ms))
        except (ValueError, TypeError, AttributeError):
            return
        if pm == 0:
            self._stop_ramp = (time.time(), ramp)                    # /robot/handoff ngay sau đó hãm tiếp theo đúng dốc này
        st, info = self.br.traj_scale(pm, ramp)
        if st == "ERR_UNKNOWN" and not getattr(self, "_scale_warned", False):
            self._scale_warned = True
            self.get_logger().warn("firmware chưa có TRAJ_SCALE (cần v0.23): bỏ qua lệnh chậm lại")
        elif st == "OK":
            self.get_logger().info(f"hệ số thời gian quỹ đạo -> {pm} ‰ (dốc {ramp} ms), đang {info.get('rate')} ‰",
                                   throttle_duration_sec=0.5)

    def _srv_handoff(self, _req, res):
        """Chế độ lai: chuyển quỹ đạo nạp trước đang chạy sang điều khiển trực tuyến (TRAJ_TRIM, firmware ≥ v0.22).
        message = JSON {seamless, dt_ms, kept, next_index, q_last°, q_prev°}."""
        seamless = self.ho_seam3
        ramp = (int(self.get_parameter("scale_stop_ms").value)     # đọc lại mỗi lần (đổi được lúc chạy; 0 = tắt)
                if int(self.get_parameter("scale_ramp_ms").value) > 0 else 0)
        t_stop, asked = getattr(self, "_stop_ramp", (0.0, 0))
        if ramp > 0 and time.time() - t_stop < 0.5:
            ramp = max(ramp, asked)
        ok, why, info = self.br.handoff(self.ho_keep, seamless, ramp)
        res.success = bool(ok)
        if ok:
            res.message = json.dumps(dict(seamless=seamless, dt_ms=info["dt_ms"], kept=info["kept"],
                                          next_index=info["next_index"], q_last=info["q_last"], q_prev=info["q_prev"],
                                          rate=info.get("rate", 1000)))
            self.get_logger().info(f"chuyển giao trực tuyến: giữ {info['kept']} điểm, "
                                   f"{'nối tiếp' if seamless else 'dừng êm'}")
        else:
            res.message = why
        return res

    def _srv_stop(self, _req, res):
        ok = self.br.user_stop()
        res.success = ok
        res.message = ("đã dừng và giữ robot; chạy lệnh mới hoặc gọi /robot/resume để cho chạy lại" if ok
                       else "MCU không xác nhận lệnh STOP: kiểm tra cáp UART (mọi lệnh chuyển động mới vẫn bị từ chối)")
        self.get_logger().warn(f"STOP: {res.message}")
        return res

    def _estop_topic(self, msg):
        """Unity gửi lặp lại tới khi thấy robot bị giữ: tin tới sau khi đã giữ thì bỏ qua."""
        if msg.data and not self.br.hold:
            ok = self.br.user_stop()
            self.get_logger().warn("E-STOP từ màn hình vận hành" + ("" if ok else ": MCU không xác nhận, kiểm tra cáp UART"))

    def _srv_halt(self, _req, res):
        ok = self.br.cancel()
        res.success, res.message = ok, "đã dừng" if ok else "MCU không xác nhận lệnh STOP: kiểm tra cáp UART"
        return res

    def _srv_resume(self, _req, res):
        was = self.br.resume()
        res.success, res.message = True, "đã bỏ giữ sau STOP" if was else "robot không bị giữ"
        if was:
            self.get_logger().info(res.message)
        return res

    def _srv_ready(self, _req, res):
        bad = self.br.ready_problem(self.stale_s, self.require_homed)
        res.success, res.message = bad is None, bad or "sẵn sàng"
        return res

    def _srv_blackbox(self, _req, res):
        if self.br.busy():
            res.success, res.message = False, "robot đang chạy: chờ xong rồi gọi lại"
            return res
        try:
            path, why = self.br.fetch_recorder(freeze=True)
            res.success, res.message = True, f"{why}: {path}"
        except Exception as e:                                       # noqa: BLE001
            res.success, res.message = False, str(e)
        return res

    def _grip_topic(self, msg):
        if self.br.hold:
            self.get_logger().warn(f"bỏ lệnh gripper: {self.br.hold}")
            return
        st, _ = self.br.gripper(int(msg.data), self.grip_ms)
        if st != "OK":
            self.get_logger().warn(f"gripper {msg.data} µs: {st}")

    # ------------------------------------------------------------ arm: FollowJointTrajectory
    def _goal(self, goal):
        bad = self.br.ready_problem(self.stale_s, self.require_homed)      # v0.29: cùng lý do với /robot/ready
        if bad:
            self.get_logger().error(f"từ chối goal: {bad}")
            return GoalResponse.REJECT
        t_end = time.time() + PATIENCE_S                             # v0.32: quỹ đạo trước có thể đang đóng (vừa bị dừng)
        while self.br.busy() and time.time() < t_end:
            time.sleep(0.02)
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

        last_cmd = [0.0]

        def progress(t, _total):
            tt = self.br.last_traj
            des = None
            stamp = time.time()
            s = self.br.state()
            if tt is not None and s.cmd_stamp and s.raw.get("traj"):     # v0.30: điểm MCU vừa gửi và ĐÚNG lúc nó gửi
                if s.traj_state not in (2, 3):                       # quỹ đạo mới chưa phát: "played" còn là của quỹ đạo TRƯỚC, ghép với
                    return                                           # đường mới thì ra một điểm sai hàng chục độ (như _trk_samples)
                t, stamp = min(max(s.raw["traj"]["played"] - 1, 0) * self.br.dt, tt.duration), s.cmd_stamp
            if tt is not None:                                       # điểm MCU vừa phát (để đo sai lệch bám)
                des = [float(np.interp(t, tt._t, tt._q[:, j])) * DEG for j in range(len(self.names))]
                d = JointState()
                d.header.stamp = self._ros_time(stamp)
                d.name = self.names
                d.position = des
                if stamp > last_cmd[0]:                              # telemetry chưa có điểm mới: không phát lại
                    last_cmd[0] = stamp
                    self.pub_des.publish(d)
            fb.actual.positions = [q * DEG for q in s.position_deg]
            if des is not None:
                fb.desired.positions = des
                fb.error.positions = [a - b for a, b in zip(des, fb.actual.positions)]
            fb.actual.time_from_start.sec = int(t)
            fb.actual.time_from_start.nanosec = int((t - int(t)) * 1e9)
            gh.publish_feedback(fb)

        try:
            if self.br.hold:                                         # STOP tới giữa lúc nhận goal và lúc chạy
                raise RuntimeError(self.br.hold)
            self.br.execute(times, pos, vel or None, acc or None, on_progress=progress, wait=False)
            if self.br.hold:                                         # ... hoặc đúng lúc đang mở quỹ đạo
                self.br.cancel()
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
        lost = self.br.servo_problem("j7")                           # v0.28: J7 chết giữa chừng thì MCU tự dừng quỹ đạo
        if lost:
            ok, msg = False, lost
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
        bad = self.br.hold or self.br.servo_problem("gripper")
        if bad:
            self.get_logger().error(f"từ chối goal gripper: {bad}")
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
        st, _ = ("STOP", b"") if self.br.hold else self.br.gripper(us, t_ms)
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
        if self.br.hold:                                             # đang chạy thì bị STOP: chưa chắc đã kẹp / nhả xong
            res.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            res.error_string = self.br.hold
            gh.abort()
            return res
        ok, why = self.br.gripper_result()                           # v0.28: xác nhận bằng vị trí đọc về
        if not ok:
            res.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            res.error_string = why
            self.get_logger().error(f"gripper: {why}")
            gh.abort()
            return res
        self.get_logger().info(f"gripper: {why}")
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
