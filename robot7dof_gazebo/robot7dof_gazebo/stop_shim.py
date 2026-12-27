"""Dịch vụ /robot/stop cho Gazebo. Trên robot thật, node cầu nối (bridge) cung cấp dịch vụ này để tầng giám sát
dừng robot ngay; trong Gazebo không có node cầu nối, nên node này thay thế: gửi cho arm_controller một quỹ đạo
một điểm giữ nguyên góc khớp hiện tại -> bộ điều khiển bỏ quỹ đạo đang chạy và đứng lại."""
import json

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = [f"joint{i}" for i in range(1, 8)]


class StopShim(Node):
    def __init__(self):
        super().__init__("stop_shim")
        self.q = None
        self.create_subscription(JointState, "/joint_states", self.on_js, 20)
        self.pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.pub_info = self.create_publisher(String, "/robot/info", 1)    # như bridge: báo cho bản sao số Unity
        # như bridge v0.32.1: stop = dừng và GIỮ (pick_place hỏi /robot/ready, thấy đang giữ thì kết thúc), halt = chỉ dừng.
        # Ở đây không chặn được bộ điều khiển của Gazebo nhận quỹ đạo mới, chỉ báo cho chương trình biết.
        self.held = ""
        self.create_timer(1.0, self.publish_info)
        self.create_subscription(Bool, "/robot/estop", self.on_estop, 10)          # như bridge: E-STOP từ Unity
        self.create_service(Trigger, "/robot/halt", self.on_stop)
        self.create_service(Trigger, "/robot/stop", self.on_user_stop)
        self.create_service(Trigger, "/robot/resume", self.on_resume)
        self.create_service(Trigger, "/robot/ready", self.on_ready)
        self.get_logger().info("sẵn sàng: /robot/stop -> giữ góc khớp hiện tại")

    def on_js(self, m):
        idx = {k: i for i, k in enumerate(m.name)}
        if all(j in idx for j in ARM):
            self.q = [m.position[idx[j]] for j in ARM]

    def publish_info(self):
        d = {"sim": True, "state": "SIM", "held": bool(self.held), "ready": not self.held, "why": self.held,
             "code": "STOPPED" if self.held else ""}
        self.pub_info.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def on_user_stop(self, req, res):
        self.held = "ĐÃ NHẬN LỆNH STOP (Gazebo): chạy lệnh mới, hoặc gọi /robot/resume"
        self.publish_info()                                      # màn hình biết ngay, không chờ nhịp 1 s
        return self.on_stop(req, res)

    def on_estop(self, msg):
        if msg.data and not self.held:
            self.on_user_stop(None, Trigger.Response())

    def on_resume(self, req, res):
        res.success, res.message = True, "đã bỏ giữ sau STOP" if self.held else "robot không bị giữ"
        self.held = ""
        self.publish_info()
        return res

    def on_ready(self, req, res):
        res.success, res.message = not self.held, self.held or "sẵn sàng"
        return res

    def on_stop(self, req, res):
        if self.q is None:
            res.success, res.message = False, "chưa có /joint_states"
            return res
        t = JointTrajectory()
        t.joint_names = ARM
        p = JointTrajectoryPoint()
        p.positions = list(self.q)
        p.velocities = [0.0] * 7
        p.time_from_start = Duration(sec=0, nanosec=50_000_000)
        t.points = [p]
        self.pub.publish(t)
        res.success, res.message = True, "đã giữ tại chỗ"
        return res


def main():
    rclpy.init()
    rclpy.spin(StopShim())
