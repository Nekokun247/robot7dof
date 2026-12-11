"""Hỗ trợ gắp trong Gazebo: vật đang "gắn vào tay" trong Planning Scene thì model cùng tên trong Gazebo đi theo tay.

Lý do: tay kẹp điều khiển vị trí + vật lý tiếp xúc ODE/DART của Gazebo thường làm vật trượt khỏi hai ngón
(ma sát điểm, ngón xuyên vào vật). Mô phỏng ở đây để kiểm chứng TRÁNH VẬT CẢN, nên khi pick_place gắn vật
(bước "gắn vật vào tay") node này đặt tư thế model theo tool_link ở `rate` Hz; khi pick_place tháo vật, node
thả ra và vật rơi tự do vài mm xuống chỗ thả. Tắt bằng: gazebo.launch.py grasp_assist:=false.
"""
import threading

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Pose
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from tf2_ros import Buffer, TransformListener

from robot7dof_bridge.scene import FRAME, SceneClient


def mat(p, q):
    x, y, z, w = q
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, p
    return t


def quat(r):
    w = np.sqrt(max(1e-12, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    return ((r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w), w)


def pose_mat(p):
    return mat((p.position.x, p.position.y, p.position.z),
               (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))


class GraspAssist(Node):
    def __init__(self):
        super().__init__("grasp_assist")
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("world", "workcell")
        self.world = self.get_parameter("world").value
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.scene = SceneClient("grasp_assist_scene")
        self.lock = threading.Lock()
        self.held = {}                       # id -> (link, T_link_obj)
        self.cli = self.create_client(SetEntityPose, f"/world/{self.world}/set_pose")   # cầu nối ros_gz_bridge
        self.pending = None
        self.create_timer(0.2, self.poll)
        self.create_timer(1.0 / self.get_parameter("rate").value, self.follow)
        self.get_logger().info("hỗ trợ gắp: vật gắn vào tay trong Planning Scene sẽ đi theo tool_link trong Gazebo")

    def poll(self):
        try:
            att = self.scene.attached_objects()
        except (RuntimeError, TimeoutError):
            return
        held = {}
        for oid, a in att.items():
            o = a.object
            t = pose_mat(o.pose)
            if o.primitive_poses:
                t = t @ pose_mat(o.primitive_poses[0])
            held[oid] = (o.header.frame_id or a.link_name, t)
        with self.lock:
            for k in held.keys() - self.held.keys():
                self.get_logger().info(f"giữ '{k}' theo {held[k][0]}")
            for k in self.held.keys() - held.keys():
                self.get_logger().info(f"thả '{k}'")
            self.held = held

    def follow(self):
        with self.lock:
            items = list(self.held.items())
        if not items or (self.pending is not None and not self.pending.done()):
            return
        for oid, (link, t_lo) in items:
            try:
                tf = self.buf.lookup_transform(FRAME, link, rclpy.time.Time())
            except Exception:                    # noqa: BLE001 - TF chưa có: bỏ qua chu kỳ này
                continue
            tr, q = tf.transform.translation, tf.transform.rotation
            t = mat((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w)) @ t_lo
            req = SetEntityPose.Request()
            req.entity = Entity(name=oid, type=Entity.MODEL)
            p = Pose()
            p.position.x, p.position.y, p.position.z = (float(v) for v in t[:3, 3])
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in quat(t[:3, :3]))
            req.pose = p
            self.pending = self.cli.call_async(req)


def main():
    rclpy.init()
    n = GraspAssist()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    ex.add_node(n.scene)
    ex.spin()
