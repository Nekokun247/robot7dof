"""Đồng bộ vật cản Gazebo -> Planning Scene của MoveIt.

Đọc tư thế mọi model (kèm tên) từ /world/<world>/pose/info qua gzpose.PoseSource. Model có tên dạng
<id>__b_<x>_<y>_<z> hoặc <id>__c_<cao>_<r> (xem shapes.py) được đưa vào Planning Scene với id = <id>:
  - model mới xuất hiện (thêm bằng gz_scene add, hoặc kịch bản)  -> thêm vào Planning Scene
  - model bị kéo / xoay trong giao diện Gazebo (lệch > tol)         -> cập nhật tư thế
  - model bị xoá khỏi Gazebo                                       -> xoá khỏi Planning Scene
Mỗi lần cập nhật là một thay đổi Planning Scene, nên tầng giám sát bán tĩnh của pick_place phản ứng như với
camera thật. Cứ check_s giây, node so lại với Planning Scene và thêm lại vật bị mất (ví dụ sau `scene clear`).
"""
import math
import threading
import time

import rclpy
from moveit_msgs.msg import CollisionObject
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from robot7dof_bridge.scene import FRAME, SceneClient, make_object

from robot7dof_gazebo.gzpose import PoseSource
from robot7dof_gazebo.shapes import decode


def rpy_from_quat(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


class SceneSync(Node):
    def __init__(self):
        super().__init__("scene_sync")
        self.declare_parameter("period", 0.1)
        self.declare_parameter("tol_mm", 1.0)
        self.declare_parameter("tol_deg", 0.5)
        self.declare_parameter("missing_s", 1.5)
        self.declare_parameter("check_s", 2.0)
        self.declare_parameter("world", "workcell")
        p = lambda k: self.get_parameter(k).value
        self.tol_mm, self.tol_deg, self.missing_s = p("tol_mm"), p("tol_deg"), p("missing_s")
        self.lock = threading.Lock()
        self.seen = {}            # id -> (kind, size, pos_mm, rpy_deg, t_last)
        self.sent = {}            # id -> (kind, size, pos_mm, rpy_deg) đã gửi vào Planning Scene
        self.src = PoseSource(p("world"), self.get_logger().info)
        self.scene = SceneClient("scene_sync_client")
        self.create_timer(p("period"), self.tick)
        self.create_timer(p("check_s"), self.recheck)
        self.get_logger().info("đồng bộ vật cản Gazebo -> Planning Scene (tên model <id>__b_x_y_z / <id>__c_h_r)")

    def poll(self):
        for name, (x, y, z, qx, qy, qz, qw, t) in self.src.snapshot().items():
            d = decode(name)
            if d is None:
                continue
            oid, kind, size = d
            self.seen[oid] = (kind, size, [x * 1000, y * 1000, z * 1000], rpy_from_quat(qx, qy, qz, qw), t)

    def _changed(self, a, b):
        if a[0] != b[0] or a[1] != b[1]:
            return True
        if max(abs(u - v) for u, v in zip(a[2], b[2])) > self.tol_mm:
            return True
        return max(abs((u - v + 180) % 360 - 180) for u, v in zip(a[3], b[3])) > self.tol_deg

    def _co(self, oid, kind, size, pos, rpy):
        tilt = abs(rpy[0]) > 0.5 or abs(rpy[1]) > 0.5
        return make_object(oid, kind, size, pos, rpy[2], rpy_deg=rpy if tilt else None)

    def tick(self):
        now = time.time()
        ops, log = [], []
        with self.lock:
            self.poll()
            for oid, (kind, size, pos, rpy, t) in list(self.seen.items()):
                if now - t > self.missing_s:
                    del self.seen[oid]
                    continue
                cur = (kind, size, pos, rpy)
                if oid not in self.sent or self._changed(cur, self.sent[oid]):
                    ops.append(self._co(oid, kind, size, pos, rpy))
                    log.append(f"{'thêm' if oid not in self.sent else 'dời'} {oid} ({pos[0]:.0f}, {pos[1]:.0f}, "
                               f"{pos[2]:.0f}) yaw {rpy[2]:.0f}°")
                    self.sent[oid] = cur
            for oid in [k for k in self.sent if k not in self.seen]:
                c = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
                c.header.frame_id = FRAME
                ops.append(c)
                log.append(f"xoá {oid}")
                del self.sent[oid]
        if ops:
            try:
                self.scene.apply(ops)
                for s in log:
                    self.get_logger().info(s)
            except Exception as e:                      # move_group chưa lên: thử lại ở lần sau
                self.get_logger().warn(f"chưa cập nhật được Planning Scene: {e}", throttle_duration_sec=5.0)
                with self.lock:
                    self.sent.clear()

    def recheck(self):
        """Thêm lại vật có trong Gazebo mà Planning Scene không còn (bị `scene clear` / pick_place nạp cảnh xoá)."""
        try:
            have = set(self.scene.world_objects()) | set(self.scene.attached_objects())
        except Exception:
            return
        with self.lock:
            for oid in [k for k in self.sent if k not in have]:
                del self.sent[oid]                       # tick kế tiếp sẽ thêm lại


def main():
    rclpy.init()
    n = SceneSync()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(n)
    ex.add_node(n.scene)
    ex.spin()
