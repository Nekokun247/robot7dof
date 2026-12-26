#!/usr/bin/env python3
"""
scene - quản lý vật cản / vật gắp trong Planning Scene của MoveIt. Đơn vị mm và độ, hệ world.

  ros2 run robot7dof_bridge scene load [--file scene.yaml]   nạp bàn, vật cản, vật gắp từ file
  ros2 run robot7dof_bridge scene list                       liệt kê đối tượng hiện có (kể cả vật đang cầm)
  ros2 run robot7dof_bridge scene move wall 300 60 75 [yaw]  dời một đối tượng (vật cản bán tĩnh)
  ros2 run robot7dof_bridge scene add box2 box 60 60 100  250 120 50   thêm hộp: id, kích thước, tâm
  ros2 run robot7dof_bridge scene remove wall                xoá một đối tượng
  ros2 run robot7dof_bridge scene clear                      xoá hết (kể cả vật đang cầm)

File mặc định: <share>/robot7dof_bridge/config/scene.yaml
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, AllowedCollisionMatrix, AttachedCollisionObject, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

FRAME = "world"


def default_scene_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("robot7dof_bridge"), "config", "scene.yaml")
    except Exception:                                               # noqa: BLE001
        return os.path.join(os.path.dirname(__file__), "..", "config", "scene.yaml")


def load_yaml(path=None):
    with open(path or default_scene_file(), encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def yaw_quat(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return 0.0, 0.0, math.sin(h), math.cos(h)


def rpy_quat(rpy_deg):
    """[roll, pitch, yaw] (độ, quy ước URDF R = Rz·Ry·Rx) -> quaternion (x, y, z, w)."""
    r, p, y = (math.radians(v) / 2 for v in rpy_deg)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def make_object(oid, kind, size_mm, pos_mm, yaw_deg=0.0, op=CollisionObject.ADD, rpy_deg=None):
    """Hộp: size = [x, y, z]; trụ: size = [cao, bán kính] (mm), trục trụ theo z của hình.
    rpy_deg = [roll, pitch, yaw] (độ): xoay tự do (vật cản nghiêng); bỏ trống = chỉ xoay yaw_deg quanh trục đứng."""
    co = CollisionObject()
    co.header.frame_id = FRAME
    co.id = oid
    sp = SolidPrimitive()
    if kind == "box":
        sp.type = SolidPrimitive.BOX
        sp.dimensions = [v / 1000.0 for v in size_mm[:3]]
    elif kind == "cylinder":
        sp.type = SolidPrimitive.CYLINDER
        sp.dimensions = [size_mm[0] / 1000.0, size_mm[1] / 1000.0]
    else:
        raise ValueError(f"kiểu '{kind}' chưa hỗ trợ (box, cylinder)")
    p = Pose()
    p.position.x, p.position.y, p.position.z = (v / 1000.0 for v in pos_mm[:3])
    q = rpy_quat(rpy_deg) if rpy_deg is not None else yaw_quat(yaw_deg)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
    co.primitives = [sp]
    co.primitive_poses = [p]
    co.operation = op
    return co


def objects_from_yaml(cfg):
    out = []
    if cfg.get("table"):
        t = cfg["table"]
        out.append(make_object("table", "box", t["size"], t["position"], t.get("yaw", 0)))
    for o in (cfg.get("obstacles") or []) + (cfg.get("objects") or []):
        out.append(make_object(o["id"], o.get("type", "box"), o["size"], o["position"], o.get("yaw", 0),
                               rpy_deg=o.get("rpy")))
    return out


RESEND_S = 2.0          # s: xem SceneClient._call


def held_acm(acm, oid, touch=None):
    """Ma trận va chạm có thêm hàng cho vật đang cầm (touch = các khâu được chạm vật; None = bỏ hàng của vật). Không có hàng này thì MoveIt KHÔNG
    kiểm vật cầm với khung camera, vì SRDF tắt mặc định mọi cặp của cam_frame: OMPL thuần có thể vung vật qua khung (26/12/2026)."""
    keep = [i for i, n in enumerate(acm.entry_names) if n != oid]
    out = AllowedCollisionMatrix(entry_names=[acm.entry_names[i] for i in keep],
                                 default_entry_names=acm.default_entry_names, default_entry_values=acm.default_entry_values)
    rows = [[bool(acm.entry_values[i].enabled[j]) for j in keep] for i in keep]
    if touch is not None:
        row = [n in touch for n in out.entry_names]
        rows = [r + [x] for r, x in zip(rows, row)] + [row + [True]]
        out.entry_names = list(out.entry_names) + [oid]
    out.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
    return out


class SceneClient(Node):
    def __init__(self, name="scene"):
        super().__init__(name)
        self.apply_cli = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.get_cli = self.create_client(GetPlanningScene, "get_planning_scene")
        self.standalone = False              # True: tự spin (lệnh scene); False: đã có executor ở luồng khác

    def _call(self, cli, req, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("không thấy move_group (chạy robot.launch.py trước)")
        fut = cli.call_async(req)
        t_end = time.time() + timeout
        # Câu trả lời đầu tiên có thể rơi khi hai bên vừa thấy nhau (client bật lên và hỏi ngay): lệnh ĐỌC thì hỏi lại sau 2 s. Lệnh sửa cảnh
        # không gửi lại, vì lần đầu có thể đã được thực hiện. Trước 26/12/2026 pick_place có lúc thoát ngay lúc khởi động vì chuyện này.
        t_again = time.time() + RESEND_S if cli is self.get_cli else float("inf")
        while not fut.done():
            if time.time() > t_again:
                cli.remove_pending_request(fut)
                fut, t_again = cli.call_async(req), time.time() + RESEND_S
            if time.time() > t_end:
                raise TimeoutError("move_group không trả lời")
            if self.standalone:                                     # node tự spin khi dùng một mình
                rclpy.spin_once(self, timeout_sec=0.02)
            else:
                time.sleep(0.01)
        return fut.result()

    def apply(self, world_objects=(), attached=(), acm=None):
        ps = PlanningScene()
        ps.is_diff = True
        ps.robot_state.is_diff = True
        ps.world.collision_objects = list(world_objects)
        ps.robot_state.attached_collision_objects = list(attached)
        if acm is not None:
            ps.allowed_collision_matrix = acm
        req = ApplyPlanningScene.Request()
        req.scene = ps
        if not self._call(self.apply_cli, req).success:
            raise RuntimeError("move_group từ chối thay đổi Planning Scene")

    def acm(self):
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        return self._call(self.get_cli, req).scene.allowed_collision_matrix

    def get(self):
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                      | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                      | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        return self._call(self.get_cli, req).scene

    def load(self, objs):
        """Nạp cảnh = THAY: xoá các vật đang có trong world mà file không còn, rồi thêm/cập nhật vật trong file.
        Vật trong file mà đang gắn vào tay (lần chạy trước dừng giữa chừng) được tháo ra trước. Trả về id đã xoá."""
        keep = {o.id for o in objs}
        for k in self.attached_objects():
            if k in keep:
                self.detach(k)
        gone = [k for k in self.world_objects() if k not in keep]
        rm = []
        for k in gone:
            c = CollisionObject(id=k, operation=CollisionObject.REMOVE)
            c.header.frame_id = FRAME
            rm.append(c)
        self.apply(list(rm) + list(objs))
        return gone

    def world_objects(self):
        return {o.id: o for o in self.get().world.collision_objects}

    def attached_objects(self):
        return {a.object.id: a for a in self.get().robot_state.attached_collision_objects}

    # ---- gắn / tháo vật vào tay
    def attach(self, oid, link="tool_link", touch=("tool_link", "right_link", "left_link", "link7"),
               co=None, pose_in_link=None):
        """Gắn vật vào tay. Mặc định MoveIt giữ nguyên pose của vật trong world.
        co + pose_in_link (geometry_msgs/Pose của hình trong hệ `link`): gắn với pose chỉ định."""
        a = AttachedCollisionObject()
        a.link_name = link
        a.object.id = oid
        a.object.operation = CollisionObject.ADD                   # vật đã có trong world -> chuyển sang tay
        if co is not None and pose_in_link is not None:
            a.object.header.frame_id = link
            a.object.primitives = [co.primitives[0]]
            a.object.primitive_poses = [pose_in_link]
        else:
            a.object.header.frame_id = FRAME                       # MoveIt chuyển bản trong world (cùng id) sang tay
        a.touch_links = list(touch)
        self.apply(attached=[a], acm=held_acm(self.acm(), oid, touch))

    def detach(self, oid, link="tool_link"):
        a = AttachedCollisionObject()
        a.link_name = link
        a.object.id = oid
        a.object.operation = CollisionObject.REMOVE                # tháo khỏi tay, MoveIt đặt lại vào world
        self.apply(attached=[a], acm=held_acm(self.acm(), oid))


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def _qrot(q, v):
    x, y, z, w = _qmul(_qmul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def obj_pose_mm(co):
    """Tâm (mm) và yaw (độ) của hình đầu tiên trong hệ world = pose đối tượng ∘ pose của hình."""
    op, oq = co.pose.position, co.pose.orientation
    q0 = (oq.x, oq.y, oq.z, oq.w)
    if q0 == (0.0, 0.0, 0.0, 0.0):
        q0 = (0.0, 0.0, 0.0, 1.0)
    pp = co.primitive_poses[0] if co.primitive_poses else Pose()
    q1 = (pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w)
    if q1 == (0.0, 0.0, 0.0, 0.0):
        q1 = (0.0, 0.0, 0.0, 1.0)
    d = _qrot(q0, (pp.position.x, pp.position.y, pp.position.z))
    q = _qmul(q0, q1)
    yaw = math.degrees(math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)))
    return [(op.x + d[0]) * 1000, (op.y + d[1]) * 1000, (op.z + d[2]) * 1000], yaw


def describe(co):
    pos, yaw = obj_pose_mm(co)
    sp = co.primitives[0] if co.primitives else None
    dims = [round(d * 1000, 1) for d in sp.dimensions] if sp else []
    kind = {SolidPrimitive.BOX: "box", SolidPrimitive.CYLINDER: "cylinder"}.get(sp.type, "?") if sp else "mesh"
    return f"{co.id:<10} {kind:<8} kích thước {dims} mm   tâm ({pos[0]:.0f}, {pos[1]:.0f}, {pos[2]:.0f}) mm   yaw {yaw:.0f}°"


def main():
    ap = argparse.ArgumentParser(prog="scene")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("load")
    s.add_argument("--file", default=None)
    sub.add_parser("list")
    sub.add_parser("clear")
    s = sub.add_parser("remove")
    s.add_argument("id")
    s = sub.add_parser("move")
    s.add_argument("id")
    s.add_argument("xyz", type=float, nargs=3)
    s.add_argument("yaw", type=float, nargs="?", default=None)
    s = sub.add_parser("add")
    s.add_argument("id")
    s.add_argument("kind", choices=["box", "cylinder"])
    s.add_argument("vals", type=float, nargs="+", help="box: sx sy sz x y z [yaw]; cylinder: cao bán_kính x y z")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    n = SceneClient()
    n.standalone = True
    try:
        if a.cmd == "load":
            cfg = load_yaml(a.file)
            objs = objects_from_yaml(cfg)
            gone = n.load(objs)
            if gone:
                print(f"đã xoá khỏi cảnh (không còn trong file): {', '.join(gone)}")
            print(f"đã nạp {len(objs)} đối tượng từ {a.file or default_scene_file()}")
            for o in objs:
                print("  " + describe(o))
        elif a.cmd == "list":
            w, att = n.world_objects(), n.attached_objects()
            for o in w.values():
                print("  " + describe(o))
            for k, at in att.items():
                print(f"  {k:<10} ĐANG CẦM (gắn vào {at.link_name})")
            if not w and not att:
                print("  (trống)")
        elif a.cmd == "clear":
            att = n.attached_objects()
            for k in att:
                n.detach(k)
            rm = [CollisionObject(id=k, operation=CollisionObject.REMOVE) for k in n.world_objects()]
            for c in rm:
                c.header.frame_id = FRAME
            n.apply(rm)
            print(f"đã xoá {len(rm)} đối tượng")
        elif a.cmd == "remove":
            c = CollisionObject(id=a.id, operation=CollisionObject.REMOVE)
            c.header.frame_id = FRAME
            n.apply([c])
            print(f"đã xoá {a.id}")
        elif a.cmd == "move":
            w = n.world_objects()
            if a.id not in w:
                print(f"không có '{a.id}' trong world (vật đang cầm thì không dời được)")
                return 1
            co = w[a.id]
            if not co.primitives:
                print(f"'{a.id}' là mesh: chỉ dời được hộp / trụ")
                return 1
            _, yaw0 = obj_pose_mm(co)
            sp = co.primitives[0]
            kind = "box" if sp.type == SolidPrimitive.BOX else "cylinder"
            dims = [d * 1000 for d in sp.dimensions]
            n.apply([make_object(a.id, kind, dims, a.xyz, yaw0 if a.yaw is None else a.yaw)])
            print(f"đã dời {a.id} tới ({a.xyz[0]:.0f}, {a.xyz[1]:.0f}, {a.xyz[2]:.0f}) mm")
        elif a.cmd == "add":
            v = a.vals
            if a.kind == "box" and len(v) in (6, 7):
                n.apply([make_object(a.id, "box", v[:3], v[3:6], v[6] if len(v) == 7 else 0)])
            elif a.kind == "cylinder" and len(v) == 5:
                n.apply([make_object(a.id, "cylinder", v[:2], v[2:5])])
            else:
                print("box: sx sy sz x y z [yaw] ; cylinder: cao bán_kính x y z  (mm)")
                return 2
            print(f"đã thêm {a.id}")
        return 0
    except (RuntimeError, TimeoutError, OSError) as e:
        print(f"lỗi: {e}")
        return 1
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
