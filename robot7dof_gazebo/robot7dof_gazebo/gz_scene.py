"""Sắp đặt cảnh trong Gazebo (vật cản được scene_sync tự đưa sang Planning Scene).

  ros2 run robot7dof_gazebo gz_scene spawn S01_tuong_chan        # đặt vật cản + vật của một kịch bản có sẵn
  ros2 run robot7dof_gazebo gz_scene spawn --file ~/canh.yaml
  ros2 run robot7dof_gazebo gz_scene add box 50 50 150 380 310    # hộp 50×50×150 mm, tâm đáy tại (380, 310)
  ros2 run robot7dof_gazebo gz_scene add cylinder 250 20 470 340 --id cot1 --yaw 0
  ros2 run robot7dof_gazebo gz_scene move wall 450 300 [yaw]     # dời vật cản (hoặc kéo bằng chuột trong Gazebo)
  ros2 run robot7dof_gazebo gz_scene remove wall
  ros2 run robot7dof_gazebo gz_scene clear                       # xoá mọi vật cản và vật (giữ khung camera)
  ros2 run robot7dof_gazebo gz_scene list
  ros2 run robot7dof_gazebo gz_scene save ~/canh_moi.yaml --base S01_tuong_chan
      # ghi bố trí HIỆN TẠI trong Gazebo thành file kịch bản: vật cản lấy từ Gazebo, phần vật/chỗ thả/tham số gắp
      # lấy từ --base (vị trí vật cũng lấy từ Gazebo). Chạy: pick_place --file ~/canh_moi.yaml
Toạ độ: mm, hệ world của dự án (gốc ở góc ván, mặt ván z = 0). Với add/move, x y là tâm ĐÁY, vật đứng trên ván.
"""
import argparse
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Pose
from rclpy.node import Node
from robot7dof_bridge.scene import default_scene_file, load_yaml
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity

from robot7dof_gazebo.gzpose import PoseSource
from robot7dof_gazebo.shapes import decode, encode, model_sdf, models_from_scene

WORLD = "workcell"
KEEP = ("cam_",)                          # khung camera: không xoá bằng clear


def make_pose(pos_mm, yaw_deg):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (v / 1000 for v in pos_mm)
    p.orientation.z, p.orientation.w = math.sin(math.radians(yaw_deg) / 2), math.cos(math.radians(yaw_deg) / 2)
    return p


class Gz(Node):
    def __init__(self, world=WORLD):
        super().__init__("gz_scene")
        w = f"/world/{world}"
        self.spawn_cli = self.create_client(SpawnEntity, f"{w}/create")
        self.del_cli = self.create_client(DeleteEntity, f"{w}/remove")
        self.pose_cli = self.create_client(SetEntityPose, f"{w}/set_pose")
        self.src = PoseSource(world, lambda s: None)

    def call(self, cli, req, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"không thấy dịch vụ {cli.srv_name} (chạy gazebo.launch.py trước)")
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            raise TimeoutError(cli.srv_name)
        return fut.result()

    def models(self, wait=3.0):
        """tên -> (x, y, z [m], yaw [độ]) của mọi model đang có (ảnh chụp mới nhất)."""
        snap = self.src.wait(wait)
        newest = max((v[7] for v in snap.values()), default=0)
        return {k: (v[0], v[1], v[2], quat_yaw(*v[3:7])) for k, v in snap.items() if newest - v[7] < 0.5}

    def spawn(self, name, kind, size, pos, yaw=0.0, static=True, rgba=(0.25, 0.75, 0.25, 1)):
        req = SpawnEntity.Request()
        # Cầu nối luôn gửi trường pose của EntityFactory (mặc định 0) và Gazebo lấy nó thay cho <pose> trong SDF,
        # nên phải điền tư thế ở cả hai chỗ.
        req.entity_factory = EntityFactory(name=name, sdf=model_sdf(name, kind, size, pos, yaw, static, rgba),
                                           allow_renaming=False, pose=make_pose(pos, yaw))
        ok = self.call(self.spawn_cli, req).success
        print(("đã thêm " if ok else "KHÔNG thêm được ") + name)
        return ok

    def remove(self, name):
        req = DeleteEntity.Request()
        req.entity = Entity(name=name, type=Entity.MODEL)
        ok = self.call(self.del_cli, req).success
        print(("đã xoá " if ok else "KHÔNG xoá được ") + name)
        return ok

    def set_pose(self, name, pos_mm, yaw_deg):
        req = SetEntityPose.Request()
        req.entity = Entity(name=name, type=Entity.MODEL)
        req.pose = make_pose(pos_mm, yaw_deg)
        return self.call(self.pose_cli, req).success


def find(models, oid):
    """Tên model trong Gazebo ứng với id (vật cản mã hoá kích thước, hoặc vật để gắp giữ nguyên tên)."""
    if oid in models:
        return oid
    for n in models:
        d = decode(n)
        if d and d[0] == oid:
            return n
    return None


def quat_yaw(x, y, z, w):
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def object_ids():
    """Tên các vật để gắp từng xuất hiện trong mọi kịch bản (model động, không mã hoá kích thước)."""
    ids = {"cube"}
    d = os.path.join(os.path.dirname(default_scene_file()), "scenes")
    for f in os.listdir(d) if os.path.isdir(d) else []:
        if f.endswith(".yaml"):
            try:
                ids |= {o["id"] for o in (load_yaml(os.path.join(d, f)).get("objects") or [])}
            except Exception:
                pass
    return ids


def scene_path(name):
    if os.path.exists(name):
        return name
    d = os.path.join(os.path.dirname(default_scene_file()), "scenes")
    p = os.path.join(d, name if name.endswith(".yaml") else name + ".yaml")
    if not os.path.exists(p):
        raise FileNotFoundError(f"không có kịch bản {name} trong {d}")
    return p


def main():
    ap = argparse.ArgumentParser(prog="gz_scene")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("spawn")
    s.add_argument("scene", nargs="?")
    s.add_argument("--file")
    s.add_argument("--keep", action="store_true", help="không xoá cảnh cũ trước khi đặt")
    s = sub.add_parser("add")
    s.add_argument("kind", choices=["box", "cylinder"])
    s.add_argument("vals", type=float, nargs="+", help="box: sx sy sz x y ; cylinder: cao r x y")
    s.add_argument("--id", default=None)
    s.add_argument("--yaw", type=float, default=0.0)
    s = sub.add_parser("move")
    s.add_argument("id")
    s.add_argument("x", type=float)
    s.add_argument("y", type=float)
    s.add_argument("yaw", type=float, nargs="?", default=None)
    s = sub.add_parser("remove")
    s.add_argument("id")
    sub.add_parser("clear")
    sub.add_parser("list")
    s = sub.add_parser("save")
    s.add_argument("out")
    s.add_argument("--base", default=None, help="kịch bản lấy phần vật / chỗ thả / tham số gắp")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    g = Gz()
    try:
        if a.cmd in ("spawn", "clear"):
            ms = g.models()
            if a.cmd == "clear" or not a.keep:
                objs = object_ids()
                for n in ms:
                    if (decode(n) or n in objs) and not n.startswith(KEEP):
                        g.remove(n)
                time.sleep(1.0)                                 # để model vừa xoá hết xuất hiện trong pose/info
            if a.cmd == "spawn":
                cfg = load_yaml(a.file or scene_path(a.scene))
                have = set(g.models(1.0))
                for name, kind, size, pos, yaw, static, rgba in models_from_scene(cfg):
                    if name in have:                            # khung camera (cam_*) đã có sẵn trong world
                        continue
                    if not static:
                        pos = [pos[0], pos[1], pos[2] + 2]      # vật gắp: thả từ cao 2 mm để không lún vào ván
                    g.spawn(name, kind, size, pos, yaw, static, rgba)
        elif a.cmd == "add":
            if a.kind == "box":
                sx, sy, sz, x, y = a.vals[:5]
                size, z = [sx, sy, sz], sz / 2
            else:
                h, r, x, y = a.vals[:4]
                size, z = [h, r], h / 2
            ms = g.models(0.5)
            oid = a.id or next(f"obs{i}" for i in range(1, 1000) if not find(ms, f"obs{i}"))
            g.spawn(encode(oid, a.kind, size), a.kind, size, [x, y, z], a.yaw, True, (0.91, 0.25, 0.24, 1))
            print(f"id trong Planning Scene: {oid}")
        elif a.cmd in ("move", "remove"):
            ms = g.models()
            n = find(ms, a.id)
            if n is None:
                raise SystemExit(f"không thấy {a.id} trong Gazebo")
            if a.cmd == "remove":
                g.remove(n)
            else:
                x, y, z, yaw0 = ms[n]
                yaw = yaw0 if a.yaw is None else a.yaw
                ok = g.set_pose(n, [a.x, a.y, z * 1000], yaw)
                print(("đã dời " if ok else "KHÔNG dời được ") + n)
        elif a.cmd == "list":
            ms = g.models()
            objs = object_ids()
            for n, (x, y, z, yaw) in sorted(ms.items()):
                d = decode(n)
                if d is None and n not in objs:
                    continue
                kind = d[1] if d else "vật gắp"
                size = d[2] if d else ""
                print(f"{(d[0] if d else n):<14} {kind:<9} {size!s:<20} tâm ({x * 1000:.0f}, {y * 1000:.0f}, "
                      f"{z * 1000:.0f}) mm  yaw {yaw:.0f}°")
        elif a.cmd == "save":
            ms = g.models()
            base = load_yaml(scene_path(a.base)) if a.base else {}
            obs = []
            for n, (x, y, z, yaw) in sorted(ms.items()):
                d = decode(n)
                if d is None:
                    continue
                obs.append({"id": d[0], "type": d[1], "size": [round(v, 1) for v in d[2]],
                            "position": [round(x * 1000, 1), round(y * 1000, 1), round(z * 1000, 1)],
                            "yaw": round(yaw, 1)})
            out = {"obstacles": obs}
            objs = []
            for o in base.get("objects") or []:
                o = dict(o)
                n = find(ms, o["id"])
                if n:                                             # vật đã bị dời trong Gazebo: lấy vị trí mới
                    x, y, _, yaw = ms[n]
                    o["position"] = [round(x * 1000, 1), round(y * 1000, 1), round(o["position"][2], 1)]
                    o["yaw"] = round(yaw, 1)
                objs.append(o)
            if objs:
                out["objects"] = objs
            for k in ("places", "pick"):
                if k in base:
                    out[k] = base[k]
            with open(os.path.expanduser(a.out), "w") as f:
                f.write(f"# Lưu từ Gazebo lúc {time.strftime('%d/%m/%Y %H:%M')}; mm và độ, hệ world; position = tâm hình\n")
                yaml.safe_dump(out, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
            print(f"đã ghi {a.out}: {len(obs)} vật cản" + (f", {len(objs)} vật" if objs else "")
                  + ("" if a.base else " (thiếu objects/places/pick: thêm --base <kịch bản>)"))
        code = 0
    except (RuntimeError, TimeoutError, FileNotFoundError, OSError, KeyError) as e:
        print(f"LỖI: {e}")
        code = 1
    except SystemExit as e:
        print(e)
        code = 1
    finally:
        g.src.close()
        g.destroy_node()
        rclpy.shutdown()
        sys.stdout.flush()
        os._exit(code)       # tránh lỗi khi Python huỷ node gz-transport lúc thoát (segfault vô hại)
