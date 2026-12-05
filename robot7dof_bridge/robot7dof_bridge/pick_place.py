#!/usr/bin/env python3
"""
pick_place - gắp một vật và thả vào chỗ đặt, tránh mọi vật cản trong Planning Scene.

  ros2 run robot7dof_bridge pick_place                       # vật 'cube' -> chỗ 'place_a' (theo scene.yaml)
  ros2 run robot7dof_bridge pick_place --object cube --place place_a
  ros2 run robot7dof_bridge pick_place --place-xy 250 200    # thả tại (250, 200) mm hệ world
  ros2 run robot7dof_bridge pick_place --no-load             # không nạp lại scene.yaml (giữ scene hiện tại,
                                                             #   ví dụ vật cản đã dời / vật do camera đưa vào)
  ros2 run robot7dof_bridge pick_place --step                # dừng chờ Enter trước mỗi bước (chạy thử lần đầu)

Vị trí và kích thước vật lấy từ Planning Scene (không phải từ file), nên vật cản bán tĩnh hoặc vật do
camera cập nhật (Giai đoạn 5) đều được dùng đúng vị trí mới nhất.

Trình tự (tool chĩa thẳng xuống, kẹp theo cạnh hẹp của vật):
  1 mở gripper          2 tới điểm chờ phía trên vật (OMPL, tránh vật cản)
  3 hạ thẳng            4 gắn vật vào tay (attach)         5 đóng gripper
  6 nhấc thẳng          7 mang tới điểm chờ phía trên chỗ thả (OMPL, tránh vật cản cùng với vật đang cầm)
  8 hạ thẳng            9 mở gripper                       10 tháo vật khỏi tay (detach)
  11 rút thẳng lên      12 về home
"""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time

import numpy as np
import rclpy
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.executors import MultiThreadedExecutor
from shape_msgs.msg import SolidPrimitive

from robot7dof_bridge.move_pose import ARM_JOINTS, ERR, MovePose, fmt, rpy_to_mat
from robot7dof_bridge.scene import SceneClient, load_yaml, obj_pose_mm, objects_from_yaml

FRAME = "world"
FINGER = "right_joint"
DEF_PICK = dict(approach=80, grasp_depth=25, lift=80, squeeze=4, open=25, speed=0.3, speed_slow=0.1)
FINGER_MIN_MM, FINGER_MAX_MM = 5.0, 30.0   # mỗi ngón: đóng hết 5 mm (khe 10), mở hết 30 mm (khe 60)


class Fail(Exception):
    pass


class PickPlace:
    def __init__(self, mp: MovePose, sc: SceneClient, cfg: dict, step: bool):
        self.mp, self.sc, self.step = mp, sc, step
        self.p = {**DEF_PICK, **(cfg.get("pick") or {})}
        self.cfg = cfg
        self.n = 0

    def say(self, msg):
        self.n += 1
        print(f"\n[{self.n}] {msg}")
        if self.step:
            input("    Enter để chạy bước này (Ctrl+C để dừng) ...")

    def check(self, code, what):
        if code != MoveItErrorCodes.SUCCESS:
            raise Fail(f"{what}: {ERR.get(code, code)}")

    # ------------------------------------------------ động tác
    def gripper(self, mm):
        q = max(FINGER_MIN_MM, min(mm, FINGER_MAX_MM)) / 1000.0
        self.check(self.mp.go_joints([q], 0.5, False, group="gripper", joints=[FINGER], replan=False, tol=1e-4),
                   f"gripper {mm:.1f} mm")

    def move_to(self, p_mm, R, speed):
        """Tới tư thế (OMPL, tránh vật cản). Thử cả hướng yaw và yaw+180° (gripper đối xứng)."""
        p = np.asarray(p_mm, float) / 1000.0
        cand = [R, R @ rpy_to_mat(0, 0, math.pi)]                   # quay 180° quanh trục tool
        q = None
        for Rc in cand:
            q = self.mp.solve_ik(FRAME, p, Rc)
            if q is not None:
                break
        if q is None:
            raise Fail(f"không có nghiệm IK tại ({p_mm[0]:.0f}, {p_mm[1]:.0f}, {p_mm[2]:.0f}) mm "
                       "(ngoài tầm với, giới hạn khớp hoặc va chạm)")
        self.check(self.mp.go_joints(q, speed, False), "di chuyển")

    def straight(self, dz_mm, speed):
        """Đi thẳng theo trục z của world, giữ nguyên hướng tool."""
        p0, R0 = self.mp.pose(FRAME)
        p = p0 + np.array([0.0, 0.0, dz_mm / 1000.0])
        self.check(self.mp.go_cartesian(FRAME, p, R0, speed, False), f"đi thẳng {dz_mm:+.0f} mm")

    # ------------------------------------------------ chương trình
    def run(self, obj_id, place_xy_yaw):
        P = self.p
        world = self.sc.world_objects()
        if obj_id not in world:
            raise Fail(f"không có vật '{obj_id}' trong Planning Scene (scene list để xem)")
        co = world[obj_id]
        sp = co.primitives[0]
        if sp.type != SolidPrimitive.BOX:
            raise Fail("bản này chỉ gắp vật hình hộp")
        sx, sy, sz = (d * 1000 for d in sp.dimensions)
        c, yaw = obj_pose_mm(co)
        # kẹp theo cạnh hẹp: tool y (hướng đóng ngón) dọc cạnh nhỏ hơn
        width = min(sx, sy)
        g_yaw = yaw if sy <= sx else yaw + 90.0
        gap_open = 2 * min(P["open"], FINGER_MAX_MM)
        if width > gap_open - 8:
            raise Fail(f"vật rộng {width:.0f} mm, khe gripper khi mở chỉ {gap_open:.0f} mm "
                       f"(cần dư 4 mm mỗi bên; tăng pick.open tới 30 = khe 60 mm)")
        if width / 2 - P["squeeze"] < FINGER_MIN_MM:
            print(f"  cảnh báo: vật rộng {width:.0f} mm gần mức đóng hết của gripper (khe 10 mm): lực kẹp nhỏ")
        top = c[2] + sz / 2
        bottom = c[2] - sz / 2
        depth = min(P["grasp_depth"], sz - 5, 40)                   # thân gripper cách đầu ngón 47 mm
        R_pick = rpy_to_mat(math.pi, 0.0, math.radians(g_yaw))
        print(f"vật '{obj_id}': tâm ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm, {sx:.0f}x{sy:.0f}x{sz:.0f} mm, "
              f"yaw {yaw:.0f}°; kẹp cạnh {width:.0f} mm, đầu ngón sâu {depth:.0f} mm")

        px, py, pyaw = place_xy_yaw
        R_place = rpy_to_mat(math.pi, 0.0, math.radians(pyaw + (g_yaw - yaw)))
        z_grasp = top - depth                                       # tool_link = đầu ngón
        z_place = (z_grasp - bottom) + 2.0                          # đáy vật cách mặt bàn 2 mm khi nhả

        self.say(f"mở gripper ({P['open']} mm)")
        self.gripper(P["open"])
        self.say(f"tới điểm chờ phía trên vật, cao {P['approach']} mm (OMPL, tránh vật cản)")
        self.move_to([c[0], c[1], top + P["approach"]], R_pick, P["speed"])
        self.say("hạ thẳng xuống vật")
        self.straight(-(top + P["approach"] - z_grasp), P["speed_slow"])
        self.say(f"gắn '{obj_id}' vào tay")
        self.sc.attach(obj_id)
        close_mm = max(FINGER_MIN_MM, width / 2 - P["squeeze"])
        self.say(f"đóng gripper ({close_mm:.1f} mm, vật rộng {width:.0f} mm)")
        self.gripper(close_mm)
        self.say(f"nhấc thẳng {P['lift']} mm")
        self.straight(P["lift"], P["speed_slow"])
        self.say(f"mang vật tới phía trên chỗ thả ({px:.0f}, {py:.0f}) mm (OMPL, tránh vật cản cùng vật)")
        self.move_to([px, py, z_place + P["approach"]], R_place, P["speed"])
        self.say("hạ thẳng xuống chỗ thả")
        self.straight(-P["approach"], P["speed_slow"])
        self.say("mở gripper")
        self.gripper(P["open"])
        self.say(f"tháo '{obj_id}' khỏi tay (vật ở lại chỗ thả)")
        self.sc.detach(obj_id)
        self.say(f"rút thẳng lên {P['approach']} mm")
        self.straight(P["approach"], P["speed_slow"])
        self.say("về home")
        self.check(self.mp.go_joints([0.0] * len(ARM_JOINTS), P["speed"], False), "về home")
        p1, R1 = self.mp.pose(FRAME)
        print(f"\nXONG. tool ({FRAME}): {fmt(p1, R1)}")


def main():
    ap = argparse.ArgumentParser(prog="pick_place")
    ap.add_argument("--file", default=None, help="scene.yaml (mặc định trong package)")
    ap.add_argument("--object", default=None, help="id vật (mặc định: vật đầu tiên trong objects)")
    ap.add_argument("--place", default=None, help="tên chỗ thả trong places (mặc định: chỗ đầu tiên)")
    ap.add_argument("--place-xy", type=float, nargs="+", metavar="x y [yaw]", help="chỗ thả (mm, độ), hệ world")
    ap.add_argument("--no-load", action="store_true", help="không nạp lại scene.yaml")
    ap.add_argument("--step", action="store_true", help="chờ Enter trước mỗi bước")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    cfg = load_yaml(a.file)
    obj = a.object or ((cfg.get("objects") or [{}])[0].get("id"))
    if a.place_xy:
        place = (a.place_xy + [0.0, 0.0])[:3] if len(a.place_xy) >= 2 else None
    else:
        places = cfg.get("places") or {}
        name = a.place or (next(iter(places)) if places else None)
        place = (list(places.get(name, [])) + [0.0, 0.0, 0.0])[:3] if name in places else None
    if not obj or place is None:
        print("thiếu vật (--object) hoặc chỗ thả (--place / --place-xy)")
        return 2

    rclpy.init()
    mp, sc = MovePose(), SceneClient("pick_place_scene")
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(mp)
    ex.add_node(sc)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if not a.no_load:
            if obj in sc.attached_objects():
                sc.detach(obj)
            sc.apply(objects_from_yaml(cfg))
            print(f"đã nạp scene ({len(objects_from_yaml(cfg))} đối tượng)")
        mp.current_state()
        PickPlace(mp, sc, cfg, a.step).run(obj, place)
        return 0
    except Fail as e:
        print(f"\nDỪNG: {e}")
        return 1
    except (RuntimeError, TimeoutError) as e:
        print(f"\nlỗi: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nđã huỷ (robot dừng ở bước hiện tại; vật có thể vẫn đang gắn vào tay: scene list)")
        return 1
    finally:
        ex.shutdown()
        th.join(timeout=2.0)
        mp.destroy_node()
        sc.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
