#!/usr/bin/env python3
"""
pick_place - gắp vật và thả vào chỗ đặt, tránh vật cản tĩnh/bán tĩnh/động (Giai đoạn 6, Phần F - v4).

Chế độ tĩnh (scene.yaml):
  ros2 run robot7dof_bridge pick_place
  ros2 run robot7dof_bridge pick_place --object cube --place place_a

Chế độ thị giác YOLO-seg (/targets/json, Phần F):
  ros2 run robot7dof_bridge pick_place --from-yolo --scene R01_ban_trong --target-size 28 28 92 --max-tilt 15   # thả ở places của kịch bản: (175, 25)
  ros2 run robot7dof_bridge pick_place --from-yolo --scene R01_ban_trong --target-size 28 28 92 --max-tilt 15 --loop --place-xy 300 60 --place-offset 0 45   # nhiều vật, nhiều ô thả

Các phần của chương trình:
  pick_place.py        trình tự gắp – thả (_run), đoạn thẳng, dòng lệnh
  pick_access.py       chấm điểm, chọn tư thế, lập trước ở luồng nền
  grasp_candidates.py  sinh các hướng gắp và thả
  pick_vision.py       gắp theo YOLO, xác nhận từ màn hình, trạng thái nhiệm vụ
  pick_safety.py       cổng thị giác, dừng;  pick_report.py  bảng số liệu;  pick_const.py, pick_log.py  dùng chung
"""
from __future__ import annotations

import argparse
import math
import os
import re
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.duration import Duration as RclDuration
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive

from robot7dof_bridge import kin
from robot7dof_bridge.cycle_timer import CycleTimer
from robot7dof_bridge.grasp_candidates import GRASP_MODES, KIND_NAME, GraspCandidates, GraspRef, grasp_kind  # noqa: F401  (test và công cụ đọc từ đây)
from robot7dof_bridge.move_pose import ARM_JOINTS, ERR, MovePose, fmt, make_executor, mat_to_quat, rpy_to_mat
from robot7dof_bridge.pick_access import EVAL_CAP, EVAL_FIRST, PickAccess, PlanFail, new_count  # noqa: F401
from robot7dof_bridge.pick_const import GHOST_ABOVE_MM, J1, FINGER_MAX_MM, FINGER_MIN_MM, FRAME
from robot7dof_bridge.pick_log import _TL, print  # noqa: A004
from robot7dof_bridge.pick_report import print_statistics
from robot7dof_bridge.pick_safety import STOP_EXIT, Fail, Stopped, VisionGate, ghost_overlap_frac
from robot7dof_bridge.pick_vision import HmiConfirm, TaskPublisher, run_yolo_cycles, still_there  # noqa: F401
from robot7dof_bridge.scene import SceneClient, default_scene_file, load_yaml, obj_pose_mm, objects_from_yaml
from robot7dof_bridge.target_vision import (
    YoloTargetClient,
    box_2d_clear,
    load_scene_preserve,
)

DEF_PICK = dict(
    approach=80,
    grasp_depth=25,
    lift=80,
    squeeze=0.0,                           # mm siết thêm mỗi ngón; bảng gripper_map đã cho lực kẹp đủ (28 mm -> 2020 µs)
    open=25,
    speed=0.3,
    speed_slow=0.1,
    max_tilt=30,
    min_lift=30,
    j1_takeup=1.5,                         # °: quay lấy rơ hộp số J1 trước khi hạ (dấu = chiều vào đích; 0: tắt), xem TEST_j1_backlash.md
)

LINE_NAME = {"own": "IK vi phân tự viết", "cbf": "CBF-QP", "paper": "luật bài báo ICMT2025"}
RELEASE_MM = 4.0
GRIP_AHEAD_S = 2.5                    # đóng / mở kẹp không ngắt được (~1.5 s): vật động sẽ tới sát trong ngần này giây thì rút lên, chưa kẹp
OFF_LINE_MM = 5.0                     # đã né lệch khỏi đường hạ hơn mức này: phải về lại điểm chờ phía trên, không đi chéo vào vật
RAIL_MARGIN_MM = 15.0                 # khoảng chỉ được đi dọc đường thẳng = phần ngón ôm vật + mức này; tay đang cầm vật: chỉ mức này
MAX_LINE_REPLANS = 5                  # số lần lập lại phần còn lại của một đoạn thẳng khi vật cản mới chắn; từ lần 2 chờ cảnh yên trước
GHOST_WAIT_S = 1.0                    # s: chờ camera gỡ khối của vật vừa nhấc lên
CLEAR_WAIT_S = 45.0                   # s: chờ vật cản mới rời đi trước khi bỏ chu trình (tính cả thời gian lập lại)
LINE_WAIT_S = 15.0                    # s: chờ tối đa mỗi lần như vậy
REUSE_TOL = np.radians([1.5] * 6 + [3.0])
ATTACH_GAP_MM = 1.0


def pct_speed(s):
    v = float(s)
    if not 0.05 <= v <= 1.0:                                 # nan cũng rơi vào đây
        raise argparse.ArgumentTypeError(f"{s}: tốc độ phải trong 0.05..1")
    return v


class PickPlace(GraspCandidates, PickAccess):
    def __init__(self, mp: MovePose, sc: SceneClient, cfg: dict, step: bool):
        self.mp, self.sc, self.step = mp, sc, step
        self.scene_name = ""                   # tên kịch bản, ghi vào cycles.jsonl
        self.p = {**DEF_PICK, **(cfg.get("pick") or {})}
        self.cfg = cfg
        self.n = 0
        self.t_start = time.time()
        self.after_ok_mm = None
        self.max_plan_fail = 3
        self.home_thread = None
        self.use_prefetch = True
        self.line = "own"
        self.excl = ()
        self._ghost_ids: tuple[str, ...] = ()
        self._ghost_anchor = None
        self._base_xy_cache: tuple[float, float] | None = None
        self.glob = "ompl"
        self.glob_stats = []
        self.approach_path = None
        self.approach_info = None
        self.approach_goal = None
        self.lift_path, self.lift_info = None, None
        self.stats = []
        self.line_rec = []
        self.floor_z_mm = float(self.p.get("floor_z") or 0.0)
        self.round = False
        self.attached_now = False
        self.vision = VisionGate()
        self.timer = CycleTimer()
        self.run_i, self.run_n = 1, 1
        # Vật gắp cho obstacle_detector (qua /task/state): chỉ các vật này được bỏ qua khi tìm vật cản
        self.target_box = None             # [x, y, dài, rộng, cao] mm world: vật đang gắp / vừa thả
        self.placed_boxes = []             # các vật đã thả ở những chu trình trước (vẫn nằm trong Planning Scene)
        self.held_size = None              # [dài, rộng, cao] khi đang cầm
        self.env = "?"                     # real | sim | gz (từ /robot/info)

    def say(self, msg, stage=None):
        if stage:
            self.timer.stage(stage)
        self.vision.require(msg)
        self.n += 1
        now = time.time()
        print(
            f"\n[{self.n}] {msg} (t = {now - self.t_start:.1f} s, {time.strftime('%H:%M:%S', time.localtime(now))}"
            f".{int(now * 1000) % 1000:03d})"
        )
        if self.step:
            input("    Enter để chạy bước này (Ctrl+C để dừng) ...")

    def base_xy_mm(self) -> tuple[float, float]:
        if self._base_xy_cache is not None:
            return self._base_xy_cache
        try:
            # chờ TF: vừa khởi động thì chưa có, mà trả (0, 0) là sai hướng đế -> vật và sai tầm với của YOLO
            b = self.mp.tf.lookup_transform(FRAME, "base_link", Time(), RclDuration(seconds=2.0)).transform.translation
            self._base_xy_cache = (float(b.x * 1000.0), float(b.y * 1000.0))
            return self._base_xy_cache
        except Exception as e:  # noqa: BLE001
            print(f"  CẢNH BÁO: không đọc được TF {FRAME} -> base_link ({e}); tạm coi đế ở (0, 0)")
            return 0.0, 0.0

    def target_ghost_obstacles(self, c_mm, size_mm, margin_mm=8.0, world=None, yaw_deg=0.0) -> tuple[str, ...]:
        """Các khối `cam_obs_*` là BÓNG MỜ của chính vật gắp (camera thấy vật, hoặc tay kẹp che làm YOLO mất vật).

        Chỉ nhận khi >= 70 % đáy khối nằm TRONG đáy vật gắp nới margin_mm (8 mm: vision_scene_sync nới +5 mm mỗi bên
        + sai số đo) và khối không to hơn vật quá 45 mm.
        (Trước đây xét tâm cách tâm vật <= nửa cạnh + 15 mm: vật cản thật nhỏ đứng SÁT vật gắp cũng bị coi là bóng
        mờ và bị bỏ qua khi tay hạ xuống gắp.)"""
        if world is None:
            try:
                world = self.sc.world_objects()
            except Exception:  # noqa: BLE001
                return ()
        out = []
        for oid, co in world.items():
            if not oid.startswith("cam_obs_") or not co.primitives:
                continue
            pr = co.primitives[0]
            if pr.type != SolidPrimitive.BOX:
                continue
            oc, oyaw = obj_pose_mm(co)
            d = [x * 1000.0 for x in pr.dimensions]
            if ghost_overlap_frac(oc[:2], d[:2], oyaw, c_mm[:2], size_mm[:2], yaw_deg, margin_mm,
                                  max_extra_mm=45.0) >= 0.7:
                out.append(oid)
        return tuple(out)

    def low_ghosts(self, excl):
        """Trong excl, các khối cam_obs_* không cao hơn vật gắp quá GHOST_ABOVE_MM: ngón kẹp được phép nằm trong khối khi giải IK.
        Khối cao hơn thì vẫn chặn, vì có thể là tay người đang ở ngay trên vật."""
        ids = [e for e in excl if e.startswith("cam_obs_")]
        if not ids or self._ghost_anchor is None:
            return ()
        c, size, _ = self._ghost_anchor
        try:
            world = self.sc.world_objects()
        except Exception:  # noqa: BLE001
            return ()
        top = float(c[2]) + float(size[2]) / 2.0 + GHOST_ABOVE_MM
        return tuple(i for i in ids if i in world and
                     obj_pose_mm(world[i])[0][2] + world[i].primitives[0].dimensions[2] * 500.0 <= top)

    def set_target(self, c_mm, size_mm):
        """Vật này đã nằm trong Planning Scene ở c_mm: obstacle_detector khỏi báo nó thành vật cản lần nữa."""
        self.held_size = None
        self.target_box = [round(float(v), 1) for v in (c_mm[0], c_mm[1], *size_mm)]

    def vision_state(self):
        """Phần thêm vào /task/state cho obstacle_detector."""
        k = list(self.placed_boxes) + ([self.target_box] if self.target_box is not None else [])
        return {"known": k, "held": None if self.held_size is None else [round(v, 1) for v in self.held_size]}

    def wait_target_released(self, c_mm, size_mm, yaw_deg, timeout=1.2):
        """Chờ khối cam_obs_* của chính vật gắp biến khỏi Planning Scene sau khi vừa khóa vật. Khi vật nằm sát vật khác, camera thấy
        hai vật thành một khối; phải đợi khối đó tách ra thì phần của vật bên cạnh mới đúng chỗ. Hết giờ thì đi tiếp (phần trùng
        đáy vật vẫn được bỏ qua theo target_ghost_obstacles)."""
        t_end = time.time() + timeout
        while time.time() < t_end:
            if not self._cam_boxes_over(c_mm, size_mm, yaw_deg):
                return True
            time.sleep(0.1)
        return False

    def _cam_boxes_over(self, c_mm, size_mm, yaw_deg):
        try:
            world = self.sc.world_objects()
        except Exception:  # noqa: BLE001
            return []
        out = []
        for oid, co in world.items():
            if oid.startswith("cam_obs_") and co.primitives and co.primitives[0].type == SolidPrimitive.BOX:
                oc, oyaw = obj_pose_mm(co)
                d = [x * 1000.0 for x in co.primitives[0].dimensions]
                if not box_2d_clear(c_mm[:2], [0.6 * v for v in size_mm[:2]], yaw_deg, oc[:2], d[:2], oyaw, clear_mm=0.0):
                    out.append(oid)
        return out

    def is_place_blocked(
        self, px, py, size_mm, yaw_deg=0.0, clear_mm=10.0, ignore_ids=(), world=None
    ) -> str | None:
        """Kiểm tra điểm thả (px, py) bằng 2D SAT chính xác (không chặn oan lưới 45 mm cho hộp 28x28)."""
        if world is None:
            try:
                world = self.sc.world_objects()
            except Exception:  # noqa: BLE001
                return None
        for oid, co in world.items():
            if oid in ignore_ids or oid == "table" or not co.primitives:
                continue
            pr = co.primitives[0]
            if pr.type not in (SolidPrimitive.BOX, SolidPrimitive.CYLINDER):
                continue
            oc, oyaw = obj_pose_mm(co)
            d = [x * 1000.0 for x in pr.dimensions]
            is_cyl = pr.type == SolidPrimitive.CYLINDER
            osz = (2.0 * d[1], 2.0 * d[1]) if is_cyl else (d[0], d[1])
            if not box_2d_clear((px, py), size_mm[:2], yaw_deg, oc[:2], osz, oyaw, clear_mm=clear_mm, c2_is_circle=is_cyl):
                return oid
        return None

    def _refresh_excl_with_ghosts(self) -> tuple[str, ...]:
        """Nếu đang có neo bóng mờ tại vùng gắp/thả, cập nhật thêm các cam_obs_* vừa phát sinh đúng chân hộp."""
        if self._ghost_anchor is None:
            return ()
        c_mm, size_mm, yaw_deg = self._ghost_anchor
        cur_set = set(self.excl)
        added = tuple(g for g in self.target_ghost_obstacles(c_mm, size_mm, yaw_deg=yaw_deg) if g not in cur_set)
        if added:
            self.excl = self.excl + added
            self._ghost_ids = tuple(dict.fromkeys(self._ghost_ids + added))
        return added

    def _leave_ghost(self, excl):
        """Nhấc xong mà vật đang cầm còn nằm trong khối camera của chính nó: chờ camera gỡ khối, hết giờ thì nhấc thêm cho qua khối.
        Bỏ qua khối đó cả đoạn mang vật thì không được, vì sau khi rời chỗ gắp nó có thể là vật thật."""
        if not self._ghost_ids:
            return
        t_end = time.time() + GHOST_WAIT_S
        while True:
            r = self.mp.check_states([self.mp.arm_q()], excl)
            if r.valid[0]:
                return
            if time.time() >= t_end:
                break
            time.sleep(0.1)
        extra = self.p.get("lift_extra", 60)
        print(f"  còn vướng khối camera của vật vừa gắp ({r.contact[0]}) -> nhấc thêm {extra} mm")
        try:
            with self.mp.no_settle():
                self.straight([0, 0, extra], self.p["speed_slow"], min_mm=10.0)
        except Fail as e:
            print(f"  không nhấc thêm được ({e})")

    @staticmethod
    def _world_sig(world):
        """{id: vị trí và kích thước làm tròn 5 mm} để biết vật nào mới tới hoặc vừa bị dời trong chu trình này."""
        out = {}
        for i, co in world.items():
            c, _yaw = obj_pose_mm(co)
            dims = [1000.0 * d for pr in co.primitives[:1] for d in pr.dimensions]
            out[i] = tuple(round(float(v) / 5.0) for v in (*c, *dims))
        return out

    def _newcomers(self):
        """Các vật không có (hoặc nằm chỗ khác) lúc bắt đầu chu trình, trừ chính vật đang gắp thả."""
        return sorted(i for i, v in self._world_sig(self.sc.world_objects()).items()
                      if i != self._obj_id and i not in self._ghost_ids and self._world0.get(i) != v)

    def _when_clear(self, step):
        """Chạy step(). Hỏng trong lúc có vật cản mới tới thì đứng yên chờ cảnh đổi rồi thử lại, trong CLEAR_WAIT_S kể từ lần hỏng đầu.
        Không có vật mới (cảnh vốn đã không gắp / thả được) thì báo lỗi ngay. MoveIt thuần (đường cơ sở để so sánh) không có phần này."""
        t0 = None
        while True:
            try:
                return step()
            except Fail as e:
                new = [] if self.glob == "ompl" else self._newcomers()
                if not new:
                    raise
                t0 = t0 or time.time()
                print(f"  {e}\n    -> có vật cản mới ({', '.join(new[:4])})")
                if self.mp._wait_scene(CLEAR_WAIT_S - (time.time() - t0), need_change=True) is None:
                    raise

    def access_wait(self, *a, pre=None, **k):
        """access() có chờ vật cản mới rời đi; kết quả lập trước (pre) chỉ dùng cho lần thử đầu."""
        first = [pre]
        return self._when_clear(lambda: self.access(*a, pre=first.pop() if first else None, **k))

    def set_speed(self, far=None, slow=None):
        """Ghi đè tốc độ nạp trước của scene; None = giữ nguyên."""
        if far is not None:
            self.p["speed"] = far
        if slow is not None:
            self.p["speed_slow"] = slow

    def go_retry(self, q, speed, tries=3):
        if self.glob != "ompl":
            return self.go_global_cbf(q, speed)
        code, n_invalid = None, 0
        for k in range(tries):
            code = self.mp.go_joints(q, speed, False)
            if code == MoveItErrorCodes.INVALID_MOTION_PLAN:
                n_invalid += 1
                if n_invalid >= 2:
                    return code
            elif code == MoveItErrorCodes.SUCCESS or code not in (
                MoveItErrorCodes.PLANNING_FAILED,
                MoveItErrorCodes.CONTROL_FAILED,
            ):
                return code
            print(f"  lập kế hoạch lần {k + 1} không đạt ({ERR.get(code, code)}), thử lại")
        return code

    def glob_name(self):
        return {"ompl": "OMPL", "cbf": "CBF-QP một mình (không OMPL)", "ompl+cbf": "OMPL + bộ lọc CBF-QP",
                "cbf+plan": "CBF-QP ba tầng, không OMPL"}[self.glob]

    @staticmethod
    def _global_excl(excl, ghost_ids=()):
        """Đoạn đi xa luôn giữ vật thật làm vật cản; chỉ bỏ cặp vật–bàn và mảnh bóng mờ trùng chân vật."""
        gs = set(ghost_ids)
        return tuple(x for x in excl if (":" in x) or (x in gs))

    def prepare_global(self, q, excl=None, ghost_ids=None):
        if self.glob in ("cbf", "ompl+cbf", "cbf+plan"):
            ex = self.excl if excl is None else excl
            gs = self._ghost_ids if ghost_ids is None else ghost_ids
            self.mp.prepare_joints_cbf(q, self.p["speed"], self.glob, exclude=self._global_excl(ex, gs))

    def prefetch_home(self, q_end):
        if not self.use_prefetch or self.line == "moveit" or self.glob not in ("cbf", "ompl+cbf", "cbf+plan"):
            return

        def run():
            _TL.buf = []
            try:
                with self.mp.assume(q_end):
                    self.prepare_global(np.zeros(len(ARM_JOINTS)), excl=(), ghost_ids=())
                self.timer.plan_ahead("home", self._far_s(q_end, np.zeros(len(ARM_JOINTS))))
            except Exception:  # noqa: BLE001
                pass
            finally:
                _TL.buf = None

        th = threading.Thread(target=run, daemon=True, name="prefetch_home")
        th.start()
        self.home_thread = th

    def go_global_cbf(self, q, speed):
        if getattr(self, "home_thread", None) is not None:
            self.home_thread.join()
            self.home_thread = None
        code, st = self.mp.go_joints_cbf(
            q, speed, self.glob, exclude=self._global_excl(self.excl, self._ghost_ids)
        )
        st["code"] = code
        self.glob_stats.append(st)
        if code == MoveItErrorCodes.SUCCESS:
            msg = f"  CBF-QP ({self.glob}): {100 * st['progress']:.0f} % đường"
            if st.get("clear_mm") is not None:
                msg += f", thân tay cách vật cản ≥ {st['clear_mm']:.0f} mm ({st['clear_pair']})"
            if st.get("raw_clear_mm") is not None:
                msg += f"; đường OMPL thô: {st['raw_clear_mm']:.0f} mm ({st['raw_clear_pair']})"
            if "dev_max_deg" in st and self.glob == "ompl+cbf":
                msg += f"; lệch khỏi đường OMPL ≤ {st['dev_max_deg']:.1f}°"
            if st.get("fallback"):
                msg += " [chuyển sang cbf+plan]"
            print(msg)
        return code

    def check(self, code, what):
        if code != MoveItErrorCodes.SUCCESS:
            raise Fail(f"{what}: {ERR.get(code, code)}")

    # ------------------------------------------------ động tác
    def gripper(self, mm):
        """Mở / đóng kẹp tới mm mỗi ngón. Khối camera là bóng của chính vật gắp không được chặn ngón kẹp; khối cao hơn hẳn vật thì vẫn
        chặn, vì có thể là tay người."""
        self._refresh_excl_with_ghosts()
        low = self.low_ghosts(self.excl)
        excl = tuple(e for e in self.excl if not e.startswith("cam_obs_") or e in low)
        q = max(FINGER_MIN_MM, min(mm, FINGER_MAX_MM)) / 1000.0
        self.check(self.mp.move_gripper(q, excl), f"gripper {mm:.1f} mm")

    def mode_key(self):
        on = "-" if self.mp.online is None else ("lai" if self.mp.online.auto else f"tt{self.mp.online.p.v_path:g}")
        return f"{self.env}|{self.line}|{self.glob}|{on}|{self.p['speed']:g}|{self.p['speed_slow']:g}"

    def run(self, obj_id, *a, **k):
        """Một chu trình gắp thả, có đo thời gian dự tính / thực tế."""
        self.timer.begin(obj_id, self.mode_key(), self.run_i, self.run_n,
                         learn=not self.step, task=f"{self.scene_name}|{re.sub(r'_[0-9]+$', '', str(obj_id))}")
        try:
            out = self._run(obj_id, *a, **k)
        except KeyboardInterrupt:
            self.timer.end(False, "người dùng huỷ")
            raise
        except BaseException as e:
            self.timer.end(False, str(e) or type(e).__name__)
            raise
        self.timer.end(True)
        d = self.timer.snapshot() or {}
        if d.get("est0", -1) > 0:
            print(f"thời gian chu trình: dự tính {d['est0']:.1f} s (tính từ quỹ đạo lúc kẹp vật), thực tế {d['elapsed']:.1f} s "
                  f"({100 * (d['elapsed'] / d['est0'] - 1):+.0f} %)")
        return out

    def _rail(self, v):
        """(away, keep m) của đoạn thẳng vào / ra chỗ gắp thả, cho chế độ né trực tuyến (online_cbf.Rail)."""
        keep = RAIL_MARGIN_MM + (0.0 if getattr(self, "attached_now", False) else float(self.p.get("grasp_depth", 25)))
        return (1 if v[2] > 0 else -1), keep / 1000.0

    def _flee_before_grip(self, v_down, what):
        """Vừa hạ xong, sắp đóng / mở kẹp: có vật động sắp tới sát thì rút thẳng lên rồi ném Fail để vòng gọi làm lại từ điểm chờ."""
        on = self.mp.online
        if on is None or self.line == "moveit" or not on.coming(self.mp.arm_q(), GRIP_AHEAD_S):
            return
        print(f"  >> vật cản động sẽ tới sát trong {GRIP_AHEAD_S:g} s: rút lên, chưa {what}")
        self.straight(-np.asarray(v_down, float), self.p["speed_slow"], min_mm=10.0)
        raise Fail(f"vật cản động tới lúc sắp {what}")

    def straight(self, v_mm, speed, min_mm=None, on_path=None, precise=False):
        """Đi thẳng v_mm. precise (đoạn hạ gắp / hạ thả): khi phải lập lại đường vẫn giữ J1 khoá và đã lấy rơ."""
        self.vision.require("đi thẳng")
        v = np.asarray(v_mm, float)
        p0, R0 = self.mp.pose(FRAME)
        what = f"đi thẳng {np.linalg.norm(v):.0f} mm"
        n0 = len(self.mp.rec) if self.mp.rec is not None else 0
        try:
            return self._straight(v, p0, R0, speed, what, min_mm, on_path, precise)
        finally:
            if self.mp.rec is not None:
                self.line_rec.extend(self.mp.rec[n0:])

    def _replan_line(self, p_g, R_g, partial, precise, q_pre):
        """Lập (lại) đoạn thẳng từ chỗ đang đứng. q_pre: tư thế đầu quãng lấy rơ J1, None nếu đoạn này không có."""
        step = self.j1_step() if precise else 0.0
        if not step:
            return self.mp.line_own(FRAME, p_g, R_g, exclude=self.excl, partial=partial)
        q = self.mp.arm_q()
        if q_pre is not None and abs(q[J1] - q_pre[J1]) < abs(step) / 2:       # chưa quay lấy rơ: quay rồi mới hạ
            q_to = q.copy()
            q_to[J1] += step
            sweep = self.j1_sweep(q_to, step)
            if self.j1_sweep_ok(sweep, self.excl):
                r, kept = self.precise_line(p_g, R_g, self.excl, start_q=q_to)
                if r.ok and kept:
                    r.qs = sweep[:-1] + list(r.qs)
                    return r
        r, kept = self.precise_line(p_g, R_g, self.excl, partial=partial)
        if not kept and r.ok:
            print("    (lập lại, J1 phải đổi chiều khi hạ: đầu công cụ có thể lệch thêm khoảng 2 mm do độ rơ)")
        return r

    def _line_up_blocked(self, r, p_g, R_g, min_mm):
        """Đang ở đầu thấp, đường lên bị vật cản mới chắn. Vật còn đang được theo dõi: lập đường bỏ qua nó, vòng trực tuyến sẽ rút lên và né.
        Vật đã đứng yên sát tay: chờ nó đi."""
        ids = self.mp.online.tracked()
        if ids:
            r2 = self.mp.line_own(FRAME, p_g, R_g, exclude=self.excl + ids, partial=min_mm is not None)
            if r2.ok:
                return r2
        t_end = time.time() + CLEAR_WAIT_S
        while not r.ok and self._newcomers():
            if self.mp._wait_scene(t_end - time.time(), need_change=True) is None:
                break
            r = self.mp.line_own(FRAME, p_g, R_g, exclude=self.excl, partial=min_mm is not None)
        return r

    def _off_line(self, path):
        """Đầu công cụ đang lệch khỏi đường path bao nhiêu mm."""
        P = np.array([kin.fk(np.asarray(q, float))[:3, 3] for q in path])
        return 1000.0 * float(np.min(np.linalg.norm(P - kin.fk(self.mp.arm_q())[:3, 3], axis=1)))

    def _straight(self, v, p0, R0, speed, what, min_mm=None, on_path=None, precise=False):
        L = float(np.linalg.norm(v))
        if self.line == "moveit":
            self.check(self.mp.go_cartesian(FRAME, p0 + v / 1000.0, R0, speed, False), what)
            return L
        path, q_now = self.approach_path, self.mp.arm_q()
        q_pre = None                                       # đầu quãng lấy rơ J1, chỉ khi đường lập sẵn có quãng đó
        if precise and path is not None and self.j1_step() and abs(path[-1][J1] - path[0][J1] - self.j1_step()) < 1e-3:
            q_pre = np.asarray(path[0], float)
        goal, self.approach_path, self.approach_goal = self.approach_goal, None, None
        if path is not None:
            lead = np.abs(np.asarray(path[0]) - q_now)
            if np.any(lead > REUSE_TOL):
                print(
                    f"  vị trí thật lệch điểm chờ đã lập tới {np.degrees(lead.max()):.2f}° "
                    f"(J{int(np.argmax(lead)) + 1}) -> lập lại đường đi thẳng"
                )
        if path is not None and np.all(np.abs(np.asarray(path[0]) - q_now) <= REUSE_TOL):
            _d, coll, why = self.mp.path_risk(np.asarray([q_now] + list(path[1:]), float), self.excl)
            if coll and not (v[2] > 0 and self.mp.online is not None and self.mp.online.tracked()):     # vật động tới lúc ở đầu thấp: chạy luôn để rút lên
                print(f"  đường đã lập trước va chạm ({why}) -> lập lại đường đi thẳng")
                path = None
        if path is not None and np.all(np.abs(np.asarray(path[0]) - q_now) <= REUSE_TOL):
            r = getattr(self, "approach_info", None)
            print(
                f"  đường thẳng ({LINE_NAME[self.line]}, đã kiểm tra trước): {len(path)} điểm"
                + (
                    f", bước khớp lớn nhất {math.degrees(r.max_jump):.2f}°, J7 cách giới hạn ≥ "
                    f"{r.min_j7_margin_deg:.0f}°" + r.clear_text()
                    if r is not None
                    else ""
                )
            )
            path = [q_now] + list(path[1:])
            done = L
        else:
            p_g, R_g = goal if goal is not None else (p0 + v / 1000.0, R0)
            r = self._replan_line(p_g, R_g, min_mm is not None, precise, q_pre)
            if v[2] > 0 and self.mp.online is not None and (not r.ok and r.fraction * L < (min_mm or L)):
                r = self._line_up_blocked(r, p_g, R_g, min_mm)
            print(
                f"  đường thẳng ({LINE_NAME[self.line]}): {r.fraction * 100:.1f} %, bước khớp lớn nhất "
                f"{math.degrees(r.max_jump):.2f}°, J7 cách giới hạn ≥ {r.min_j7_margin_deg:.0f}°"
                + r.clear_text()
            )
            done = r.fraction * L
            if not r.ok:
                if min_mm is None or done < min_mm or len(r.qs) < 2:
                    raise Fail(f"{what}: {r.reason}")
                print(f"    -> chỉ đi thẳng {done:.0f}/{L:.0f} mm ({r.reason}); chạy phần đó")
            self.stats.append((what, r))
            path = r.qs
        p_goal, R_goal = goal if goal is not None else (p0 + v / 1000.0, R0)
        q_start = np.asarray(path[0], float)
        if on_path is not None:
            on_path(np.asarray(path[-1], float))
        for rep in range(MAX_LINE_REPLANS):
            rinfo = getattr(r, "info", None) if path is not None else None
            code = self.mp.exec_joint_path(
                path,
                speed,
                monitor={"exclude": self.excl, "what": what, "d_plan": (rinfo or {}).get("d_min"), "rail": self._rail(v)},
            )
            if code != MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE:
                break
            added_ghosts = self._refresh_excl_with_ghosts()
            if added_ghosts:
                print(f"    -> bỏ qua bóng mờ vừa phát sinh tại chân vật: {', '.join(added_ghosts)}")
            if rep >= 1:                                   # bị chắn lại lần nữa: vật còn đang qua lại, chờ cảnh yên
                self.mp._wait_scene(LINE_WAIT_S)
            up = v[2] > 0 and self.line != "moveit"
            rise = 1000.0 * float((self.mp.pose(FRAME)[0] - p0) @ v) / L if up else 0.0             # mm đã lên được
            if up and self.mp.online is not None and rise >= max(min_mm or 0.0, RAIL_MARGIN_MM + self.p.get("grasp_depth", 25)):
                print(f"    -> đã lên {rise:.0f} mm, đủ cao: bỏ phần còn lại của đoạn thẳng, đi tiếp từ đây")
                return min(rise, L)
            if v[2] < 0 and self.line != "moveit" and self._off_line(path) > OFF_LINE_MM:
                raise Fail(f"{what}: đã né ra khỏi đường hạ {self._off_line(path):.0f} mm")
            r = self._replan_line(p_goal, R_goal, False, precise, q_pre)
            if r.ok:
                print(f"    -> lập lại phần còn lại của đoạn thẳng (lần {rep + 1}): {len(r.qs)} điểm" + r.clear_text())
                path = r.qs
                continue
            if up and self.mp.online is not None:           # đang nhấc / rút lên: quay xuống chỗ thấp là sai hướng, chờ vật đi rồi lên tiếp
                print(f"    -> phần còn lại bị chặn ({r.reason}); đứng chờ vật cản đi")
                if self.mp._wait_scene(CLEAR_WAIT_S, need_change=True) is not None:
                    r = self._replan_line(p_goal, R_goal, False, precise, q_pre)
                    if r.ok:
                        path = r.qs
                        continue
                raise Fail(f"{what}: vật cản mới chắn đường ({r.reason}); robot đứng yên ở độ cao đã lên được")
            print(f"    -> phần còn lại bị chặn ({r.reason}); lùi về đầu đoạn")
            p_s = np.linalg.inv(self.mp.T_base(FRAME)) @ kin.fk(q_start)
            back = self.mp.line_own(FRAME, p_s[:3, 3], p_s[:3, :3], exclude=self.excl, partial=True)
            went = len(back.qs) >= 2 and self.mp.exec_joint_path(
                back.qs, speed, monitor={"exclude": self.excl, "what": "lùi về đầu đoạn"}) == MoveItErrorCodes.SUCCESS
            raise Fail(
                f"{what}: vật cản mới chắn đường, không còn đường thẳng an toàn ("
                + (f"đã lùi về đầu đoạn {100 * back.fraction:.0f} %)" if went else "chưa lùi hết được về đầu đoạn)")
            )
        self.check(code, what)
        return done

    def attach_held(self, obj_id, co, c_mm, yaw_deg):
        self.mp.wait_reached(None, timeout=2.0)
        p, R = self.mp.pose(FRAME)
        Ro = rpy_to_mat(0, 0, math.radians(yaw_deg))
        po = np.asarray(c_mm, float) / 1000.0 + [0.0, 0.0, ATTACH_GAP_MM / 1000.0]
        R_rel, p_rel = R.T @ Ro, R.T @ (po - p)
        ps = Pose()
        ps.position.x, ps.position.y, ps.position.z = map(float, p_rel)
        ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w = mat_to_quat(R_rel)
        self.sc.attach(obj_id, co=co, pose_in_link=ps)
        self.attached_now = True
        self.mp.scene_changed()

    # ------------------------------------------------ cách tiếp cận vật

    # ------------------------------------------------ chu trình gắp – thả
    def _run(self, obj_id, place_xy_yaw, mode="top", rpy=None, place_rpy=None, go_home=True, settle_home=True):
        P = self.p
        self.attached_now = False
        self.approach_path = self.approach_info = self.approach_goal = None
        self.lift_path = self.lift_info = None
        self._ghost_anchor = None
        self._ghost_ids = ()
        self.excl = ()

        try:
            world = self.sc.world_objects()
            if obj_id not in world:
                raise Fail(f"không có vật '{obj_id}' trong Planning Scene (scene list để xem)")
            self._world0 = self._world_sig(world)
            self._obj_id = obj_id
            co = world[obj_id]
            if not co.primitives or co.primitives[0].type not in (SolidPrimitive.BOX, SolidPrimitive.CYLINDER):
                raise Fail("chỉ gắp được vật hình hộp hoặc hình trụ đứng")
            dims = [d * 1000 for d in co.primitives[0].dimensions]
            self.round = co.primitives[0].type == SolidPrimitive.CYLINDER
            size = (2 * dims[1], 2 * dims[1], dims[0]) if self.round else tuple(dims)
            c, yaw = obj_pose_mm(co)
            c = np.asarray(c, float)
            gap_open = 2 * min(P["open"], FINGER_MAX_MM)
            if rpy is not None:
                mode = "rpy"
                cands, desc = self.rpy_candidates(c, size, yaw, gap_open, *rpy)
            elif mode == "side":
                cands, desc = self.side_candidates(c, size, yaw, gap_open)
            elif mode == "auto":
                cands, desc = self.auto_candidates(c, size, yaw, gap_open)
            else:
                cands, desc = self.top_candidates(c, size, yaw)
            if not cands or min(x[4] for x in cands) > gap_open - 8:
                raise Fail(f"vật quá rộng so với khe gripper khi mở ({gap_open:.0f} mm, cần dư 4 mm mỗi bên)")
            print(
                f"vật '{obj_id}': tâm ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm, "
                f"{size[0]:.0f}x{size[1]:.0f}x{size[2]:.0f} mm, yaw {yaw:.0f}°; gắp {desc}"
            )
            sz = size[2]
            bottom = c[2] - sz / 2
            if bottom < self.floor_z_mm - 1.0:
                print(f"  cảnh báo: đáy vật ở z = {bottom:.0f} mm, lún dưới mặt bàn (z = {self.floor_z_mm:.0f} mm)")

            ghosts = self.target_ghost_obstacles(c, size, world=world, yaw_deg=yaw)
            if ghosts:
                print(f"  (bỏ qua mảnh bóng mờ trùng vật gắp khi tiếp cận: {', '.join(ghosts)})")
            self._ghost_ids = ghosts
            self.excl = (obj_id,) + ghosts
            self.set_target(c, size)

            ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            axes = None if self.round else ((ca, sa, 0.0), (-sa, ca, 0.0), (0.0, 0.0, 1.0))
            ref = GraspRef(
                axes, tuple(c), tuple(size), float(yaw), auto=mode == "auto",
                place_ok=self.place_checker(c, size, yaw, place_xy_yaw, place_rpy, world),
            )
            pre = self.prefetch(
                cands, "vật", [0, 0, P["lift"]], self.mp.arm_q(), P["open"],
                excl=self.excl, grasp=ref, ghost_ids=ghosts,
            )
            self.say(f"mở gripper ({P['open']} mm)", "open")
            self.gripper(P["open"])
            self.say(f"tới điểm chờ cách vật {P['approach']} mm ({self.glob_name()}, tránh vật cản)", "approach")
            R_used, p_up, p_dn, width = self.access_wait(
                cands, P["speed"], "vật", after_mm=[0, 0, P["lift"]], pre=pre, grasp=ref
            )

            self._ghost_anchor = (c, size, yaw)
            self._refresh_excl_with_ghosts()
            self.say("tiến thẳng vào vật", "descend")
            for att in range(3):
                try:
                    self.straight(p_dn - p_up, P["speed_slow"], precise=True)
                    self._flee_before_grip(p_dn - p_up, "đóng kẹp")
                    break
                except Fail as e:
                    if att == 2 or self.line == "moveit":
                        raise
                    print(f"  {e}\n    -> chọn lại tư thế kẹp với cảnh hiện tại (lần {att + 1})")
                    self._refresh_excl_with_ghosts()
                    R_used, p_up, p_dn, width = self.access_wait(
                        cands, P["speed"], "vật", after_mm=[0, 0, P["lift"]], grasp=ref
                    )

            self.say(f"gắn '{obj_id}' vào tay", "close")
            self.attach_held(obj_id, co, c, yaw)
            self.held_size = [float(v) for v in size]
            place_excl = (f"{obj_id}:base_link",)
            world_now = self.sc.world_objects()
            lift_ghosts = self.target_ghost_obstacles(c, size, world=world_now, yaw_deg=yaw)
            self._ghost_ids = lift_ghosts
            self.excl = place_excl + lift_ghosts

            close_mm = max(FINGER_MIN_MM, width / 2.0 - P["squeeze"])
            if width / 2.0 - P["squeeze"] < FINGER_MIN_MM:
                print(f"  cảnh báo: vật rộng {width:.0f} mm gần mức đóng hết của gripper (khe 10 mm)")
            lift = self.after_ok_mm if self.after_ok_mm is not None else P["lift"]
            px, py, pyaw = place_xy_yaw
            pc, pdesc = self.place_candidates(
                R_used, p_dn - c, c, size, yaw, (px, py, pyaw), place_rpy, world=world_now
            )
            pre = None
            if self.lift_path is not None and lift >= P["lift"] - 1:
                pre = self.prefetch(
                    pc, "chỗ thả", None, self.lift_path[-1], close_mm,
                    excl=place_excl, grasp=None, ghost_ids=(),
                )
            self.say(f"đóng gripper ({close_mm:.1f} mm, vật rộng {width:.0f} mm, ép {P['squeeze']:.1f} mm/ngón)")
            self.gripper(close_mm)
            self.say(
                f"nhấc thẳng {lift:.0f} mm"
                + ("" if lift >= P["lift"] - 1 else " (tư thế này chỉ đi thẳng được tới đó, phần còn lại do OMPL)"),
                "lift",
            )
            if self.lift_path is not None and lift >= P["lift"] - 1:
                self.approach_path, self.approach_info, self.approach_goal = self.lift_path, self.lift_info, None
            with self.mp.no_settle():                    # ngay sau là đoạn mang vật: không chờ đứng yên
                self.straight([0, 0, lift], P["speed_slow"], min_mm=P["min_lift"])

            self._leave_ghost(place_excl)
            # Rời khỏi vị trí gắp -> tắt neo bóng mờ, khôi phục giám sát toàn phần
            self._ghost_anchor = None
            self._ghost_ids = ()
            self.excl = place_excl
            self.say(
                f"mang vật tới phía trên chỗ thả ({px:.0f}, {py:.0f}) mm, {pdesc} "
                f"({self.glob_name()}, tránh vật cản cùng vật)",
                "carry",
            )
            try:
                with self.mp.no_settle():                # ngay sau là đoạn hạ thẳng
                    R_pl, pl_up, pl_dn, _ = self.access_wait(pc, P["speed"], "chỗ thả", pre=pre, grasp=None)
            except PlanFail as e:
                extra = P.get("lift_extra", 60)
                print(f"  {e}\n    -> nhấc thêm {extra} mm rồi thử lại")
                try:
                    self.straight([0, 0, extra], P["speed_slow"], min_mm=10.0)
                except Fail as e2:
                    print(f"  không nhấc thêm được ({e2})")
                R_pl, pl_up, pl_dn, _ = self.access(pc, P["speed"], "chỗ thả", grasp=None)
            self.say("hạ thẳng xuống chỗ thả", "lower")
            for att in range(3):
                try:
                    self.straight(pl_dn - pl_up, P["speed_slow"], precise=True)
                    self._flee_before_grip(pl_dn - pl_up, "nhả vật")
                    break
                except Fail as e:
                    if att == 2 or self.line == "moveit":
                        raise
                    print(f"  {e}\n    -> chọn lại tư thế thả với cảnh hiện tại (lần {att + 1})")
                    R_pl, pl_up, pl_dn, _ = self.access_wait(pc, P["speed"], "chỗ thả", grasp=None)
            place_center = np.array([px, py, self.floor_z_mm + sz / 2.0])
            self._ghost_anchor = (place_center, size, pyaw)      # vật đã chạm ván: camera có thể báo nó là vật cản trước khi kẹp mở
            rel = min(P["open"], width / 2.0 + RELEASE_MM)
            self.say(f"nhả vật ({rel:.1f} mm, mỗi ngón cách mặt vật {rel - width / 2.0:.0f} mm)", "release")
            self.gripper(rel)
            self.say(f"tháo '{obj_id}' khỏi tay (vật ở lại chỗ thả)")
            self.sc.detach(obj_id)
            self.attached_now = False
            self.mp.scene_changed()

            self.set_target(place_center, size)
            retreat_ghosts = self.target_ghost_obstacles(place_center, size, yaw_deg=pyaw)
            self._ghost_ids = retreat_ghosts
            self.excl = (obj_id,) + retreat_ghosts
            self.say(f"rút thẳng lên {P['approach']} mm", "retreat")
            try:
                with self.mp.no_settle():                # ngay sau là đoạn về home
                    self.straight(
                        [0, 0, P["approach"]],
                        P["speed_slow"],
                        min_mm=P["min_lift"],
                        on_path=self.prefetch_home if go_home else None,
                    )
            except Fail as e:
                if abs(R_pl[2, 2]) >= 0.9:
                    raise
                print(f"  rút thẳng lên không được ({e}), rút ngược dọc trục tool")
                self.straight(-R_pl[:, 2] * P["approach"], P["speed_slow"], min_mm=P["min_lift"])

            self._ghost_anchor = None
            self._ghost_ids = ()
            self.excl = ()
            if go_home:
                self.say("về home", "home")
                self._when_clear(lambda: self.check(self.go_retry([0.0] * len(ARM_JOINTS), P["speed"]), "về home"))
                if settle_home:
                    ran, e0, e1 = self.mp.settle_to([0.0] * len(ARM_JOINTS))
                    if ran:
                        print(f"  chỉnh cuối về home: J1–J6 lệch {e0:.3f}° → {e1:.3f}°")
                p1, R1 = self.mp.pose(FRAME)
                print(f"\nXONG chu trình '{obj_id}'. tool ({FRAME}): {fmt(p1, R1)}")
        finally:
            self._ghost_anchor = None
            self._ghost_ids = ()
            self.excl = ()


# ------------------------------------------------------------------ điều phối CLI gọn gàng
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="pick_place")
    ap.add_argument("--file", default=None, help="scene.yaml (mặc định trong package)")
    ap.add_argument("--scene", default=None, help="tên kịch bản trong config/scenes; 'list' để liệt kê")
    ap.add_argument("--object", default=None, help="id vật (mặc định: vật đầu tiên trong objects)")
    ap.add_argument("--place", default=None, help="tên chỗ thả trong places (mặc định: chỗ đầu tiên)")
    ap.add_argument("--place-xy", type=float, nargs="+", metavar="x y [yaw]", help="chỗ thả (mm, độ), hệ world")
    ap.add_argument("--no-load", action="store_true", help="không nạp lại scene.yaml")
    ap.add_argument("--step", action="store_true", help="chờ Enter trước mỗi bước")
    ap.add_argument("--hmi-confirm", action="store_true", help="với --from-yolo: chờ xác nhận trên màn hình Unity trước khi gắp mỗi vật")
    ap.add_argument("--grasp", choices=list(GRASP_MODES), default=None,
                    help="top: từ trên | side: từ bên hông | auto: tự chọn. Ghi đè pick.grasp và pick.grasp_rpy của kịch bản")
    ap.add_argument("--rpy", type=float, nargs="+", metavar="roll pitch [yaw]", help="hướng gripper cố định khi gắp")
    ap.add_argument("--line", choices=["own", "cbf", "paper", "moveit"], default="cbf", help="luật đi thẳng")
    ap.add_argument("--global", dest="glob", choices=["ompl", "cbf", "ompl+cbf", "cbf+plan"], default="cbf+plan",
                    help="luật đi xa; cbf+plan: bộ lập đường tự viết trên CBF-QP, không dùng OMPL")
    ap.add_argument("--alpha", type=float, default=None, help="CBF-QP: α (1/s)")
    ap.add_argument("--e-track", type=float, default=None, help="CBF-QP: sai số bám e_bám (mm)")
    ap.add_argument("--null", choices=["on", "off"], default="on", help="null-space trong đoạn đi thẳng: on = chỉ dùng khi đường êm sát giới hạn khớp / kỳ dị; off = không bao giờ")
    ap.add_argument("--place-rpy", type=float, nargs="+", metavar="roll pitch [yaw]", help="hướng gripper cố định khi thả")
    ap.add_argument("--planner", default=None, choices=["RRTConnect", "RRTstar", "BITstar", "ompl:RRTConnect", "ompl:RRTstar"])
    ap.add_argument("--planner-time", type=float, default=None, help="thời gian tối ưu RRTstar / BITstar (s)")
    ap.add_argument("--no-smooth", action="store_true", help="tắt làm mượt đường đi xa")
    ap.add_argument("--no-prefetch", action="store_true", help="tắt lập trước trong luồng nền")
    ap.add_argument("--squeeze", type=float, default=None, help="siết thêm mỗi ngón (mm, mặc định 0: vật 28 mm đóng ở 2020 µs; mỗi mm thêm khoảng 31 µs)")
    ap.add_argument("--j1-takeup", type=float, default=None, metavar="ĐỘ",
                    help="quay lấy rơ J1 trước khi hạ, rồi khoá J1 (độ, trong -3..3; dấu = chiều vào đích; 0 = tắt; mặc định 1.5)")
    ap.add_argument("--max-tilt", type=float, default=None, help="góc nghiêng tối đa từ trên (độ; hộp cao nên dùng 15)")

    # Tham số thị giác YOLO-seg (Phần F)
    ap.add_argument("--from-yolo", action="store_true", help="nhận vật gắp trực tiếp từ /targets/json")
    ap.add_argument("--targets-topic", default="/targets/json", help="topic JSON từ yolo_detector")
    ap.add_argument("--target-class", default=None, help="lọc tên lớp vật gắp (trống = mọi lớp)")
    ap.add_argument("--target-min-conf", type=float, default=0.5, help="ngưỡng tin cậy YOLO")
    ap.add_argument("--target-timeout", type=float, default=5.0, help="thời gian chờ khóa vật ổn định (s)")
    ap.add_argument("--target-max-age", type=float, default=0.35, help="tuổi tối đa từ lúc thu ảnh của /targets/json (s)")
    ap.add_argument("--target-lock-frames", type=int, default=4, help="số khung liên tiếp lấy trung vị khóa vật")
    ap.add_argument("--target-settle", type=float, default=0.3, help="thời gian lắng sau khi về home (s)")
    ap.add_argument("--target-select", choices=["nearest", "conf"], default="nearest", help="ưu tiên gần đế robot | tin cậy cao")
    ap.add_argument("--target-size", type=float, nargs=3, metavar=("W", "D", "H"), default=None,
                    help="kích thước danh định (mm, vd 28 28 92) — tự khớp tư thế đứng/nằm và căn đáy khít mặt ván")
    ap.add_argument("--reach-mm", type=float, nargs=2, default=[80.0, 560.0], metavar=("RMIN", "RMAX"))
    ap.add_argument("--no-snap-floor", action="store_true", help="không căn đáy vật YOLO về pick.floor_z")
    ap.add_argument("--loop", action="store_true", help="chạy lặp gắp lần lượt tới khi hết vật trên bàn")
    ap.add_argument("--max-picks", type=int, default=10, help="số vật tối đa trong --loop")
    ap.add_argument("--place-offset", type=float, nargs=2, default=[0.0, 0.0], metavar=("DX", "DY"),
                    help="--loop: ô thả kế tiếp cách ô trước (mm). Mặc định 0 0: mọi vật vào cùng chỗ thả cố định, còn vật ở đó thì dừng")
    ap.add_argument("--place-ignore-radius", type=float, default=30.0,
                    help="bán kính bỏ qua vật YOLO quanh điểm đã thả (mm; tự mở rộng nếu vật nằm ngang)")
    ap.add_argument("--stop-on-fail", action="store_true", help="trong --loop: dừng ngay khi 1 vật không tìm được đường")
    ap.add_argument("--vision-gate", choices=["auto", "on", "off"], default="auto",
                    help="chặn chuyển động khi luồng vật cản camera không tươi (auto: bật nếu thấy vision_scene_sync)")
    ap.add_argument("--vision-wait", type=float, default=3.0, help="chờ tối đa (s) cho luồng vật cản tươi lại")
    ap.add_argument("--online", action="store_true",
                    help="giai đoạn 3: chạy mọi đoạn bằng CBF-QP trực tuyến 100 Hz (vật cản động, SSM ISO 10218-2)")
    ap.add_argument("--online-always", action="store_true",
                    help="với --online: chạy MỌI đoạn bằng CBF-QP trực tuyến (mặc định: lai — chỉ khi có vật cản động ở gần)")
    ap.add_argument("--no-escape", action="store_true", help="--online: bỏ phần chọn hướng né trước (escape.py), chỉ còn CBF-QP từng chu kỳ (để so sánh)")
    ap.add_argument("--online-stop", type=float, default=None, help="thời gian hãm về đích khi trực tuyến (s, 0.3..3; mặc định 0.8)")
    ap.add_argument("--online-speed", type=float, default=None, help="tốc độ tiến dọc đường khi trực tuyến (rad/s; mặc định 0.4)")
    ap.add_argument("--speed", type=pct_speed, default=None, metavar="0.05..1",
                    help="nạp trước: tốc độ các đoạn đi xa (thay cho pick.speed của scene)")
    ap.add_argument("--speed-slow", type=pct_speed, default=None, metavar="0.05..1",
                    help="nạp trước: tốc độ các đoạn đi thẳng hạ / nhấc (thay cho pick.speed_slow của scene)")
    ap.add_argument("--obstacles-topic", default="/obstacles/json", help="nguồn vật cản động (camera / dyn_obstacle_sim)")
    return ap


def resolve_scene_and_place(a):
    if a.scene:
        sdir = os.path.join(os.path.dirname(default_scene_file()), "scenes")
        names = sorted(f[:-5] for f in os.listdir(sdir) if f.endswith(".yaml")) if os.path.isdir(sdir) else []
        if a.scene == "list":
            for n in names:
                with open(os.path.join(sdir, n + ".yaml"), encoding="utf-8") as f:
                    print(f.readline().lstrip("# ").strip())
            return None, None, None, 0
        if a.scene not in names:
            print(f"không có kịch bản '{a.scene}' trong {sdir}")
            return None, None, None, 2
        a.file = os.path.join(sdir, a.scene + ".yaml")

    cfg = load_yaml(a.file)
    obj = a.object or ((cfg.get("objects") or [{}])[0].get("id"))
    if a.place_xy:
        place = (a.place_xy + [0.0, 0.0])[:3] if len(a.place_xy) >= 2 else None
    else:
        places = cfg.get("places") or {}
        name = a.place or (next(iter(places)) if places else None)
        place = (list(places.get(name, [])) + [0.0, 0.0, 0.0])[:3] if name in places else None
    if (not a.from_yolo and not obj) or place is None:
        print("thiếu vật (--object hoặc --from-yolo) hoặc chỗ thả (--place / --place-xy)")
        return None, None, None, 2
    return cfg, obj, place, None


def configure_planner(mp: MovePose, pp: PickPlace, a):
    if a.squeeze is not None:
        pp.p["squeeze"] = float(a.squeeze)
    if a.j1_takeup is not None:
        pp.p["j1_takeup"] = float(a.j1_takeup)
    if not abs(float(pp.p.get("j1_takeup") or 0.0)) <= 3.0:                  # nan cũng rơi vào đây
        raise Fail(f"j1_takeup = {pp.p['j1_takeup']}: phải trong -3..3 độ")
    if a.max_tilt is not None:
        pp.p["max_tilt"] = float(a.max_tilt)
    pp.use_prefetch = not a.no_prefetch and not a.step
    if a.no_smooth:
        mp.smooth_far = False
    if a.planner:
        mp.planner = a.planner
    if a.planner_time:
        mp.planner_time = a.planner_time
    pp.line = a.line
    pp.glob = a.glob
    mp.line_method = a.line if a.line != "moveit" else "own"
    if a.alpha is not None:
        mp.cbf_params.alpha = a.alpha
    if a.e_track is not None:
        mp.cbf_params.e_track = a.e_track / 1000.0
    if a.line == "cbf":
        cp = mp.cbf_params
        print(
            f"CBF-QP: α = {cp.alpha:.2f} /s, d_s = {cp.d_safe * 1000:.1f} mm (d₀ {cp.d0 * 1000:.0f} + e_bám "
            f"{cp.e_track * 1000:.0f}), τ = {cp.tau * 1000:.0f} ms → α hiệu dụng {cp.alpha_eff:.2f} /s"
        )
    if pp.j1_step():
        print(f"độ rơ J1: vào đích theo chiều {'dương' if pp.j1_step() > 0 else 'âm'} (quay lấy rơ {abs(pp.p['j1_takeup']):g}°), giữ J1 khi hạ")
    if a.null == "off":
        mp.null_w = kin.NullWeights(**kin.NULL_OFF)
    if a.online:
        from robot7dof_bridge.online_cbf import OnlineParams
        from robot7dof_bridge.online_exec import OnlineExec
        op = OnlineParams()
        op.cbf.alpha, op.cbf.e_track, op.cbf.tau = mp.cbf_params.alpha, mp.cbf_params.e_track, mp.cbf_params.tau
        op.use_escape = not a.no_escape
        if a.online_speed:
            op.v_path = float(a.online_speed)
        if a.online_stop:
            op.ramp_stop_s = min(3.0, max(0.3, float(a.online_stop)))
        mp.online = OnlineExec(mp, op, obstacles_topic=a.obstacles_topic)
        mp.online.auto = not a.online_always
        print(("LAI: quỹ đạo nạp trước, chuyển sang " if mp.online.auto else "TRỰC TUYẾN mọi đoạn: ")
              + f"CBF-QP {1 / mp.online.p.dt:.0f} Hz, d_s động = {1000 * (op.cbf.d_safe + op.z_d):.0f} mm + v·(τ + v/2a), "
              f"SSM T_r = {op.ssm.T_r * 1000:.0f} ms, a_dừng = {op.ssm.a_stop} m/s², nguồn vật cản {a.obstacles_topic}")


def _main():
    a = build_parser().parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    cfg, obj, place, exit_code = resolve_scene_and_place(a)
    if exit_code is not None:
        return exit_code

    # Không để rclpy bắt Ctrl+C: nó đóng ROS trước, chương trình không còn gọi được lệnh dừng và robot chạy nốt quỹ đạo không ai giám sát
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, signal.default_int_handler)
    mp, sc = MovePose(), SceneClient("pick_place_scene")
    yolo_cli = YoloTargetClient(mp, topic=a.targets_topic, max_age_s=a.target_max_age) if a.from_yolo else None
    ex = make_executor()
    ex.add_node(mp)
    ex.add_node(sc)
    task_pub = None

    def spin():
        try:
            ex.spin()
        except rclpy.executors.ExternalShutdownException:   # Ctrl+C: rclpy tự đóng trước, không phải lỗi
            pass

    th = threading.Thread(target=spin, daemon=True)
    th.start()
    try:
        if not a.no_load:
            if a.from_yolo:
                base_objs = objects_from_yaml({**cfg, "objects": []})
                gone = load_scene_preserve(sc, base_objs, preserve_prefixes=("cam_obs_",))
                print(
                    f"đã nạp scene nền ({len(base_objs)} đối tượng, giữ nguyên cam_obs_*)"
                    + (f", xoá {', '.join(gone)}" if gone else "")
                )
            else:
                if obj in sc.attached_objects():
                    sc.detach(obj)
                objs = objects_from_yaml(cfg)
                # GIỮ vật cản từ camera (cam_obs_*): sc.load() xóa mọi thứ không có trong file, làm robot lập kế
                # hoạch trên cảnh thiếu vật cản thật tới khi vision_scene_sync tự nạp lại (tới ~2 s)
                gone = load_scene_preserve(sc, objs, preserve_prefixes=("cam_obs_",))
                print(f"đã nạp scene ({len(objs)} đối tượng, giữ nguyên cam_obs_*)" + (f", xoá {', '.join(gone)}" if gone else ""))

        mp.current_state()
        if os.environ.get("ROBOT7DOF_LOOP", "1/1").split("/")[0] in ("", "1"):
            mp.resume()                                      # người dùng vừa gõ lệnh chạy; lượt 2 trở đi của pick_loop thì không
        bad = mp.robot_problem()                             # v0.29: hỏi trước khi lập kế hoạch, thay vì CONTROL_FAILED sau đó
        if bad:
            raise Fail(bad)
        mode = a.grasp or (cfg.get("pick") or {}).get("grasp", "top")
        if mode not in GRASP_MODES:
            raise Fail(f"pick.grasp = '{mode}' không hợp lệ (chọn {' | '.join(GRASP_MODES)})")
        rpy = None
        if a.rpy is not None:
            if a.grasp is not None:
                print(f"--rpy và --grasp {a.grasp} mâu thuẫn nhau: chỉ dùng một trong hai")
                return 2
            if len(a.rpy) not in (2, 3):
                print("--rpy cần 2 số (roll pitch) hoặc 3 số (roll pitch yaw)")
                return 2
            rpy = (a.rpy[0], a.rpy[1], a.rpy[2] if len(a.rpy) == 3 else None)
        elif a.grasp is None and (cfg.get("pick") or {}).get("grasp_rpy") is not None:
            g = list(cfg["pick"]["grasp_rpy"])
            rpy = (g[0], g[1], g[2] if len(g) > 2 else None)
        place_rpy = a.place_rpy or (cfg.get("pick") or {}).get("place_rpy")
        if place_rpy is not None and len(place_rpy) < 2:
            raise Fail("--place-rpy cần ít nhất roll và pitch")
        place_rpy_list = [float(v) for v in place_rpy] if place_rpy is not None else None

        pp = PickPlace(mp, sc, cfg, a.step)
        pp.set_speed(a.speed, a.speed_slow)
        if not (a.online and a.online_always):
            print(f"tốc độ nạp trước: đi xa {pp.p['speed']:g}, đi thẳng {pp.p['speed_slow']:g} (× giới hạn khớp)")
        pp.scene_name = os.path.splitext(os.path.basename(str(a.file)))[0]
        configure_planner(mp, pp, a)
        pp.vision.setup(mp, a.vision_gate, a.vision_wait)
        mp.vision_gate = pp.vision                            # canh cả TRONG lúc chạy, không chỉ trước mỗi bước
        if mp.online is not None:
            mp.online.p.hold_when_blind = pp.vision.enabled
        task_pub = TaskPublisher(mp, pp)

        t0 = time.time()
        mp.rec = []
        if a.from_yolo:
            picked_ids = run_yolo_cycles(mp, sc, pp, yolo_cli, a, place, mode, rpy, place_rpy_list)
        else:
            pp.run(obj, list(place), mode, rpy, place_rpy_list, go_home=True, settle_home=True)
            picked_ids = [obj]

        print_statistics(mp, pp, a, picked_ids or [obj or "yolo_target"], time.time() - t0, len(picked_ids))
        mp.rec = None
        return 0
    except Stopped as e:
        print(f"\nDỪNG: {e}")
        try:
            att = sc.attached_objects()
        except (RuntimeError, TimeoutError):
            att = {}
        if att:
            print(f"  lưu ý: đang kẹp {', '.join(att)}. Chạy lại pick_place sẽ MỞ KẸP ngay ở bước 1: đỡ vật trước.")
        return STOP_EXIT
    except Fail as e:
        print(f"\nDỪNG: {e}")
        try:
            att = sc.attached_objects()
            if att:
                print(f"  lưu ý: {', '.join(att)} vẫn đang gắn vào tay (chạy `scene clear` hoặc chạy lại pick_place)")
        except (RuntimeError, TimeoutError):
            pass
        return 1
    except (RuntimeError, TimeoutError) as e:
        print(f"\nlỗi: {e}")
        return 1
    except KeyboardInterrupt:
        try:
            ok = mp.halt()
        except (RuntimeError, TimeoutError, KeyboardInterrupt):
            ok = False
        print("\nDỪNG: người dùng huỷ" + (", robot dừng tại chỗ" if ok else ". CẢNH BÁO: không gửi được lệnh dừng, robot có thể còn chạy"))
        return 1
    finally:
        if task_pub is not None:
            task_pub.close()
        ex.shutdown()
        th.join(timeout=2.0)
        mp.destroy_node()
        sc.destroy_node()
        rclpy.try_shutdown()


def main():
    """Chạy _main rồi thoát. Dừng giữa chừng thì luồng lập trước có thể còn đang ở trong lõi C++: để Python tự đóng lúc đó sẽ in
    "terminate called without an active exception" (Aborted) và mất mã thoát, nên thoát thẳng."""
    code = _main()
    left = [t for t in threading.enumerate() if t.name.startswith("prefetch")]
    for t in left:
        t.join(timeout=1.0)
    if any(t.is_alive() for t in left):
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(int(code or 0))
    return code


if __name__ == "__main__":
    sys.exit(main())