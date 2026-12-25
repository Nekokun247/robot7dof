#!/usr/bin/env python3
"""
pick_place - gắp vật và thả vào chỗ đặt, tránh vật cản tĩnh/bán tĩnh/động (Giai đoạn 6, Phần F - v4).

Chế độ tĩnh (scene.yaml):
  ros2 run robot7dof_bridge pick_place
  ros2 run robot7dof_bridge pick_place --object cube --place place_a

Chế độ thị giác YOLO-seg (/targets/json, Phần F):
  ros2 run robot7dof_bridge pick_place --from-yolo --target-size 28 28 92 --squeeze 2.0 --max-tilt 15 --place-xy 250 -160
  ros2 run robot7dof_bridge pick_place --from-yolo --target-size 28 28 92 --squeeze 2.0 --max-tilt 15 --place-xy 250 -160 --loop --place-offset 0 45
"""
from __future__ import annotations

import argparse
import dataclasses
import builtins
import itertools
import json
import math
import os
import re
import signal
import sys
import threading
import time
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Callable, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.duration import Duration as RclDuration
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

from robot7dof_bridge import kin
from robot7dof_bridge.cycle_timer import CycleTimer
from robot7dof_bridge.move_pose import ARM_JOINTS, ERR, MovePose, fmt, make_executor, mat_to_quat, rpy_to_mat
from robot7dof_bridge.pick_safety import STOP_EXIT, Fail, Stopped, VisionGate, ghost_overlap_frac
from robot7dof_bridge.scene import SceneClient, default_scene_file, load_yaml, obj_pose_mm, objects_from_yaml
from robot7dof_bridge.target_vision import (
    TargetFilterConfig,
    YoloTargetClient,
    box_2d_clear,
    load_scene_preserve,
    remove_from_scene,
    sync_target_to_scene,
)

FRAME = "world"
FINGER = "right_joint"
FINGER_MIMIC = "left_joint"
DEF_PICK = dict(
    approach=80,
    grasp_depth=25,
    lift=80,
    squeeze=4.0,
    open=25,
    speed=0.3,
    speed_slow=0.1,
    max_tilt=30,
    min_lift=30,
)
FINGER_MIN_MM, FINGER_MAX_MM = 5.0, 30.0
GRASP_MODES = ("top", "side", "auto")
KIND_NAME = {"top": "trên", "side": "hông"}

LINE_NAME = {"own": "IK vi phân tự viết", "cbf": "CBF-QP", "paper": "luật bài báo ICMT2025"}
RELEASE_MM = 4.0
PLACE_ALIGN_MM = 60.0
EVAL_FIRST = 5
EVAL_CAP = 24                       # --grasp auto: vòng chấm điểm đầu xét tối đa chừng này hướng của một kiểu gắp
EVAL_TRIES = 3                      # --grasp auto: số lần gieo IK mỗi hướng ở vòng đầu (một kiểu gắp: 6)
RANK_TOP = 2
DEFER_TIME_S = 15.0
PLACE_CLEARANCE_MM = 2.0
REUSE_TOL = np.radians([1.5] * 6 + [3.0])
ATTACH_GAP_MM = 1.0
PREFETCH_TOL = np.radians([2.0] * 6 + [4.0])

_TL = threading.local()


def print(*a, **k):  # noqa: A001
    buf = getattr(_TL, "buf", None)
    if buf is not None and k.get("file") is None:
        buf.append(k.get("sep", " ").join(str(x) for x in a))
        return
    builtins.print(*a, **k)


def new_count():
    """Bộ đếm của một lần chọn tư thế; by_kind = số lần lập đường xa hỏng theo kiểu gắp."""
    return SimpleNamespace(tried=0, n_ik=0, plan_fail=0, last_err=None, by_kind={})


def grasp_kind(R):
    """Kiểu gắp suy từ trục tiến của tool: chúi xuống hơn ~49° so với mặt ngang là gắp từ trên."""
    return "top" if R[2, 2] < -0.75 else "side"


@dataclass(frozen=True)
class GraspRef:
    """Vật đang gắp, dùng để chấm chất lượng kẹp. Không đổi sau khi tạo (luồng lập trước đọc cùng lúc)."""

    axes: Optional[tuple]                       # ba trục của hộp; None = trụ tròn (kẹp hướng nào cũng phẳng)
    center: tuple
    size: tuple
    yaw: float
    auto: bool = False                          # so gắp trên với gắp hông: tính điểm trọng tâm, kiểm tra trước chỗ thả
    place_ok: Optional[Callable] = None         # place_ok(R, đầu ngón mm) -> có nghiệm IK ở chỗ thả hay không

    def kind(self, R):
        return grasp_kind(R) if self.auto else ""

    def lever_mm(self, R, tip_mm):
        return kin.grasp_lever_mm(R, tip_mm, self.center, self.size, self.yaw)


class Prefetch:
    """Tính trước phương án tới điểm chờ trong luồng nền với bộ tham số bất biến (không race condition)."""

    def __init__(self, pp, cands, what, after_mm, q, joints=None, excl=None, grasp=None, ghost_ids=()):
        self.pp, self.what = pp, what
        self.excl = tuple(pp.excl if excl is None else excl)
        self.grasp = grasp
        self.ghost_ids = tuple(ghost_ids)
        self.cnt = new_count()
        self.gen = pp.access_options(
            cands, what, after_mm, self.cnt, excl=self.excl, grasp=self.grasp
        )
        self.q = np.asarray(q, float)
        self.joints = dict(joints or {})
        self.first, self.err, self.buf, self.version = None, None, [], None
        self.t0, self.t_used = time.time(), 0.0
        self.done = threading.Event()
        self.mp = pp.mp
        threading.Thread(target=self._run, daemon=True, name="prefetch").start()

    def _run(self):
        _TL.buf = self.buf
        try:
            with self.mp.assume(self.q, self.joints):
                if self.mp.geom_mode == "inproc":
                    self.mp.mirror.refresh()
                self.version = self.mp.mirror.geom.version
                self.first = next(self.gen, None)
                if self.first is not None:
                    self.pp.prepare_global(self.first[6], excl=self.excl, ghost_ids=self.ghost_ids)
                    self.pp._note_plans(self.what, self.first, self.q)
        except BaseException as e:  # noqa: BLE001
            self.err = e
        finally:
            _TL.buf = None
            self.t_used = time.time() - self.t0
            self.done.set()

    def take(self, pp):
        t_w = time.time()
        self.done.wait()
        waited = time.time() - t_w
        for line in self.buf:
            builtins.print(line)
        why = ""
        if self.err is not None:
            why = f"lỗi khi lập trước ({type(self.err).__name__}: {self.err})"
        elif self.first is None:
            why = "lập trước không ra phương án"
        else:
            if self.mp.geom_mode == "inproc":
                self.mp.mirror.refresh()
            if self.mp.mirror.geom.version != self.version:
                why = "Planning Scene đã đổi trong lúc lập trước"
            dq = np.abs(self.mp.arm_q() - self.q)
            if not why and np.any(dq > PREFETCH_TOL):
                why = f"tư thế thật lệch tư thế giả định {np.degrees(dq.max()):.1f}°"
        if why:
            builtins.print(f"  (bỏ kết quả lập trước: {why}; lập lại)")
            return None
        builtins.print(f"  (dùng kết quả lập trước: tính {self.t_used:.1f} s, chờ thêm {waited:.1f} s)")
        return self.gen, self.first, self.cnt


class PlanFail(Fail):
    """Có tư thế hợp lệ nhưng bộ lập đường đi xa không lập được đường tới."""


def pct_speed(s):
    v = float(s)
    if not 0.05 <= v <= 1.0:                                 # nan cũng rơi vào đây
        raise argparse.ArgumentTypeError(f"{s}: tốc độ phải trong 0.05..1")
    return v


class PickPlace:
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
        q = max(FINGER_MIN_MM, min(mm, FINGER_MAX_MM)) / 1000.0
        self.check(
            self.mp.go_joints([q], 0.5, False, group="gripper", joints=[FINGER], replan=False, tol=1e-4),
            f"gripper {mm:.1f} mm",
        )

    def _tilts_with_deg(self, R, axes=("y", "x"), flips=(0.0, math.pi), signs=(1, -1)):
        """Sinh (góc_nghiêng_độ, nhãn, R_mới) không cần parse lại chuỗi."""
        out = []
        tilts = [0] + [t for t in (15, 30, 45) if t <= self.p["max_tilt"]]
        for t in tilts:
            for ax in axes:
                for sg in signs:
                    if t == 0 and (ax != axes[0] or sg != signs[0]):
                        continue
                    a = math.radians(sg * t)
                    T = rpy_to_mat(0, a, 0) if ax == "y" else rpy_to_mat(a, 0, 0)
                    for flip in flips:
                        lb = (
                            (f"chúi xuống {t}°" if signs == (1,) else f"nghiêng {sg * t:+d}° quanh {ax} tool")
                            if t
                            else "không nghiêng"
                        )
                        out.append((t, lb, R @ rpy_to_mat(0, 0, flip) @ T))
        return out

    def tilts(self, R, axes=("y", "x"), flips=(0.0, math.pi), signs=(1, -1)):
        return [(lb, Rc) for _, lb, Rc in self._tilts_with_deg(R, axes=axes, flips=flips, signs=signs)]

    def _cand_sols(self, cands, excl, grasp=None):
        tries = 6 if len(cands) > 3 else 16

        def solve(c, n=None):
            dn = np.asarray(c[3], float) / 1000.0
            return self.mp.solve_ik(FRAME, dn, c[1], tries=n or tries, perturb=1.0, all_solutions=True) or []

        if self.line == "moveit":
            for c in cands:
                yield c, solve(c)
            return
        t_end = time.time() + DEFER_TIME_S
        n_rank = 6 if tries > 6 else 4

        def score(c, n=None):
            sols = solve(c, n)
            if not sols:
                return None
            ranked = self.mp.rank_solutions(
                sols[: max(n_rank, 6) if n == 16 else n_rank], exclude=excl, with_score=True, top=RANK_TOP
            )
            _, tier, pen, info = ranked[0]
            if grasp is not None:
                info = dict(info, lever_mm=grasp.lever_mm(c[1], c[3]))
                if grasp.axes is not None:
                    info["grasp_deg"] = kin.grasp_misalignment_deg(c[1], grasp.axes)
                    pen += kin.grasp_penalty(info["grasp_deg"])
                if grasp.auto:
                    pen += kin.com_penalty(info["lever_mm"])
            return tier, pen, c, [r[0] for r in ranked], info

        kind = grasp.kind if grasp is not None else (lambda _R: "")
        n_ok, n_seen = {}, {}
        for c in cands:
            n_ok[kind(c[1])] = n_seen[kind(c[1])] = 0

        def enough(k):                       # nhiều kiểu gắp: không sa lầy ở một kiểu không với tới
            return n_ok[k] >= EVAL_FIRST or (len(n_ok) > 1 and n_seen[k] >= EVAL_CAP)

        scored, rest, missed, good, any0 = [], list(cands), [], False, False
        while rest:
            short = {k for k in n_ok if not enough(k)}
            i = next((i for i, c in enumerate(rest) if kind(c[1]) in short), None)
            if i is None:                    # mọi kiểu đã đủ: chỉ xét thêm khi chưa có hướng nào tốt
                if good or time.time() >= t_end:
                    break
                i = 0
            c = rest.pop(i)
            n_seen[kind(c[1])] += 1
            sc = score(c, EVAL_TRIES if len(n_ok) > 1 else None)
            if sc is not None:
                n_ok[kind(c[1])] += 1
                scored.append(sc)
                good |= sc[0] == 0 and sc[4]["margin_deg"] >= kin.M_GOOD_DEG
            elif len(n_ok) > 1:
                missed.append(c)             # vòng đầu gieo IK ít lần: còn cơ hội ở lượt sau, với đủ số lần gieo
        rest += missed
        scored.sort(key=lambda s: s[:2])
        if len(scored) > 1:
            b = scored[0][4]
            print(
                f"  (chấm điểm {len(scored)} hướng; tốt nhất: khớp cách giới hạn {b['margin_deg']:.0f}°, "
                f"đổi dáng {math.degrees(b['shape_rad']):.0f}°, khâu cách nhau ≥ {b['self_mm']:.0f} mm, "
                + (
                    f"thân tay cách vật cản {b['obst_mm']:.0f} mm"
                    if b["obst_mm"] < 59.5
                    else "thân tay cách vật cản ≥ 60 mm"
                )
                + (f", kẹp lệch mặt vật {b['grasp_deg']:.0f}°" if "grasp_deg" in b else "")
                + (f", đòn trọng tâm {b['lever_mm']:.0f} mm)" if "lever_mm" in b else ")")
            )
        if grasp is not None and grasp.auto:
            for k in n_ok:
                s = next((s for s in scored if kind(s[2][1]) == k), None)
                print(f"    gắp từ {KIND_NAME[k]}: xét {n_seen[k]} hướng, {n_ok[k]} có nghiệm" + (
                    f", tốt nhất {s[1]:.2f} điểm phạt{' (sát giới hạn khớp)' if s[0] else ''}: khớp {s[4]['margin_deg']:.0f}°, "
                    f"đổi dáng {math.degrees(s[4]['shape_rad']):.0f}°, vật cản {s[4]['obst_mm']:.0f} mm, đòn {s[4]['lever_mm']:.0f} mm"
                    if s else ""))
        deferred = [s for s in scored if s[0] > 0]
        for s in scored:
            if s[0] == 0:
                any0 = True
                yield s[2], s[3]
        for c in rest:
            sc = score(c)
            if sc is None:
                continue
            if sc[0] == 0 or time.time() > t_end:
                any0 |= sc[0] == 0
                yield sc[2], sc[3]
            else:
                deferred.append(sc)
        if not any0 and tries < 16 and deferred:
            print("  (chưa có hướng nào có mọi khớp cách giới hạn >= 8°: tìm lại nghiệm IK kỹ hơn)")
            for c in cands:
                sc = score(c, 16)
                if sc is not None and sc[0] == 0:
                    yield sc[2], sc[3]
        if deferred:
            print(
                f"  (không còn hướng nào có mọi khớp cách giới hạn >= {kin.M_HARD_DEG:.0f}°; thử {len(deferred)} "
                "hướng còn lại, điểm tốt trước)"
            )
            for s in sorted(deferred, key=lambda s: s[:2]):
                yield s[2], s[3]

    def prefetch(self, cands, what, after_mm, q, finger_mm, excl=None, grasp=None, ghost_ids=()):
        if not self.use_prefetch or self.line == "moveit":
            return None
        v = max(FINGER_MIN_MM, min(finger_mm, FINGER_MAX_MM)) / 1000.0
        names = set(self.mp.joint_values())
        joints = {n: v for n in (FINGER, FINGER_MIMIC) if n in names}
        return Prefetch(
            self, cands, what, after_mm, q, joints,
            excl=excl, grasp=grasp, ghost_ids=ghost_ids,
        )

    def access_options(self, cands, what, after_mm, cnt, excl=None, grasp=None):
        excl = tuple(self.excl if excl is None else excl)
        weak = []
        lazy, final = [], [False]
        fn_goal = self.mp.dist_fn(excl) if self.line == "cbf" else None
        auto = grasp is not None and grasp.auto

        def stop(R):                         # kiểu gắp này đã hỏng đủ số lần lập đường xa
            return cnt.by_kind.get(grasp.kind(R) if auto else "", 0) >= self.max_plan_fail


        def cand_iter():
            yield from self._cand_sols(cands, excl, grasp=grasp)
            final[0] = True
            if lazy:
                print(f"  (xét {len(lazy)} nghiệm đã hoãn vì điểm đích cách vật cản < d_s)")
                yield from lazy

        for c_, sols in cand_iter():
            label, Rc, p_up_mm, p_dn_mm, data = c_
            cnt.n_ik += bool(len(sols)) and not final[0]
            if stop(Rc):
                if all(stop(c[1]) for c in cands):
                    break                    # mọi kiểu đã hết lượt: không giải IK thêm cho các hướng còn lại
                continue
            up = np.asarray(p_up_mm, float) / 1000.0
            dn = np.asarray(p_dn_mm, float) / 1000.0
            queue = [(q, False) for q in sols[: 3 if len(cands) > 3 else 6]]
            qi = 0

            def polish(q_dn, polished):
                if self.line != "cbf" or polished:
                    return
                r = self.mp.polish_clearance(q_dn, exclude=excl)
                if r is not None:
                    print(
                        f"    -> nắn tư thế dư: khoảng cách tại {what} {r[1] * 1000:.0f} -> "
                        f"{r[2] * 1000:.0f} mm, xét lại"
                    )
                    queue.append((r[0], True))

            deferred_here = []
            while qi < len(queue):
                q_dn, polished = queue[qi]
                qi += 1
                if fn_goal is not None and not final[0] and not polished:
                    d_goal = min((x.d for x in fn_goal(q_dn)), default=1.0)
                    if d_goal < self.mp.cbf_params.d_safe:
                        deferred_here.append(q_dn)
                        continue
                after_ok, approach_path, approach_info, approach_goal = None, None, None, None
                lift = (None, None)
                if self.line != "moveit":
                    r_up = self.mp.line_own(FRAME, up, Rc, start_q=q_dn, exclude=excl)
                    cnt.tried += 1
                    if not r_up.ok:
                        print(
                            f"  tư thế thứ {cnt.tried} ({label}): đi thẳng tới {what} chỉ được "
                            f"{r_up.fraction * 100:.0f} % ({r_up.reason})"
                        )
                        continue
                    ok_r, why_r = self.mp.robust_valid(q_dn, ignore=excl)
                    q_up = r_up.qs[-1]
                    approach_path = list(reversed(r_up.qs))
                    approach_info = r_up
                    approach_goal = (dn, Rc)
                    f_dn = 1.0
                else:
                    q_up = self.mp.solve_ik(FRAME, up, Rc, tries=3, seed=q_dn, perturb=0.1)
                    if q_up is None:
                        continue
                    cnt.tried += 1
                    f_dn = self.mp.cartesian_fraction(FRAME, dn, Rc, q_up)
                if f_dn >= 0.999 and after_mm is not None:
                    a_v = np.asarray(after_mm, float)
                    if self.line != "moveit":
                        r_af = self.mp.line_own(FRAME, dn + a_v / 1000.0, Rc, start_q=q_dn, exclude=excl)
                        f_af = r_af.fraction if not r_af.ok else 1.0
                        lift = (list(r_af.qs), r_af) if r_af.ok else (None, None)
                    else:
                        f_af = self.mp.cartesian_fraction(FRAME, dn + a_v / 1000.0, Rc, q_dn)
                    a_ok = (
                        np.linalg.norm(a_v)
                        if f_af >= 0.999
                        else f_af * np.linalg.norm(a_v) - 5.0
                    )
                    if a_ok < self.p["min_lift"]:
                        print(
                            f"  tư thế thứ {cnt.tried} ({label}): tới {what} được nhưng nhấc thẳng chỉ "
                            f"{max(a_ok, 0):.0f} mm (cần >= {self.p['min_lift']} mm)"
                        )
                        continue
                    after_ok = min(a_ok, np.linalg.norm(a_v))
                if f_dn >= 0.999:
                    opt = (
                        cnt.tried, label, Rc, p_up_mm, p_dn_mm, data, q_up,
                        approach_path, approach_info, approach_goal, after_ok, lift,
                    )
                    if self.line != "moveit":
                        pm = min(r_up.min_margin_deg, r_af.min_margin_deg if after_mm is not None else 180.0)
                        if not ok_r:
                            print(f"  tư thế thứ {cnt.tried} ({label}): sát mép va chạm tại {what} ({why_r}) -> để dành")
                            weak.append((pm - 1000.0, opt, why_r))
                            polish(q_dn, polished)
                            continue
                        if pm < kin.M_HARD_DEG:
                            print(f"  tư thế thứ {cnt.tried} ({label}): sát giới hạn khớp ({pm:.0f}°) -> để dành")
                            weak.append((pm, opt, ""))
                            continue
                        mm = [
                            r.min_manip
                            for r in (r_up, r_af if after_mm is not None else None)
                            if r is not None and r.min_manip > 0
                        ]
                        mr = min(mm, default=math.inf) / kin.W_HOME
                        if mr < kin.MANIP_MIN_REL:
                            print(f"  tư thế thứ {cnt.tried} ({label}): gần kỳ dị (w={mr * 100:.0f}%) -> để dành")
                            weak.append((pm - 200.0, opt, ""))
                            continue
                        if self.line == "cbf":
                            ds = self.mp.cbf_params.d_safe
                            dm = [
                                r.info.get("d_min")
                                for r in (r_up, r_af if after_mm is not None else None)
                                if r is not None and r.info
                            ]
                            dm = min([d for d in dm if d is not None], default=None)
                            if dm is not None and dm < ds - 1e-4:
                                print(
                                    f"  tư thế thứ {cnt.tried} ({label}): cách vật cản {dm * 1000:.0f} mm "
                                    f"< d_s {ds * 1000:.0f} mm -> để dành"
                                )
                                weak.append((dm * 1000 - 500.0, opt, ""))
                                polish(q_dn, polished)
                                continue
                    if auto and grasp.place_ok is not None and not grasp.place_ok(Rc, p_dn_mm):
                        print(f"  tư thế thứ {cnt.tried} ({label}): cầm kiểu này không với tới chỗ thả -> để dành")
                        weak.append((-2000.0, opt, ""))
                        break
                    yield opt
                    if stop(Rc):
                        break
                    continue
                print(f"  tư thế thứ {cnt.tried} ({label}): đi thẳng tới {what} chỉ được {f_dn * 100:.0f} %")
            if deferred_here:
                lazy.append((c_, deferred_here))
        for pm, opt, why in sorted(weak, key=lambda w: -w[0]):
            if stop(opt[2]):
                continue
            if pm < -1900:
                print("  CẢNH BÁO: dùng kiểu cầm chưa tìm được nghiệm IK ở chỗ thả")
            elif pm < -700:
                print(f"  CẢNH BÁO: dùng tư thế sát mép va chạm ({why})")
            elif pm < -400:
                print(f"  CẢNH BÁO: dùng tư thế đoạn thẳng cách vật cản < d_s ({pm + 500:.0f} mm)")
            yield opt

    def access(self, cands, speed, what, after_mm=None, pre=None, grasp=None):
        self.vision.require(f"tới {what}")
        taken = pre.take(self) if pre is not None else None
        if taken is not None:
            gen, first, cnt = taken
            options = itertools.chain([first] if first is not None else [], gen)
        else:
            cnt = new_count()
            options = self.access_options(cands, what, after_mm, cnt, excl=self.excl, grasp=grasp)

        for opt in options:
            n, label, Rc, p_up_mm, p_dn_mm, data, q_up, path, r_up, goal, a_ok, lift = opt
            self.approach_path, self.approach_info, self.approach_goal, self.after_ok_mm = path, r_up, goal, a_ok
            self.lift_path, self.lift_info = lift
            print(f"  chọn tư thế thứ {n} ({label}): đi thẳng tới {what} hợp lệ 100 %")
            self._note_plans(what, opt, self.mp.arm_q())
            code = self.go_retry(q_up, speed)
            if code == MoveItErrorCodes.SUCCESS:
                return Rc, np.asarray(p_up_mm, float), np.asarray(p_dn_mm, float), data
            cnt.last_err = ERR.get(code, code)
            cnt.plan_fail += 1
            k = grasp.kind(Rc) if grasp is not None else ""
            cnt.by_kind[k] = cnt.by_kind.get(k, 0) + 1
            print(f"    -> {self.glob_name()} không đưa được tay tới tư thế này ({cnt.last_err}), thử tư thế kế tiếp")
        tried, plan_fail, last_err, n_ik = cnt.tried, cnt.plan_fail, cnt.last_err, cnt.n_ik
        if plan_fail:
            raise PlanFail(
                f"có tư thế đi thẳng tới {what} được, nhưng {self.glob_name()} không đưa được tay tới điểm chờ "
                f"({plan_fail} tư thế, lỗi cuối: {last_err})"
            )
        if n_ik == 0:
            raise Fail(
                f"không có nghiệm IK không va chạm tại {what} cho {len(cands)} hướng đã thử (chạm vật cản/bàn hoặc ngoài tầm với)"
            )
        if tried == 0:
            raise Fail(f"có nghiệm IK tại {what} nhưng không suy ra được tư thế điểm chờ cùng nhánh")
        raise Fail(f"không có tư thế nào đi thẳng tới {what} mà không va chạm (đã thử {tried})")

    def _far_s(self, q_from, q_to):
        """Thời lượng (s) đoạn đi xa: đường đã lập trước nếu đúng đích này, chưa có thì đường khớp thẳng (ngắn nhất có thể)."""
        p = self.mp._prepared
        ok = p is not None and np.allclose(p["q"], q_to, atol=1e-6) and np.max(np.abs(np.asarray(p["q0"]) - q_from)) < 0.05
        return self.mp.path_s(p["r"].qs if ok else np.array([q_from, q_to], float), self.p["speed"])

    def _note_plans(self, what, opt, q_from):
        """Đã chọn tư thế gắp / thả: báo đồng hồ thời lượng các đoạn sắp chạy. Chỉ để hiển thị, lỗi ở đây không được chặn robot."""
        try:
            q_up, path, lift, v = opt[6], opt[7], opt[11][0], self.p["speed_slow"]
            t = self.timer
            t.plan_ahead("approach" if what == "vật" else "carry", self._far_s(q_from, q_up))
            t.plan_ahead("descend" if what == "vật" else "lower", self.mp.path_s(path, v))
            if what == "vật":
                t.plan_ahead("lift", self.mp.path_s(lift, v))
            else:
                t.plan_ahead("retreat", self.mp.path_s(path, v))       # rút ngược lại đúng đoạn vừa hạ
                t.plan_ahead("home", self.mp.path_s(np.array([q_up, np.zeros(len(ARM_JOINTS))], float), self.p["speed"]))
        except Exception:  # noqa: BLE001
            pass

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

    def straight(self, v_mm, speed, min_mm=None, on_path=None):
        self.vision.require("đi thẳng")
        v = np.asarray(v_mm, float)
        p0, R0 = self.mp.pose(FRAME)
        what = f"đi thẳng {np.linalg.norm(v):.0f} mm"
        n0 = len(self.mp.rec) if self.mp.rec is not None else 0
        try:
            return self._straight(v, p0, R0, speed, what, min_mm, on_path)
        finally:
            if self.mp.rec is not None:
                self.line_rec.extend(self.mp.rec[n0:])

    def _straight(self, v, p0, R0, speed, what, min_mm=None, on_path=None):
        L = float(np.linalg.norm(v))
        if self.line == "moveit":
            self.check(self.mp.go_cartesian(FRAME, p0 + v / 1000.0, R0, speed, False), what)
            return L
        path, q_now = self.approach_path, self.mp.arm_q()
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
            if coll:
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
            r = self.mp.line_own(FRAME, p_g, R_g, exclude=self.excl, partial=min_mm is not None)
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
        for rep in range(3):
            rinfo = getattr(r, "info", None) if path is not None else None
            code = self.mp.exec_joint_path(
                path,
                speed,
                monitor={"exclude": self.excl, "what": what, "d_plan": (rinfo or {}).get("d_min")},
            )
            if code != MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE:
                break
            added_ghosts = self._refresh_excl_with_ghosts()
            if added_ghosts:
                print(f"    -> bỏ qua bóng mờ vừa phát sinh tại chân vật: {', '.join(added_ghosts)}")
            r = self.mp.line_own(FRAME, p_goal, R_goal, exclude=self.excl, partial=False)
            if r.ok:
                print(f"    -> lập lại phần còn lại của đoạn thẳng (lần {rep + 1}): {len(r.qs)} điểm" + r.clear_text())
                path = r.qs
                continue
            print(f"    -> phần còn lại bị chặn ({r.reason}); lùi về đầu đoạn")
            p_s = np.linalg.inv(self.mp.T_base(FRAME)) @ kin.fk(q_start)
            back = self.mp.line_own(FRAME, p_s[:3, 3], p_s[:3, :3], exclude=self.excl, partial=True)
            if len(back.qs) >= 2:
                self.mp.exec_joint_path(back.qs, speed)
            raise Fail(
                f"{what}: vật cản mới chắn đường, không còn đường thẳng an toàn (đã lùi về đầu đoạn "
                f"{100 * back.fraction:.0f} %)"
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
    def extent(self, u, size, yaw):
        sx, sy, sz = size
        if getattr(self, "round", False):
            return sx * math.hypot(u[0], u[1]) + sz * abs(u[2])
        ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return abs(u[0] * ca + u[1] * sa) * sx + abs(-u[0] * sa + u[1] * ca) * sy + abs(u[2]) * sz

    def top_candidates(self, c, size, yaw):
        """Từ trên xuống: duyệt theo lớp tilt tăng dần (0° -> 15° -> 30°), sắp xếp yaw gần đế->vật."""
        P = self.p
        sx, sy, sz = size
        width = min(sx, sy)
        g_yaw = yaw if sy <= sx else yaw + 90.0
        top = c[2] + sz / 2.0
        depth = max(0.0, min(P["grasp_depth"], sz - 5.0, 40.0))
        p_dn = np.array([c[0], c[1], top - depth], dtype=float)
        gap_open = 2.0 * min(P["open"], FINGER_MAX_MM)

        if getattr(self, "round", False):
            g_yaws = [(g_yaw + k, width) for k in (0, 90, -90, 45, -45, 135, -135, 180)]
        else:
            g_yaws = [(g_yaw, width)] + ([(g_yaw + 90.0, max(sx, sy))] if max(sx, sy) <= gap_open - 8.0 else [])

        bx, by = self.base_xy_mm()
        pref_deg = math.degrees(math.atan2(c[1] - by, c[0] - bx))
        g_yaws.sort(key=lambda item: abs((item[0] - pref_deg + 90.0) % 180.0 - 90.0))

        by_tilt = {}
        for gy, wd in g_yaws:
            R = rpy_to_mat(math.pi, 0.0, math.radians(gy))
            for t_deg, lb, Rc in self._tilts_with_deg(R):
                p_up = p_dn - Rc[:, 2] * (P["approach"] + depth)
                lbl = lb if len(g_yaws) == 1 else f"yaw kẹp {gy:.0f}°, {lb}"
                by_tilt.setdefault(t_deg, []).append((lbl, Rc, p_up, p_dn, wd))

        out = []
        for tk in sorted(by_tilt):
            out.extend(by_tilt[tk])
        return out, f"từ trên xuống, đầu ngón sâu {depth:.0f} mm dưới mặt trên"

    @staticmethod
    def grasp_heights(c, sz):
        bottom, top = c[2] - sz / 2, c[2] + sz / 2
        z0 = max(c[2], bottom + 18.0)
        zs = [z0] + [z for z in np.arange(z0 + 10.0, top - 12.0 + 1e-6, 10.0)]
        if top - 12.0 > z0 + 1.0 and abs(zs[-1] - (top - 12.0)) > 1.0:
            zs.append(top - 12.0)
        return zs

    def side_candidates(self, c, size, yaw, gap_open, faces_only=False):
        P = self.p
        sx, sy, sz = size
        if P.get("side_yaw") is not None:
            th0 = float(P["side_yaw"])
        else:
            bx, by = self.base_xy_mm()
            th0 = math.degrees(math.atan2(c[1] - by, c[0] - bx))
        offs = [0, 30, -30, 60, -60]
        if not getattr(self, "round", False) and P.get("side_yaw") is None:
            # hộp: tiến vuông góc với mặt vật trước (hai má ngón áp phẳng), rồi mới tới các hướng chéo
            face = sorted(((yaw + 90.0 * k - th0 + 180.0) % 360.0 - 180.0 for k in range(4)), key=abs)
            face = [f for f in face if abs(f) <= 95.0]       # bỏ mặt sau lưng vật: tay phải vòng qua vật
            offs = face if faces_only else face + [o for o in offs if all(abs(o - f) > 5.0 for f in face)]
        zs = self.grasp_heights(c, sz)
        out = []
        for z in zs:
            for off in offs:
                th = math.radians(th0 + off)
                d = np.array([math.cos(th), math.sin(th), 0.0])
                half_depth = self.extent(d, size, yaw) / 2
                width = self.extent(np.array([-math.sin(th), math.cos(th), 0.0]), size, yaw)
                if width > gap_open - 8:
                    continue
                ins = min(P["grasp_depth"], 40.0)
                p_dn = np.array([c[0], c[1], z]) + d * (ins - half_depth)
                zc = d
                yc = np.array([-math.sin(th), math.cos(th), 0.0])
                R = np.column_stack([np.cross(yc, zc), yc, zc])
                for _, lb, Rc in self._tilts_with_deg(R, axes=("y",), signs=(1,)):
                    p_up = p_dn - Rc[:, 2] * P["approach"]
                    out.append((f"hướng {th0 + off:.0f}°, {lb}, kẹp ở z {z:.0f} mm", Rc, p_up, p_dn, width))
        return out, (
            f"từ bên hông, đầu ngón vượt mặt gần {min(P['grasp_depth'], 40):.0f} mm, "
            f"kẹp ở z {zs[0]:.0f}…{zs[-1]:.0f} mm"
        )

    def auto_candidates(self, c, size, yaw, gap_open):
        """Gộp gắp từ trên và từ bên hông, xen kẽ; kiểu nào thắng do điểm phạt chung quyết định. Gắp hông giữ thứ tự
        độ cao -> mặt vật -> độ chúi 0/15/30°, nên vòng chấm đầu gặp đủ các độ chúi (nằm ngang sát ván thường chạm ván)."""
        top = [x for x in self.top_candidates(c, size, yaw)[0] if x[4] <= gap_open - 8.0]
        side = self.side_candidates(c, size, yaw, gap_open, faces_only=True)[0]
        top = [(f"từ trên, {x[0]}",) + tuple(x[1:]) for x in top]
        side = [(f"từ hông, {x[0]}",) + tuple(x[1:]) for x in side]
        out = [x for pair in itertools.zip_longest(top, side) for x in pair if x is not None]
        return out, f"tự chọn kiểu: {len(top)} hướng từ trên, {len(side)} hướng từ bên hông"

    def place_checker(self, c, size, yaw, place, place_rpy, world):
        """Hàm (R, đầu ngón) -> kiểu cầm này có nghiệm IK không va chạm ở chỗ thả (chưa kể vật cầm trên tay)."""
        seen = {}

        def ok(R, tip_mm):
            off = np.asarray(tip_mm, float) - c
            key = (tuple(np.round(R, 3).ravel()), tuple(np.round(off, 1)))
            if key not in seen:
                try:
                    pc, _ = self.place_candidates(R, off, c, size, yaw, tuple(place), place_rpy, world=world)
                except Fail:
                    pc = []
                seen[key] = any(
                    self.mp.solve_ik(FRAME, np.asarray(x[3], float) / 1000.0, x[1], tries=3, perturb=1.0, all_solutions=True)
                    for x in pc
                )
            return seen[key]

        return ok

    def rpy_candidates(self, c, size, yaw, gap_open, roll_deg, pitch_deg, yaw_deg=None):
        P = self.p
        sx, sy, sz = size
        tool_z0 = rpy_to_mat(math.radians(roll_deg), math.radians(pitch_deg), 0.0)[:, 2]
        if yaw_deg is not None:
            yaws = [float(yaw_deg)]
        elif abs(tool_z0[2]) > 0.9:
            yaws = [yaw + k for k in (0, 90, 180, -90, 45, -45, 135, -135)]
        else:
            bx, by = self.base_xy_mm()
            th0 = math.atan2(c[1] - by, c[0] - bx)
            best = []
            for yd in range(-180, 180, 5):
                z_ax = rpy_to_mat(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yd))[:, 2]
                hz = math.hypot(z_ax[0], z_ax[1])
                ang = math.atan2(z_ax[1], z_ax[0]) if hz > 1e-6 else th0
                diff = abs((ang - th0 + math.pi) % (2 * math.pi) - math.pi)
                best.append((diff, yd))
            y0 = min(best)[1]
            offs = [
                0, 30, -30, 60, -60, 15, -15, 45, -45, 75, -75, 90, -90,
                105, -105, 120, -120, 135, -135, 150, -150, 165, -165, 180,
            ]
            yaws = [y0 + o for o in offs]
        out = []
        horizontal = abs(tool_z0[2]) < 0.5
        zs = self.grasp_heights(c, sz) if horizontal else [None]
        for zg in zs:
            for yd in yaws:
                R = rpy_to_mat(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yd))
                d, yt = R[:, 2], R[:, 1]
                half_depth = self.extent(d, size, yaw) / 2
                width = self.extent(yt, size, yaw)
                if width > gap_open - 8:
                    continue
                ins = min(P["grasp_depth"], 40.0)
                p_dn = np.asarray(c, float) - d * half_depth + d * ins
                if zg is not None:
                    p_dn[2] = zg
                p_up = p_dn - d * P["approach"]
                lb = f"roll {roll_deg:.0f}°, pitch {pitch_deg:.0f}°, yaw {yd:.0f}°"
                out.append((lb + (f", kẹp ở z {zg:.0f} mm" if zg is not None else ""), R, p_up, p_dn, width))
        desc = f"theo hướng roll {roll_deg:.0f}° / pitch {pitch_deg:.0f}°, tiến dọc trục tool"
        if horizontal:
            desc += f", kẹp ở z {zs[0]:.0f}…{zs[-1]:.0f} mm"
        return out, desc

    def near_obstacles(self, px, py, within_mm, world=None):
        """Vật cản có mép đáy cách (px, py) dưới within_mm (tương thích ngược với test_monitor.py)."""
        out = {}
        if world is None:
            try:
                world = self.sc.world_objects()
            except Exception:  # noqa: BLE001
                return out
        for oid, co in world.items():
            if oid in getattr(self, "excl", ()) or not co.primitives:
                continue
            pr = co.primitives[0]
            if pr.type not in (SolidPrimitive.BOX, SolidPrimitive.CYLINDER):
                continue
            oc, oyaw = obj_pose_mm(co)
            d = [x * 1000 for x in pr.dimensions]
            osz = (2 * d[1], 2 * d[1], d[0]) if pr.type == SolidPrimitive.CYLINDER else tuple(d)
            if pr.type == SolidPrimitive.CYLINDER:
                oyaw = math.degrees(math.atan2(oc[1] - py, oc[0] - px))
            if math.hypot(oc[0] - px, oc[1] - py) - 0.5 * math.hypot(osz[0], osz[1]) < within_mm:
                out[oid] = (oc, oyaw, osz)
        return out

    def place_candidates(self, R_used, off, c, size, yaw, place, place_rpy=None, world=None):
        P = self.p
        px, py, pyaw = place
        R_obj = rpy_to_mat(0, 0, math.radians(yaw))
        sxyz = np.asarray(size, float)
        bx, by = self.base_xy_mm()
        th_pl = math.atan2(py - by, px - bx)

        def make(name, R_pl):
            R_rel = R_pl @ R_used.T
            Ro = R_rel @ R_obj
            k = int(np.argmax(np.abs(Ro[2, :])))
            tilt = math.degrees(math.acos(min(1.0, abs(Ro[2, k]))))
            if tilt > 3.0:
                return None, tilt
            half_h = float(np.abs(Ro[2, :]) @ sxyz) / 2
            c_pl = np.array([px, py, self.floor_z_mm + half_h + PLACE_CLEARANCE_MM])
            t_dn = c_pl + R_rel @ off
            return (name, R_pl, t_dn + np.array([0, 0, P["approach"]]), t_dn, R_rel), tilt

        out = []
        if place_rpy is None:
            dth = th_pl - math.atan2(c[1] - by, c[0] - bx) - math.radians(pyaw - yaw)
            variants = []
            h_used = math.atan2(R_used[1, 0], R_used[0, 0])
            seen = []
            for oid, (oc, oyaw, osz) in self.near_obstacles(px, py, PLACE_ALIGN_MM, world=world).items():
                for k in range(4):
                    h = math.radians(oyaw + 90.0 * k)
                    a_ = (h - h_used - math.radians(pyaw - yaw) + math.pi) % (2 * math.pi) - math.pi
                    if any(abs((a_ - x + math.pi) % (2 * math.pi) - math.pi) < math.radians(5) for x in seen):
                        continue
                    seen.append(a_)
                    variants.append(
                        (f"thẳng hàng cạnh {oid}, tay {math.degrees(h) % 360:.0f}° ({math.degrees(a_):+.0f}°)", a_)
                    )
            variants += [("như lúc gắp", 0.0), ("như lúc gắp, xoay 180°", math.pi)]
            for o in (0, 30, -30, 60, -60):
                for e in (0.0, math.pi):
                    a_ = dth + math.radians(o) + e
                    variants.append(
                        (
                            f"xoay theo hướng đế robot{', lệch %+d°' % o if o else ''}"
                            f"{', +180°' if e else ''} ({math.degrees(a_):+.0f}°)",
                            a_,
                        )
                    )
            for name, extra in variants:
                cnd, _ = make(name, rpy_to_mat(0, 0, math.radians(pyaw - yaw) + extra) @ R_used)
                if cnd is not None:
                    out.append(cnd)
            return out, "giữ độ nghiêng tay như lúc gắp"

        r, p_ = math.radians(place_rpy[0]), math.radians(place_rpy[1])
        if len(place_rpy) >= 3:
            yaws = [float(place_rpy[2])]
        else:
            def score(yd):
                R = rpy_to_mat(r, p_, math.radians(yd))
                z = R[:, 2]
                if math.hypot(z[0], z[1]) > 0.3:
                    return abs((math.atan2(z[1], z[0]) - th_pl + math.pi) % (2 * math.pi) - math.pi)
                return 0.0

            yaws = sorted(range(-180, 180, 15), key=score)
        worst = 0.0
        for yd in yaws:
            cnd, tilt = make(
                f"roll {place_rpy[0]:.0f}°, pitch {place_rpy[1]:.0f}°, yaw {yd:.0f}°",
                rpy_to_mat(r, p_, math.radians(yd)),
            )
            if cnd is None:
                worst = max(worst, tilt)
                continue
            out.append(cnd)
        if not out:
            raise Fail(f"hướng thả roll {place_rpy[0]:.0f}° / pitch {place_rpy[1]:.0f}° làm vật nghiêng {worst:.0f}°")
        return out, f"tool roll {place_rpy[0]:.0f}° / pitch {place_rpy[1]:.0f}°"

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
                place_ok=self.place_checker(c, size, yaw, place_xy_yaw, place_rpy, world) if mode == "auto" else None,
            )
            pre = self.prefetch(
                cands, "vật", [0, 0, P["lift"]], self.mp.arm_q(), P["open"],
                excl=self.excl, grasp=ref, ghost_ids=ghosts,
            )
            self.say(f"mở gripper ({P['open']} mm)", "open")
            self.gripper(P["open"])
            self.say(f"tới điểm chờ cách vật {P['approach']} mm ({self.glob_name()}, tránh vật cản)", "approach")
            R_used, p_up, p_dn, width = self.access(
                cands, P["speed"], "vật", after_mm=[0, 0, P["lift"]], pre=pre, grasp=ref
            )

            self._ghost_anchor = (c, size, yaw)
            self._refresh_excl_with_ghosts()
            self.say("tiến thẳng vào vật", "descend")
            for att in range(3):
                try:
                    self.straight(p_dn - p_up, P["speed_slow"])
                    break
                except Fail as e:
                    if att == 2 or self.line == "moveit":
                        raise
                    print(f"  {e}\n    -> chọn lại tư thế kẹp với cảnh hiện tại (lần {att + 1})")
                    self._refresh_excl_with_ghosts()
                    R_used, p_up, p_dn, width = self.access(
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
                    R_pl, pl_up, pl_dn, _ = self.access(pc, P["speed"], "chỗ thả", pre=pre, grasp=None)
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
                    self.straight(pl_dn - pl_up, P["speed_slow"])
                    break
                except Fail as e:
                    if att == 2 or self.line == "moveit":
                        raise
                    print(f"  {e}\n    -> chọn lại tư thế thả với cảnh hiện tại (lần {att + 1})")
                    R_pl, pl_up, pl_dn, _ = self.access(pc, P["speed"], "chỗ thả", grasp=None)
            rel = min(P["open"], width / 2.0 + RELEASE_MM)
            self.say(f"nhả vật ({rel:.1f} mm, mỗi ngón cách mặt vật {rel - width / 2.0:.0f} mm)", "release")
            self.gripper(rel)
            self.say(f"tháo '{obj_id}' khỏi tay (vật ở lại chỗ thả)")
            self.sc.detach(obj_id)
            self.attached_now = False
            self.mp.scene_changed()

            place_center = np.array([px, py, self.floor_z_mm + sz / 2.0])
            self._ghost_anchor = (place_center, size, pyaw)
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
                self.check(self.go_retry([0.0] * len(ARM_JOINTS), P["speed"]), "về home")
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
    ap.add_argument("--global", dest="glob", choices=["ompl", "cbf", "ompl+cbf", "cbf+plan"], default="ompl+cbf",
                    help="luật đi xa; cbf+plan: bộ lập đường tự viết trên CBF-QP, không dùng OMPL")
    ap.add_argument("--alpha", type=float, default=None, help="CBF-QP: α (1/s)")
    ap.add_argument("--e-track", type=float, default=None, help="CBF-QP: sai số bám e_bám (mm)")
    ap.add_argument("--null", choices=["on", "off"], default="on", help="bật/tắt tối ưu null-space")
    ap.add_argument("--place-rpy", type=float, nargs="+", metavar="roll pitch [yaw]", help="hướng gripper cố định khi thả")
    ap.add_argument("--planner", default=None, choices=["RRTConnect", "RRTstar", "BITstar", "ompl:RRTConnect", "ompl:RRTstar"])
    ap.add_argument("--planner-time", type=float, default=None, help="thời gian tối ưu RRTstar / BITstar (s)")
    ap.add_argument("--no-smooth", action="store_true", help="tắt làm mượt đường đi xa")
    ap.add_argument("--no-prefetch", action="store_true", help="tắt lập trước trong luồng nền")
    ap.add_argument("--squeeze", type=float, default=None, help="độ ép mỗi ngón (mm; hộp giấy 28mm nên dùng 2.0)")
    ap.add_argument("--max-tilt", type=float, default=None, help="góc nghiêng tối đa từ trên (độ; hộp cao nên dùng 15)")

    # Tham số thị giác YOLO-seg (Phần F)
    ap.add_argument("--from-yolo", action="store_true", help="nhận vật gắp trực tiếp từ /targets/json")
    ap.add_argument("--targets-topic", default="/targets/json", help="topic JSON từ yolo_detector")
    ap.add_argument("--target-class", default=None, help="lọc tên lớp vật gắp (trống = mọi lớp)")
    ap.add_argument("--target-min-conf", type=float, default=0.5, help="ngưỡng tin cậy YOLO")
    ap.add_argument("--target-timeout", type=float, default=5.0, help="thời gian chờ khóa vật ổn định (s)")
    ap.add_argument("--target-max-age", type=float, default=0.6, help="tuổi tối đa của bản tin /targets/json (s)")
    ap.add_argument("--target-lock-frames", type=int, default=4, help="số khung liên tiếp lấy trung vị khóa vật")
    ap.add_argument("--target-settle", type=float, default=0.3, help="thời gian lắng sau khi về home (s)")
    ap.add_argument("--target-select", choices=["nearest", "conf"], default="nearest", help="ưu tiên gần đế robot | tin cậy cao")
    ap.add_argument("--target-size", type=float, nargs=3, metavar=("W", "D", "H"), default=None,
                    help="kích thước danh định (mm, vd 28 28 92) — tự khớp tư thế đứng/nằm và căn đáy khít mặt ván")
    ap.add_argument("--reach-mm", type=float, nargs=2, default=[80.0, 560.0], metavar=("RMIN", "RMAX"))
    ap.add_argument("--no-snap-floor", action="store_true", help="không căn đáy vật YOLO về pick.floor_z")
    ap.add_argument("--loop", action="store_true", help="chạy lặp gắp lần lượt tới khi hết vật trên bàn")
    ap.add_argument("--max-picks", type=int, default=10, help="số vật tối đa trong --loop")
    ap.add_argument("--place-offset", type=float, nargs=2, default=[0.0, 45.0], metavar=("DX", "DY"))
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
    if a.null == "off":
        mp.null_w = kin.NullWeights(**kin.NULL_OFF)
    if a.online:
        from robot7dof_bridge.online_cbf import OnlineParams
        from robot7dof_bridge.online_exec import OnlineExec
        op = OnlineParams()
        op.cbf.alpha, op.cbf.e_track, op.cbf.tau = mp.cbf_params.alpha, mp.cbf_params.e_track, mp.cbf_params.tau
        if a.online_speed:
            op.v_path = float(a.online_speed)
        if a.online_stop:
            op.ramp_stop_s = min(3.0, max(0.3, float(a.online_stop)))
        mp.online = OnlineExec(mp, op, obstacles_topic=a.obstacles_topic)
        mp.online.auto = not a.online_always
        print(("LAI: quỹ đạo nạp trước, chuyển sang " if mp.online.auto else "TRỰC TUYẾN mọi đoạn: ")
              + f"CBF-QP {1 / mp.online.p.dt:.0f} Hz, d_s động = {1000 * (op.cbf.d_safe + op.z_d):.0f} mm + v·(τ + v/2a), "
              f"SSM T_r = {op.ssm.T_r * 1000:.0f} ms, a_dừng = {op.ssm.a_stop} m/s², nguồn vật cản {a.obstacles_topic}")


def run_yolo_cycles(mp, sc, pp, yolo_cli, a, place, mode, rpy, place_rpy_list):
    n_cycles = max(1, int(a.max_picks)) if a.loop else 1
    base_xy = pp.base_xy_mm()
    dx_off, dy_off = float(a.place_offset[0]), float(a.place_offset[1])
    max_trials = 1 if (dx_off == 0.0 and dy_off == 0.0) else 6
    ignore_zones: list[tuple[float, float, float]] = []
    picked_ids: list[str] = []
    slot_idx = 0
    attempt = 0

    while len(picked_ids) < n_cycles and attempt < n_cycles + 5:
        attempt += 1
        fcfg = TargetFilterConfig(
            class_name=a.target_class,
            min_conf=a.target_min_conf,
            require_stable=True,
            floor_z_mm=pp.floor_z_mm,
            snap_bottom_to_floor=not a.no_snap_floor,
            select=a.target_select,
            base_xy_mm=base_xy,
            reach_mm=(float(a.reach_mm[0]), float(a.reach_mm[1])),
            settle_s=a.target_settle if picked_ids else 0.0,
            lock_frames=a.target_lock_frames,
            nominal_size_mm=tuple(a.target_size) if a.target_size else None,
        )
        pp.run_i, pp.run_n = len(picked_ids) + 1, n_cycles
        pp.timer.detecting(pp.run_i, pp.run_n)
        print(f"\n--- Chu trình YOLO #{len(picked_ids) + 1}: đang khóa vật ổn định trên {a.targets_topic} ---")
        tgt = yolo_cli.wait_for_target(fcfg, timeout_s=a.target_timeout, ignore_xy=ignore_zones)
        if tgt is None:
            if not picked_ids:
                raise Fail(f"hết thời gian chờ ({a.target_timeout:.1f} s): {yolo_cli.last_diag or 'không thấy vật hợp lệ'}")
            print(f"kết thúc vòng lặp ({yolo_cli.last_diag or 'hết vật mới'}; đã gắp {len(picked_ids)} vật).")
            break

        if tgt.round_warn:
            print("  CẢNH BÁO: yolo_detector đang báo round=True (góc yaw=0°); hãy đặt round_circ:=1.0 cho hộp vuông!")

        world = sc.world_objects()
        prev_slot_idx = slot_idx
        place_k = None
        for trial in range(max_trials):
            cand_pl = [
                place[0] + (slot_idx + trial) * dx_off,
                place[1] + (slot_idx + trial) * dy_off,
                place[2],
            ]
            blocker = pp.is_place_blocked(cand_pl[0], cand_pl[1], tgt.size_mm, yaw_deg=place[2], world=world)
            if blocker is None:
                place_k = cand_pl
                slot_idx += trial + 1
                break
            print(f"  ô thả ({cand_pl[0]:.0f}, {cand_pl[1]:.0f}) mm bị '{blocker}' chắn -> thử ô kế")
        if place_k is None:
            raise Fail("các ô thả dự kiến đều bị vật cản chiếm chỗ")

        next_idx = 0
        while f"yolo_{tgt.name}_{next_idx}" in world:
            next_idx += 1
        obj_id = f"yolo_{tgt.name}_{next_idx}"
        sync_target_to_scene(sc, tgt, obj_id=obj_id)
        mp.scene_changed()
        note = f" [{tgt.pose_note}]" if tgt.pose_note else ""
        print(
            f"khóa từ YOLO ({tgt.n_samples} khung): '{tgt.name}'{note} (conf={tgt.conf:.2f}), "
            f"tâm ({tgt.center_mm[0]:.1f}, {tgt.center_mm[1]:.1f}, {tgt.center_mm[2]:.1f}) mm, "
            f"cỡ {tgt.size_mm[0]:.0f}x{tgt.size_mm[1]:.0f}x{tgt.size_mm[2]:.0f} mm, yaw={tgt.yaw_deg:+.1f}° -> '{obj_id}'"
        )

        pp.set_target(tgt.center_mm, tgt.size_mm)
        if pp.vision.enabled:
            pp.wait_target_released(tgt.center_mm, tgt.size_mm, tgt.yaw_deg)

        if a.hmi_confirm:
            yes = HmiConfirm(mp).ask(tgt)
            if not yes:
                print(f"  người vận hành bỏ qua '{obj_id}' -> quét lại")
                ignore_zones.append((tgt.center_mm[0], tgt.center_mm[1], max(float(a.place_ignore_radius), 0.5 * max(tgt.size_mm[:2]) + 15.0)))
            elif not still_there(yolo_cli, fcfg, tgt):
                print(f"  '{obj_id}' không còn ở chỗ đã xác nhận ({yolo_cli.last_diag or 'đã dời đi'}) -> quét lại và hỏi lại")
                yes = False
            if not yes:
                remove_from_scene(sc, obj_id)
                pp.target_box = None
                mp.scene_changed()
                slot_idx = prev_slot_idx
                continue

        ign_r = max(float(a.place_ignore_radius), 0.5 * max(tgt.size_mm[:2]) + 15.0)
        is_last = (len(picked_ids) + 1 >= n_cycles) or (not a.loop)
        try:
            pp.run(obj_id, place_k, mode, rpy, place_rpy_list, go_home=True, settle_home=is_last)
        except Fail as e:
            if pp.attached_now or (not a.loop) or a.stop_on_fail:
                raise
            print(f"  bỏ qua vật '{obj_id}' ({e}) -> gỡ khỏi Planning Scene và thử vật tiếp theo")
            remove_from_scene(sc, obj_id)
            pp.target_box = None
            mp.scene_changed()
            ignore_zones.append((tgt.center_mm[0], tgt.center_mm[1], ign_r))
            slot_idx = prev_slot_idx
            continue

        picked_ids.append(obj_id)
        if pp.target_box is not None:
            pp.placed_boxes.append(pp.target_box)
            pp.target_box = None
        ignore_zones.append((place_k[0], place_k[1], ign_r))

    if a.loop and picked_ids and len(picked_ids) < n_cycles:
        ran, e0, e1 = mp.settle_to([0.0] * len(ARM_JOINTS))
        if ran:
            print(f"  chỉnh cuối về home: J1–J6 lệch {e0:.3f}° → {e1:.3f}°")
    return picked_ids


def still_there(yolo_cli, fcfg, tgt, tol_mm=10.0) -> bool:
    """Người vận hành có thể để robot chờ rất lâu: khoá lại vật bằng khung hình MỚI quanh chỗ đã xác nhận, lệch quá tol_mm thì không gắp."""
    x, y = float(tgt.center_mm[0]), float(tgt.center_mm[1])
    near = dataclasses.replace(fcfg, base_xy_mm=(x, y), reach_mm=(0.0, 40.0), settle_s=0.0)
    now = yolo_cli.wait_for_target(near, timeout_s=4.0)
    return now is not None and math.hypot(now.center_mm[0] - x, now.center_mm[1] - y) <= tol_mm


class HmiConfirm:
    """--hmi-confirm: hỏi người vận hành trên Unity trước khi gắp vật vừa định vị. Phát lại 2 lần mỗi giây để màn hình vào sau vẫn
    thấy; không có câu trả lời thì robot đứng chờ, không tự gắp."""
    _n = 0

    def __init__(self, mp):
        self.mp, self.ans = mp, None
        HmiConfirm._n += 1
        self.id = f"{os.getpid()}-{HmiConfirm._n}"
        self.pub = mp.create_publisher(String, "/hmi/pick_request", 5)
        self.sub = mp.create_subscription(String, "/hmi/pick_answer", self._on, 10)

    def _on(self, m):
        try:
            d = json.loads(m.data)
            if d.get("id") == self.id:
                self.ans = bool(d["ok"])
        except (ValueError, KeyError, AttributeError):
            pass

    def ask(self, tgt) -> bool:
        d = dict(id=self.id, show=True, name=str(tgt.name), conf=round(float(tgt.conf), 2), xyz=[round(float(v), 1) for v in tgt.center_mm],
                 size=[round(float(v), 1) for v in tgt.size_mm], yaw=round(float(tgt.yaw_deg), 1))
        print("  chờ xác nhận gắp trên màn hình vận hành ...", flush=True)
        try:
            while self.ans is None:
                self.pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
                self.mp.robot_problem()                      # STOP trong lúc chờ: ném Stopped
                t_end = time.time() + 0.5
                while self.ans is None and time.time() < t_end:
                    time.sleep(0.02)
            return self.ans
        finally:
            self.pub.publish(String(data=json.dumps(dict(d, show=False), ensure_ascii=False)))
            self.mp.destroy_subscription(self.sub)


class TaskPublisher:
    """/task/state (std_msgs/String JSON, 5 Hz và ngay khi đổi bước): tiến trình + thời gian chu trình cho bản sao số Unity,
    kèm "excl" = các vật mà bước hiện tại được phép chạm (hmi_monitor bỏ chúng khi tính khoảng cách an toàn), và "known" / "held" =
    vật gắp đã có trong Planning Scene / đang cầm (obstacle_detector khỏi báo chúng thành vật cản)."""

    def __init__(self, mp, pp):
        self.pp, self.t_err = pp, 0.0
        m = os.environ.get("ROBOT7DOF_LOOP", "").split("/")          # pick_loop: "3/50"
        if len(m) == 2 and all(x.isdigit() for x in m):
            pp.run_i, pp.run_n = int(m[0]), int(m[1])
        self.pub = mp.create_publisher(String, "/task/state", 10)
        self.sub = mp.create_subscription(String, "/robot/info", self._info, 1)
        mp.motion_cb = pp.timer
        pp.timer.on_change = self.publish
        self.timer = mp.create_timer(0.2, self.publish)
        t_end = time.time() + 0.6                                   # biết robot thật hay ảo trước khi tra lịch sử
        while pp.env == "?" and time.time() < t_end:
            time.sleep(0.02)

    def _info(self, m):
        try:
            d = json.loads(m.data)
            self.pp.env = "gz" if d.get("state") == "SIM" else ("sim" if d.get("sim") else "real")
        except (ValueError, AttributeError):
            pass

    def publish(self):
        try:
            d = self.pp.timer.snapshot()
            if d is not None:
                d["excl"] = list(self.pp.excl)
                d.update(self.pp.vision_state())
                self.pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        except Exception:  # noqa: BLE001 - chỉ để theo dõi
            pass

    def close(self):
        """Tin cuối (đạt / lỗi) phải tới nơi trước khi tiến trình thoát."""
        self.publish()
        try:
            self.pub.wait_for_all_acked(RclDuration(seconds=0.5))
        except Exception:  # noqa: BLE001
            time.sleep(0.2)


def print_statistics(mp, pp, a, exclude_ids, elapsed_s, picked_count):
    print(
        f"thời gian toàn bộ: {elapsed_s:.1f} s (đã gắp {picked_count} vật; "
        f"đi thẳng: {a.line}, đi xa: {a.glob}, null-space: {a.null})"
    )
    fn = mp.dist_fn(exclude=tuple(exclude_ids), max_distance=0.15)
    for name, rec in (("các đoạn đi thẳng", pp.line_rec), ("cả quá trình (gồm OMPL)", mp.rec)):
        if not rec:
            continue
        Q = np.asarray(rec[:: max(1, len(rec) // 300)])
        mm = np.array([kin.joint_margins_deg(q) for q in Q])
        pr = [fn(q) for q in Q]
        co = [x for x in (kin.min_obstacle(p) for p in pr) if x is not None]
        cs = [x for x in (kin.min_self(p) for p in pr) if x is not None]
        co = min(co, key=lambda x: x.d) if co else None
        cs = min(cs, key=lambda x: x.d) if cs else None
        print(
            f"{name}: J7 cách giới hạn ≥ {mm[:, 6].min():.0f}°, khớp gần giới hạn nhất ≥ {mm.min():.0f}°"
            + (f", thân tay cách vật cản ≥ {co.d * 1000:.0f} mm ({co.name})" if co else ", thân tay cách vật cản > 150 mm")
            + (f", hai khâu gần nhau nhất {cs.d * 1000:.0f} mm ({cs.name})" if cs else "")
            + f", khả năng thao tác ≥ {100 * min(kin.manip_rel(q) for q in Q):.0f} % so với home"
        )
    if mp.online is not None and not mp.online.runs:
        print("lai: không có vật cản động ở gần, mọi đoạn chạy quỹ đạo nạp trước")
    if mp.online is not None and mp.online.runs:
        R = mp.online.runs
        dd = [r["d_dyn_min_mm"] for r in R if r["d_dyn_min_mm"] is not None]
        print(f"trực tuyến: {len(R)} đoạn ({mp.online.n_handoff} lần chuyển từ quỹ đạo nạp trước), vật cản động gần nhất {min(dd) if dd else '-'} mm, "
              f"chờ {sum(r['t_wait'] for r in R):.1f} s, SSM giới hạn {sum(r['ssm_active'] for r in R)} chu kỳ, "
              f"giám sát ghi đè {sum(r['override'] for r in R)} lần, chu kỳ tính lớn nhất "
              f"{max(r['t_step_ms_max'] for r in R):.1f} ms")
        dump = os.environ.get("ROBOT7DOF_ONLINE_DUMP")
        if dump:
            with open(dump, "a", encoding="utf-8") as f:
                for r in R:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
    for ev in mp.monitor_events:
        print(
            f"vật cản mới chắn đường lúc {ev['what']}: dừng sau {ev['t_check_ms']:.0f} ms, "
            + (f"cách vật cản {ev['d_stop_mm']:.0f} mm khi dừng" if ev["d_stop_mm"] is not None else "cách vật cản > 60 mm khi dừng")
        )
    if pp.glob_stats:
        ok = [x for x in pp.glob_stats if x.get("code") == MoveItErrorCodes.SUCCESS]
        cl = [x["clear_mm"] for x in ok if x.get("clear_mm") is not None]
        raw = [x["raw_clear_mm"] for x in ok if x.get("raw_clear_mm") is not None]
        print(
            f"các đoạn đi xa ({pp.glob}): {len(ok)}/{len(pp.glob_stats)} lần thành công"
            + (f", thân tay cách vật cản ≥ {min(cl):.0f} mm" if cl else "")
            + (f"; nếu chạy đường OMPL thô: ≥ {min(raw):.0f} mm" if raw else "")
            + (f"; {sum(1 for x in ok if x.get('fallback'))} lần phải chuyển sang cbf+plan" if any(x.get("fallback") for x in ok) else "")
        )


def main():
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


if __name__ == "__main__":
    sys.exit(main())