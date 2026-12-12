#!/usr/bin/env python3
"""
pick_place - gắp một vật và thả vào chỗ đặt, tránh mọi vật cản trong Planning Scene.

  ros2 run robot7dof_bridge pick_place                       # vật 'cube' -> chỗ 'place_a' (theo scene.yaml)
  ros2 run robot7dof_bridge pick_place --object cube --place place_a
  ros2 run robot7dof_bridge pick_place --place-xy 250 200    # thả tại (250, 200) mm hệ world
  ros2 run robot7dof_bridge pick_place --no-load             # không nạp lại scene.yaml (giữ scene hiện tại,
                                                             #   ví dụ vật cản đã dời / vật do camera đưa vào)
  ros2 run robot7dof_bridge pick_place --step                # dừng chờ Enter trước mỗi bước (chạy thử lần đầu)

Cấu hình mặc định (chốt sau giai đoạn 5): đi thẳng bằng CBF-QP (--line cbf), đi xa bằng OMPL có CBF-QP lọc
(--global ompl+cbf), có giám sát vật cản bán tĩnh. Đối chứng: --line own|paper|moveit, --global ompl|cbf.

Vị trí và kích thước vật lấy từ Planning Scene (không phải từ file), nên vật cản bán tĩnh hoặc vật do
camera cập nhật (Giai đoạn 5) đều được dùng đúng vị trí mới nhất.

  ros2 run robot7dof_bridge pick_place --grasp side         # gắp từ bên hông (mặc định: từ trên xuống)
  ros2 run robot7dof_bridge pick_place --rpy -90 -90        # hướng gripper cố định roll/pitch (yaw tự chọn)
  ros2 run robot7dof_bridge pick_place --rpy -90 -90 -90    # roll/pitch/yaw cố định

Trình tự (top: tool chĩa thẳng xuống; side: tool nằm ngang chĩa vào vật):
  1 mở gripper          2 tới điểm chờ cách vật (trên vật / bên hông vật; OMPL + lọc CBF-QP)
  3 tiến thẳng vào vật  4 gắn vật vào tay (attach)         5 đóng gripper
  6 nhấc thẳng          7 mang tới điểm chờ phía trên chỗ thả (OMPL + lọc CBF-QP, tính cả vật đang cầm)
  8 hạ thẳng            9 nhả vật                          10 tháo vật khỏi tay (detach)
  11 rút ra (top: lên; side: lùi ngang)                  12 về home
"""
from __future__ import annotations

import argparse
import builtins
import itertools
import math
import os
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from moveit_msgs.msg import MoveItErrorCodes
from geometry_msgs.msg import Pose
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive

from robot7dof_bridge import kin
from robot7dof_bridge.move_pose import ARM_JOINTS, ERR, MovePose, fmt, make_executor, mat_to_quat, rpy_to_mat
from robot7dof_bridge.scene import SceneClient, default_scene_file, load_yaml, obj_pose_mm, objects_from_yaml

FRAME = "world"
FINGER = "right_joint"
FINGER_MIMIC = "left_joint"                # mimic của right_joint (hệ số 1)
DEF_PICK = dict(approach=80, grasp_depth=25, lift=80, squeeze=4, open=25, speed=0.3, speed_slow=0.1, max_tilt=30,
                min_lift=30)
FINGER_MIN_MM, FINGER_MAX_MM = 5.0, 30.0   # mỗi ngón: đóng hết 5 mm (khe 10), mở hết 30 mm (khe 60)


LINE_NAME = {"own": "IK vi phân tự viết", "cbf": "CBF-QP", "paper": "luật bài báo ICMT2025"}
RELEASE_MM = 4.0                        # nhả vật: mỗi ngón lùi ra cách mặt vật ngần này (không mở hết)
PLACE_ALIGN_MM = 60.0                   # vật cản có mép cách chỗ thả dưới mức này -> thử hướng tay thẳng hàng cạnh nó
EVAL_FIRST = 5                          # chấm điểm ít nhất ngần này hướng tiếp cận đầu tiên rồi mới chọn
RANK_TOP = 2                            # mỗi hướng: chỉ nắn (null-space) 2 nghiệm IK có điểm thô tốt nhất
DEFER_TIME_S = 15.0                     # s: thời gian tối đa tìm hướng tiếp cận "tốt" trước khi chấp nhận hướng sát giới hạn
PLACE_CLEARANCE_MM = 2.0                # đáy vật cách mặt bàn khi thả
# Robot thật dừng lệch quỹ đạo tới goal_tol của bridge (1.0°, J7 2.5°: servo, telemetry nhiễu ±1°).
# Lệch trong mức này vẫn dùng đường đi thẳng đã kiểm tra trước (nối từ vị trí thật sang điểm kế tiếp).
REUSE_TOL = np.radians([1.5] * 6 + [3.0])
# Khi gắn vật vào tay, đặt vật trong mô hình cao hơn mặt đỡ chút ít: vật nằm sát mặt bàn/ván (khoảng cách = 0),
# sai số làm tròn hoặc nhiễu góc khớp của robot thật đủ làm nó "lún" vào base_link/table -> va chạm ngay điểm đầu.
ATTACH_GAP_MM = 1.0


# Lập trước (pipeline): luồng nền ghi các dòng in ra vào bộ đệm riêng, in ra đúng lúc bước tương ứng bắt đầu
_TL = threading.local()


def print(*a, **k):                                                    # noqa: A001
    buf = getattr(_TL, "buf", None)
    if buf is not None and k.get("file") is None:
        buf.append(k.get("sep", " ").join(str(x) for x in a))
        return
    builtins.print(*a, **k)


# lệch giữa tư thế thật và tư thế giả định lúc lập trước mà vẫn dùng kết quả lập trước (chỉ ảnh hưởng điểm "đổi dáng")
PREFETCH_TOL = np.radians([2.0] * 6 + [4.0])


class Prefetch:
    """Tính trước phương án tới điểm chờ của bước kế tiếp trong luồng nền, trong lúc robot đang làm bước hiện tại.
    q, joints: trạng thái robot giả định lúc bước kế tiếp bắt đầu (điểm cuối của bước hiện tại, độ mở ngón kẹp).
    Chỉ chạy tới phương án ĐẦU TIÊN (phần tốn thời gian: IK, chấm điểm, lập đường thẳng); phần còn lại của bộ sinh
    tiếp tục ở luồng chính nếu phương án đầu không dùng được. Kết quả bị bỏ (tính lại từ đầu) khi cảnh đổi hoặc tư thế
    thật lệch giả định quá PREFETCH_TOL."""

    def __init__(self, pp, cands, what, after_mm, q, joints=None):
        self.pp = pp
        self.cnt = SimpleNamespace(tried=0, n_ik=0, plan_fail=0, last_err=None)
        self.gen = pp.access_options(cands, what, after_mm, self.cnt)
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
                if self.first is not None:         # lập luôn đoạn đi xa tới điểm chờ của phương án đầu
                    self.pp.prepare_global(self.first[6])
        except BaseException as e:                                     # noqa: BLE001
            self.err = e
        finally:
            _TL.buf = None
            self.t_used = time.time() - self.t0
            self.done.set()

    def take(self, pp):
        """(bộ sinh, phương án đầu, bộ đếm) nếu dùng được, ngược lại None (in lý do)."""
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
        builtins.print(f"  (dùng kết quả lập trong lúc robot chạy bước trước: tính {self.t_used:.1f} s, "
                       f"phải chờ thêm {waited:.1f} s)")
        return self.gen, self.first, self.cnt


class Fail(Exception):
    pass


class PlanFail(Fail):
    """Có tư thế hợp lệ nhưng OMPL không lập được đường tới (khác với không có nghiệm IK)."""


class PickPlace:
    def __init__(self, mp: MovePose, sc: SceneClient, cfg: dict, step: bool):
        self.mp, self.sc, self.step = mp, sc, step
        self.p = {**DEF_PICK, **(cfg.get("pick") or {})}
        self.cfg = cfg
        self.n = 0
        self.t_start = time.time()
        self.after_ok_mm = None
        self.max_plan_fail = 3
        self.home_thread = None
        self.use_prefetch = True              # lập trước bước kế tiếp trong lúc robot chạy (--no-prefetch để tắt)
        self.line = "own"                     # đi thẳng: own | cbf | paper (tự lập, xem move_pose.line_own) | moveit
        # bỏ qua trong kiểm tra va chạm / khoảng cách của đường tự lập (scene_tools, cú pháp "id" hoặc "a:b"):
        #   lúc tiếp cận: cả vật sắp gắp (ngón kẹp cách vật vài mm là bình thường);
        #   lúc đang cầm: CHỈ cặp vật–base_link (vật cách ván 1–2 mm khi nhấc / thả), vật vẫn được xét với vật cản;
        #   sau khi thả: lại cả vật (ngón kẹp rút ra sát vật).
        self.excl = ()
        self.glob = "ompl"          # đoạn đi xa: "ompl" | "cbf" (CBF-QP một mình) | "ompl+cbf" (CBF-QP lọc đường OMPL)
        self.glob_stats = []
        self.approach_path = None             # đường tiến vào đã kiểm tra trước (danh sách bộ góc)
        self.approach_info = None             # kin.LineResult của đường đó
        self.approach_goal = None             # (p, R) tuyệt đối của điểm kẹp/điểm thả, hệ world (m)
        self.lift_path, self.lift_info = None, None   # đường nhấc vật đã kiểm tra trước (chưa cầm vật)
        self.grasp_axes = None                # trục vật đang gắp (hệ world) -> thành phần chất lượng kẹp khi chấm điểm
        self.stats = []                       # thống kê các đoạn đi thẳng (để so sánh)
        self.line_rec = []                    # góc khớp ghi lại trong các đoạn đi thẳng
        self.floor_z_mm = float(self.p.get("floor_z") or 0.0)  # mặt đặt vật (chỉ dùng tính độ cao điểm thả)

    def say(self, msg):
        self.n += 1
        now = time.time()
        print(f"\n[{self.n}] {msg}   (t = {now - self.t_start:.1f} s, {time.strftime('%H:%M:%S', time.localtime(now))}"
              f".{int(now * 1000) % 1000:03d})")
        if self.step:
            input("    Enter để chạy bước này (Ctrl+C để dừng) ...")

    def go_retry(self, q, speed, tries=3):
        """OMPL ngẫu nhiên: lập lại tối đa `tries` lần khi không lập được kế hoạch hoặc robot không bám được quỹ đạo.
        INVALID_MOTION_PLAN (kế hoạch bị bước ValidateSolution loại, thường lặp lại y hệt) chỉ thử lại 1 lần."""
        if self.glob != "ompl":
            return self.go_global_cbf(q, speed)
        code, n_invalid = None, 0
        for k in range(tries):
            code = self.mp.go_joints(q, speed, False)
            if code == MoveItErrorCodes.INVALID_MOTION_PLAN:
                n_invalid += 1
                if n_invalid >= 2:
                    return code
            elif code == MoveItErrorCodes.SUCCESS or code not in (MoveItErrorCodes.PLANNING_FAILED,
                                                                   MoveItErrorCodes.CONTROL_FAILED):
                return code
            print(f"  lập kế hoạch lần {k + 1} không đạt ({ERR.get(code, code)}), thử lại")
        return code

    def glob_name(self):
        return {"ompl": "OMPL", "cbf": "CBF-QP một mình (không OMPL)", "ompl+cbf": "OMPL + bộ lọc CBF-QP"}[self.glob]

    def global_excl(self):
        return tuple(x for x in self.excl if ":" in x)

    def prepare_global(self, q):
        """Lập trước đoạn đi xa tới q (gọi trong luồng lập trước, dưới mp.assume): go_global_cbf dùng lại nếu khớp."""
        if self.glob in ("cbf", "ompl+cbf"):
            self.mp.prepare_joints_cbf(q, self.p["speed"], self.glob, exclude=self.global_excl())

    def prefetch_home(self, q_end):
        """Luồng nền: lập trước đoạn về home, xuất phát từ q_end (điểm cuối của đoạn robot đang chạy)."""
        if not self.use_prefetch or self.line == "moveit" or self.glob not in ("cbf", "ompl+cbf"):
            return

        def run():
            _TL.buf = []                         # không in gì từ luồng nền (go_joints_cbf in lại khi dùng)
            try:
                with self.mp.assume(q_end):
                    self.prepare_global(np.zeros(len(ARM_JOINTS)))
            except Exception:                    # noqa: BLE001 - lập trước hỏng thì lúc về home tự lập lại
                pass
            finally:
                _TL.buf = None
        th = threading.Thread(target=run, daemon=True, name="prefetch_home")
        th.start()
        self.home_thread = th

    def go_global_cbf(self, q, speed):
        """Đoạn di chuyển xa bằng CBF-QP: một mình (--global cbf) hoặc lọc đường OMPL (--global ompl+cbf).
        Vật cần gắp / vật vừa thả là vật cản bình thường; chỉ bỏ cặp vật đang cầm–base_link như các đoạn thẳng."""
        if getattr(self, "home_thread", None) is not None:      # đợi luồng lập trước về home (nếu còn chạy)
            self.home_thread.join()
            self.home_thread = None
        code, st = self.mp.go_joints_cbf(q, speed, self.glob, exclude=self.global_excl())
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
                msg += " [OMPL thô]"
            print(msg)
        return code

    def check(self, code, what):
        if code != MoveItErrorCodes.SUCCESS:
            raise Fail(f"{what}: {ERR.get(code, code)}")

    # ------------------------------------------------ động tác
    def gripper(self, mm):
        q = max(FINGER_MIN_MM, min(mm, FINGER_MAX_MM)) / 1000.0
        self.check(self.mp.go_joints([q], 0.5, False, group="gripper", joints=[FINGER], replan=False, tol=1e-4),
                   f"gripper {mm:.1f} mm")

    def tilts(self, R, axes=("y", "x"), flips=(0.0, math.pi), signs=(1, -1)):
        """Các biến thể của hướng R để thử: R (và quay 180° quanh trục tool), rồi nghiêng dần tới max_tilt độ."""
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
                        out.append(((f"chúi xuống {t}°" if signs == (1,) else f"nghiêng {sg * t:+d}° quanh {ax} tool")
                                    if t else "không nghiêng",
                                    R @ rpy_to_mat(0, 0, flip) @ T))
        return out

    def _cand_sols(self, cands):
        """Nghiệm IK tại điểm đích cho từng hướng tiếp cận, theo thứ tự sẽ thử (Thuật toán 3).
        own: mỗi hướng lấy nghiệm TRAC-IK, nắn bằng null-space và chấm điểm (kin.solution_score, Thuật toán 2).
        A: chấm EVAL_FIRST hướng có nghiệm (thêm nữa trong DEFER_TIME_S giây nếu chưa hướng nào có mọi khớp cách giới
        hạn >= 15°), thử các hướng bậc 0 theo điểm từ tốt tới xấu. B: các hướng còn lại, bậc 0 thử ngay.
        Hướng bậc 1 (khớp cách giới hạn < 8° hoặc khâu chạm nhau) để dành tới cuối (trong DEFER_TIME_S giây đầu).
        Điểm gồm cả mức đổi dáng so với tư thế hiện tại, nên hướng nào bắt cánh tay gập ngược sẽ xếp sau."""
        # ít hướng tiếp cận (vd. --rpy cố định: 1 hướng) -> gieo hạt nhiều hơn cho mỗi hướng để không bỏ sót nhánh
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
            ranked = self.mp.rank_solutions(sols[:max(n_rank, 6) if n else n_rank], exclude=self.excl, with_score=True,
                                            top=RANK_TOP)
            _, tier, pen, info = ranked[0]
            if self.grasp_axes is not None:                     # chỉ lúc gắp: hướng kẹp so với mặt vật
                info = dict(info, grasp_deg=kin.grasp_misalignment_deg(c[1], self.grasp_axes))
                pen += kin.grasp_penalty(info["grasp_deg"])
            return tier, pen, c, [r[0] for r in ranked], info

        # A: chấm EVAL_FIRST hướng có nghiệm (thêm nữa trong DEFER_TIME_S nếu chưa có hướng nào đạt 15°)
        scored, i, good, any0 = [], 0, False, False
        while i < len(cands) and (len(scored) < EVAL_FIRST or (not good and time.time() < t_end)):
            sc = score(cands[i])
            i += 1
            if sc is not None:
                scored.append(sc)
                good |= sc[0] == 0 and sc[4]["margin_deg"] >= kin.M_GOOD_DEG
        scored.sort(key=lambda s: s[:2])
        if len(scored) > 1:
            b = scored[0][4]
            print(f"  (chấm điểm {len(scored)} hướng; tốt nhất: khớp cách giới hạn {b['margin_deg']:.0f}°, "
                  f"đổi dáng {math.degrees(b['shape_rad']):.0f}°, khâu cách nhau ≥ {b['self_mm']:.0f} mm, "
                  + (f"thân tay cách vật cản {b['obst_mm']:.0f} mm" if b["obst_mm"] < 59.5 else "thân tay cách vật cản ≥ 60 mm")
                  + (f", kẹp lệch mặt vật {b['grasp_deg']:.0f}°)" if "grasp_deg" in b else ")"))
        deferred = [s for s in scored if s[0] > 0]                 # bậc 1: sát giới hạn / khâu chạm nhau -> thử sau cùng
        for s in scored:
            if s[0] == 0:
                any0 = True
                yield s[2], s[3]
        # B: các hướng chưa chấm: bậc 0 thì thử ngay, bậc 1 thì để dành
        for c in cands[i:]:
            sc = score(c)
            if sc is None:
                continue
            if sc[0] == 0 or time.time() > t_end:              # hết DEFER_TIME_S: thử luôn, không để dành nữa
                any0 |= sc[0] == 0
                yield sc[2], sc[3]
            else:
                deferred.append(sc)
        # C: chưa có hướng nào bậc 0 -> TRAC-IK (gieo ngẫu nhiên) có thể đã bỏ sót nhánh tốt: quét lại, gieo 16 lần
        if not any0 and tries < 16 and deferred:
            print("  (chưa có hướng nào có mọi khớp cách giới hạn >= 8°: tìm lại nghiệm IK kỹ hơn)")
            for c in cands:
                sc = score(c, 16)
                if sc is not None and sc[0] == 0:
                    yield sc[2], sc[3]
        if deferred:
            print(f"  (không còn hướng nào có mọi khớp cách giới hạn >= {kin.M_HARD_DEG:.0f}°; thử {len(deferred)} "
                  "hướng còn lại, điểm tốt trước)")
        for s in sorted(deferred, key=lambda s: s[:2]):
            yield s[2], s[3]

    def prefetch(self, cands, what, after_mm, q, finger_mm):
        """Bắt đầu lập trước phương án tới điểm chờ (Prefetch) với tay ở q và mỗi ngón mở finger_mm.
        Tắt bằng --no-prefetch; MoveIt thuần (--line moveit) không lập trước."""
        if not self.use_prefetch or self.line == "moveit":
            return None
        v = max(FINGER_MIN_MM, min(finger_mm, FINGER_MAX_MM)) / 1000.0
        names = set(self.mp.joint_values())
        joints = {n: v for n in (FINGER, FINGER_MIMIC) if n in names}
        return Prefetch(self, cands, what, after_mm, q, joints)

    def access_options(self, cands, what, after_mm, cnt):
        """Sinh các phương án tới điểm chờ (opt) theo đúng thứ tự access() sẽ thử (Thuật toán 3). CHỈ tính: không chạy
        robot, không đổi thuộc tính của self -> chạy được ở luồng lập trước trong lúc robot đang làm bước trước.
        cnt: bộ đếm dùng chung với access() (tried, n_ik, plan_fail)."""
        weak = []                         # own: đường tiến vào/nhấc có khớp sát giới hạn (< 8°) -> thử sau cùng

        # cbf: nghiệm mà ngay TẠI ĐIỂM ĐÍCH đã cách vật cản < d_s thì đoạn thẳng chắc chắn < d_s (hoặc bị ràng buộc an
        # toàn chặn) -> hoãn, chỉ lập đường cho chúng khi mọi nghiệm khác đã hỏng. Lập một đường CBF-QP tốn 3–5 s
        # (mỗi chu kỳ 20 ms một truy vấn FCL), nên A01 mất ~30 s cho 6 nghiệm sát cột trước khi tới nghiệm dùng được.
        lazy, final = [], [False]
        fn_goal = self.mp.dist_fn(self.excl) if self.line == "cbf" else None

        def cand_iter():
            yield from self._cand_sols(cands)
            final[0] = True
            if lazy:
                print(f"  (xét {len(lazy)} nghiệm đã hoãn vì điểm đích cách vật cản < d_s)")
            yield from lazy

        for c_, sols in cand_iter():
            label, Rc, p_up_mm, p_dn_mm, data = c_
            cnt.n_ik += bool(len(sols)) and not final[0]
            if cnt.plan_fail >= self.max_plan_fail:
                break
            up = np.asarray(p_up_mm, float) / 1000.0
            dn = np.asarray(p_dn_mm, float) / 1000.0
            queue = [(q, False) for q in sols[:3 if len(cands) > 3 else 6]]  # ít hướng tiếp cận -> thử nhiều nghiệm hơn
            qi = 0

            def polish(q_dn, polished):
                # cbf: nghiệm sát vật cản -> thử nắn bằng chuyển động tự thân chỉ để tăng khoảng cách, rồi xét lại
                if self.line != "cbf" or polished:
                    return
                r = self.mp.polish_clearance(q_dn, exclude=self.excl)
                if r is not None:
                    print(f"    -> nắn tư thế dư (giữ nguyên tool): khoảng cách tại {what} {r[1] * 1000:.0f} -> "
                          f"{r[2] * 1000:.0f} mm, xét lại")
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
                    # IK vi phân: đi NGƯỢC từ điểm đích ra điểm chờ -> điểm chờ chắc chắn cùng nhánh tư thế,
                    # đoạn tiến vào chính là đường này đảo chiều (đã kiểm tra va chạm từng điểm)
                    r_up = self.mp.line_own(FRAME, up, Rc, start_q=q_dn, exclude=self.excl)
                    cnt.tried += 1
                    if not r_up.ok:
                        print(f"  tư thế thứ {cnt.tried} ({label}): đi thẳng tới {what} chỉ được "
                              f"{r_up.fraction * 100:.0f} % ({r_up.reason})")
                        continue
                    ok_r, why_r = self.mp.robust_valid(q_dn, ignore=self.excl)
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
                if f_dn >= 0.999 and after_mm is not None:            # kiểm tra luôn đoạn đi tiếp (nhấc vật lên)
                    a_v = np.asarray(after_mm, float)
                    if self.line != "moveit":
                        # lập luôn đường nhấc (đã làm trơn) để lúc nhấc thật dùng lại: ở cảnh sát mép, lập lại từ góc
                        # khớp thật (lệch vài phần mười độ) có thể cho đường khác và va chạm
                        r_af = self.mp.line_own(FRAME, dn + a_v / 1000.0, Rc, start_q=q_dn, exclude=self.excl)
                        f_af = r_af.fraction if not r_af.ok else 1.0
                        lift = (list(r_af.qs), r_af) if r_af.ok else (None, None)
                    else:
                        f_af = self.mp.cartesian_fraction(FRAME, dn + a_v / 1000.0, Rc, q_dn)
                    a_ok = (np.linalg.norm(a_v) if f_af >= 0.999      # quãng nhấc đi thẳng được (chừa 5 mm)
                            else f_af * np.linalg.norm(a_v) - 5.0)
                    if a_ok < self.p["min_lift"]:
                        print(f"  tư thế thứ {cnt.tried} ({label}): tới {what} được nhưng nhấc thẳng chỉ "
                              f"{max(a_ok, 0):.0f} mm (cần >= {self.p['min_lift']} mm)")
                        continue
                    after_ok = min(a_ok, np.linalg.norm(a_v))
                if f_dn >= 0.999:
                    opt = (cnt.tried, label, Rc, p_up_mm, p_dn_mm, data, q_up, approach_path, approach_info,
                           approach_goal, after_ok, lift)
                    if self.line != "moveit":
                        # khoảng cách giới hạn DỌC CẢ ĐƯỜNG tiến vào (và đoạn nhấc), không chỉ tại điểm đích
                        pm = min(r_up.min_margin_deg, r_af.min_margin_deg if after_mm is not None else 180.0)
                        if not ok_r:
                            # sát mép va chạm: lệch 0.2° là chạm -> robot thật dừng lệch chút là va. Dùng sau cùng.
                            print(f"  tư thế thứ {cnt.tried} ({label}): sát mép va chạm tại {what}, lệch 0.2° là chạm "
                                  f"({why_r}) -> để dành")
                            weak.append((pm - 1000.0, opt, why_r))
                            polish(q_dn, polished)
                            continue
                        if pm < kin.M_HARD_DEG:
                            print(f"  tư thế thứ {cnt.tried} ({label}): đường đi thẳng đưa khớp tới sát giới hạn "
                                  f"({pm:.0f}°) -> để dành")
                            weak.append((pm, opt, ""))
                            continue
                        # khả năng thao tác nhỏ nhất DỌC đường tiến vào (và đoạn nhấc): gần điểm kỳ dị thì một sai số
                        # nhỏ ở đầu tay đòi vận tốc khớp rất lớn -> để dành, dùng khi không còn tư thế nào khác
                        mm = [r.min_manip for r in (r_up, r_af if after_mm is not None else None)
                              if r is not None and r.min_manip > 0]          # 0 = không đo (đường rỗng)
                        mr = min(mm, default=math.inf) / kin.W_HOME
                        if mr < kin.MANIP_MIN_REL:
                            print(f"  tư thế thứ {cnt.tried} ({label}): đường đi thẳng đi gần điểm kỳ dị "
                                  f"(w = {mr * 100:.0f} % so với home) -> để dành")
                            weak.append((pm - 200.0, opt, ""))
                            continue
                        if self.line == "cbf":
                            # CBF chỉ bảo đảm "không lại gần thêm" khi điểm đích đã nằm trong biên d_s: ưu tiên tư thế
                            # mà cả đoạn tiến vào và đoạn nhấc đều cách vật cản >= d_s
                            ds = self.mp.cbf_params.d_safe
                            dm = [r.info.get("d_min") for r in (r_up, r_af if after_mm is not None else None)
                                  if r is not None and r.info]
                            dm = min([d for d in dm if d is not None], default=None)
                            if dm is not None and dm < ds - 1e-4:
                                print(f"  tư thế thứ {cnt.tried} ({label}): đoạn thẳng cách vật cản {dm * 1000:.0f} mm "
                                      f"< d_s {ds * 1000:.0f} mm -> để dành")
                                weak.append((dm * 1000 - 500.0, opt, ""))
                                polish(q_dn, polished)
                                continue
                    yield opt
                    if cnt.plan_fail >= self.max_plan_fail:
                        break
                    continue
                print(f"  tư thế thứ {cnt.tried} ({label}): đi thẳng tới {what} chỉ được {f_dn * 100:.0f} %")
            if deferred_here:
                lazy.append((c_, deferred_here))
        for pm, opt, why in sorted(weak, key=lambda w: -w[0]):
            if cnt.plan_fail >= self.max_plan_fail:
                break
            if pm < -700:
                print(f"  CẢNH BÁO: không còn tư thế an toàn hơn; dùng tư thế sát mép va chạm ({why}). "
                      "Trên robot thật nên dời vật / vật cản xa nhau hơn")
            elif pm < -400:
                print(f"  CẢNH BÁO: mọi tư thế còn lại đều có đoạn thẳng cách vật cản < d_s; dùng tư thế cách xa "
                      f"nhất ({pm + 500:.0f} mm). Trên robot thật nên dời vật / vật cản xa nhau hơn")
            yield opt

    def access(self, cands, speed, what, after_mm=None, pre=None):
        """cands: danh sách (nhãn, R, p_chờ_mm, p_đích_mm, dữ_liệu). Tới điểm chờ bằng một tư thế mà từ đó
        ĐI THẲNG tới điểm đích không va chạm. Robot 7 bậc có nhiều tư thế cho cùng một vị trí tool: giải IK
        tại điểm đích (có tránh va chạm), suy ra tư thế điểm chờ cùng nhánh, kiểm tra trước cả đoạn thẳng.
        pre: Prefetch đã lập trước trong lúc robot làm bước trước (dùng nếu cảnh và tư thế đầu không đổi)."""
        taken = pre.take(self) if pre is not None else None
        if taken is not None:
            gen, first, cnt = taken
            options = itertools.chain([first] if first is not None else [], gen)
        else:
            cnt = SimpleNamespace(tried=0, n_ik=0, plan_fail=0, last_err=None)
            options = self.access_options(cands, what, after_mm, cnt)

        for opt in options:
            if cnt.plan_fail >= self.max_plan_fail:
                break
            n, label, Rc, p_up_mm, p_dn_mm, data, q_up, path, r_up, goal, a_ok, lift = opt
            self.approach_path, self.approach_info, self.approach_goal, self.after_ok_mm = path, r_up, goal, a_ok
            self.lift_path, self.lift_info = lift
            print(f"  chọn tư thế thứ {n} ({label}): đi thẳng tới {what} hợp lệ 100 %")
            code = self.go_retry(q_up, speed)
            if code == MoveItErrorCodes.SUCCESS:
                return Rc, np.asarray(p_up_mm, float), np.asarray(p_dn_mm, float), data
            cnt.last_err = ERR.get(code, code)
            cnt.plan_fail += 1
            print(f"  -> {self.glob_name()} không đưa được tay tới tư thế này ({cnt.last_err}), thử tư thế kế tiếp")
        tried, plan_fail, last_err, n_ik = cnt.tried, cnt.plan_fail, cnt.last_err, cnt.n_ik
        if plan_fail:
            raise PlanFail(f"có tư thế đi thẳng tới {what} được, nhưng {self.glob_name()} không đưa được tay tới điểm chờ "
                           f"({plan_fail} tư thế, lỗi cuối: {last_err}). Xem dòng 'contact between' trong log của "
                           "robot.launch.py để biết phần nào va chạm")
        if n_ik == 0:
            raise Fail(f"không có nghiệm IK không va chạm tại {what} cho {len(cands)} hướng đã thử: gripper/cổ tay "
                       f"chạm vật cản hoặc bàn ngay tại {what}, hoặc ngoài tầm với. Dời vật/vật cản, bỏ yaw cố định "
                       "hoặc đổi --rpy / --place-rpy")
        if tried == 0:
            raise Fail(f"có nghiệm IK tại {what} nhưng không suy ra được tư thế điểm chờ cùng nhánh")
        raise Fail(f"không có tư thế nào đi thẳng tới {what} mà không va chạm (đã thử {tried}): "
                   "vật hoặc chỗ thả quá sát vật cản, hoặc ngoài tầm với")

    def straight(self, v_mm, speed, min_mm=None, on_path=None):
        """Đi thẳng một đoạn v_mm = [dx, dy, dz] (mm, hệ world), giữ nguyên hướng tool.
        min_mm: chấp nhận đi một phần nếu đi thẳng được ít nhất ngần này (vd. nhấc vật: phần còn lại do OMPL).
        Trả về quãng đã đi (mm)."""
        v = np.asarray(v_mm, float)
        p0, R0 = self.mp.pose(FRAME)
        what = f"đi thẳng {np.linalg.norm(v):.0f} mm"
        n0 = len(self.mp.rec) if self.mp.rec is not None else 0
        try:
            return self._straight(v, p0, R0, speed, what, min_mm, on_path)
        finally:
            if self.mp.rec is not None:                            # góc khớp ghi được trong đoạn đi thẳng này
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
                print(f"  vị trí thật lệch điểm chờ đã lập tới {np.degrees(lead.max()):.2f}° "
                      f"(J{int(np.argmax(lead)) + 1}) -> lập lại đường đi thẳng")
        if path is not None and np.all(np.abs(np.asarray(path[0]) - q_now) <= REUSE_TOL):
            # kiểm tra lại cả đường với scene hiện tại (vd. vật đã gắn vào tay sau khi đường được lập): một lần gọi
            # (path_risk: lúc bắt đầu chạy, giám sát dùng lại đúng kết quả này)
            _d, coll, why = self.mp.path_risk(np.asarray([q_now] + list(path[1:]), float), self.excl)
            if coll:
                print(f"  đường đã lập trước va chạm ({why}) -> lập lại đường đi thẳng")
                path = None
        if path is not None and np.all(np.abs(np.asarray(path[0]) - q_now) <= REUSE_TOL):
            r = getattr(self, "approach_info", None)
            print(f"  đường thẳng ({LINE_NAME[self.line]}, đã kiểm tra trước): {len(path)} điểm"
                  + (f", bước khớp lớn nhất {math.degrees(r.max_jump):.2f}°, J7 cách giới hạn ≥ "
                     f"{r.min_j7_margin_deg:.0f}°" + r.clear_text() if r is not None else ""))
            path = [q_now] + list(path[1:])
            done = L
        else:
            # đường tiến vào: nhắm đúng điểm kẹp/điểm thả tuyệt đối (không cộng v vào vị trí thật đang lệch)
            p_g, R_g = goal if goal is not None else (p0 + v / 1000.0, R0)
            r = self.mp.line_own(FRAME, p_g, R_g, exclude=self.excl, partial=min_mm is not None)
            print(f"  đường thẳng ({LINE_NAME[self.line]}): {r.fraction * 100:.1f} %, bước khớp lớn nhất "
                  f"{math.degrees(r.max_jump):.2f}°, J7 cách giới hạn ≥ {r.min_j7_margin_deg:.0f}°"
                  + r.clear_text())
            done = r.fraction * L
            if not r.ok:
                if min_mm is None or done < min_mm or len(r.qs) < 2:
                    raise Fail(f"{what}: {r.reason}")
                print(f"  -> chỉ đi thẳng {done:.0f}/{L:.0f} mm ({r.reason}); chạy phần đó")
            self.stats.append((what, r))
            path = r.qs
        p_goal, R_goal = (goal if goal is not None else (p0 + v / 1000.0, R0))
        q_start = np.asarray(path[0], float)
        if on_path is not None:                  # vd. lập trước bước sau từ điểm cuối đoạn thẳng này
            on_path(np.asarray(path[-1], float))
        for rep in range(3):
            rinfo = getattr(r, "info", None) if path is not None else None
            code = self.mp.exec_joint_path(path, speed, monitor={"exclude": self.excl, "what": what,
                                                                 "d_plan": (rinfo or {}).get("d_min")})
            if code != MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE:
                break
            # vật cản mới chắn đoạn thẳng: tính lại đoạn còn lại bằng CBF-QP từ vị trí đang đứng
            r = self.mp.line_own(FRAME, p_goal, R_goal, exclude=self.excl, partial=False)
            if r.ok:
                print(f"  -> lập lại phần còn lại của đoạn thẳng (lần {rep + 1}): {len(r.qs)} điểm" + r.clear_text())
                path = r.qs
                continue
            # không đi tiếp được an toàn: lùi về đầu đoạn theo đường thẳng ngược lại rồi dừng nhiệm vụ
            print(f"  -> phần còn lại bị chặn ({r.reason}); lùi về đầu đoạn")
            # kin.fk cho tư thế trong hệ base_link; line_own nhận đích theo FRAME (world) -> đổi hệ. Trước đây dùng
            # thẳng toạ độ base làm toạ độ world: trên robot có đế lệch world (70, 250) mm, tay "lùi" sai chỗ
            p_s = np.linalg.inv(self.mp.T_base(FRAME)) @ kin.fk(q_start)
            back = self.mp.line_own(FRAME, p_s[:3, 3], p_s[:3, :3], exclude=self.excl, partial=True)
            if len(back.qs) >= 2:
                self.mp.exec_joint_path(back.qs, speed)
            raise Fail(f"{what}: vật cản mới chắn đường, không còn đường thẳng an toàn (đã lùi về đầu đoạn "
                       f"{100 * back.fraction:.0f} %)")
        self.check(code, what)
        return done

    def attach_held(self, obj_id, co, c_mm, yaw_deg):
        """Gắn vật vào tool_link với pose tính từ tư thế tool hiện tại và pose vật trong scene (nâng ATTACH_GAP_MM)."""
        self.mp.wait_reached(None, timeout=2.0)                     # chờ góc đọc về đứng yên rồi mới lấy tư thế tool
        p, R = self.mp.pose(FRAME)
        Ro = rpy_to_mat(0, 0, math.radians(yaw_deg))
        po = np.asarray(c_mm, float) / 1000.0 + [0.0, 0.0, ATTACH_GAP_MM / 1000.0]
        R_rel, p_rel = R.T @ Ro, R.T @ (po - p)
        ps = Pose()
        ps.position.x, ps.position.y, ps.position.z = map(float, p_rel)
        ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w = mat_to_quat(R_rel)
        self.sc.attach(obj_id, co=co, pose_in_link=ps)
        self.mp.scene_changed()

    # ------------------------------------------------ cách tiếp cận vật
    def extent(self, u, size, yaw):
        """Bề dày vật theo phương đơn vị u (mm). Hộp: tổng hình chiếu 3 cạnh; trụ đứng: 2r·|u_ngang| + cao·|u_z|."""
        sx, sy, sz = size
        if getattr(self, "round", False):
            return sx * math.hypot(u[0], u[1]) + sz * abs(u[2])
        ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return abs(u[0] * ca + u[1] * sa) * sx + abs(-u[0] * sa + u[1] * ca) * sy + abs(u[2]) * sz

    def top_candidates(self, c, size, yaw):
        """Từ trên xuống: tool chĩa thẳng xuống, kẹp theo cạnh hẹp."""
        P = self.p
        sx, sy, sz = size
        width = min(sx, sy)
        g_yaw = yaw if sy <= sx else yaw + 90.0
        top = c[2] + sz / 2
        depth = max(0.0, min(P["grasp_depth"], sz - 5, 40))         # thân gripper cách đầu ngón 47 mm
        p_dn = np.array([c[0], c[1], top - depth])
        p_up = np.array([c[0], c[1], top + P["approach"]])
        # trụ tròn: xoay gripper quanh trục đứng không đổi cách kẹp -> thử nhiều yaw (J7 giới hạn ±125°)
        # hộp: kẹp theo cạnh hẹp trước; nếu cạnh dài cũng lọt khe gripper (vd. vật vuông) thì thử thêm hướng vuông góc
        gap_open = 2 * min(P["open"], FINGER_MAX_MM)
        if getattr(self, "round", False):
            g_yaws = [(g_yaw + k, width) for k in (0, 90, -90, 45, -45, 135, -135, 180)]
        else:
            g_yaws = [(g_yaw, width)] + ([(g_yaw + 90.0, max(sx, sy))] if max(sx, sy) <= gap_open - 8 else [])
        out = []
        for gy, wd in g_yaws:
            R = rpy_to_mat(math.pi, 0.0, math.radians(gy))
            out += [((lb if len(g_yaws) == 1 else f"yaw kẹp {gy:.0f}°, {lb}"), Rc, p_up, p_dn, wd)
                    for lb, Rc in self.tilts(R)]
        return out, f"từ trên xuống, đầu ngón sâu {depth:.0f} mm dưới mặt trên"

    @staticmethod
    def grasp_heights(c, sz):
        """Độ cao điểm kẹp khi tool nằm ngang: từ tâm vật (ít nhất 18 mm trên mặt bàn) lên dần mỗi 10 mm tới
        12 mm dưới đỉnh vật (ngón dày ~24 mm). Robot khó với tool nằm ngang sát mặt bàn, kẹp cao hơn dễ đạt hơn."""
        bottom, top = c[2] - sz / 2, c[2] + sz / 2
        z0 = max(c[2], bottom + 18.0)
        zs = [z0] + [z for z in np.arange(z0 + 10.0, top - 12.0 + 1e-6, 10.0)]
        if top - 12.0 > z0 + 1.0 and abs(zs[-1] - (top - 12.0)) > 1.0:
            zs.append(top - 12.0)
        return zs

    def side_candidates(self, c, size, yaw, gap_open):
        """Từ bên hông: tool nằm ngang chĩa vào vật, hai ngón đóng theo phương ngang.
        Hướng tiếp cận mặc định = hướng từ đế robot tới vật (tay vươn tự nhiên), thử lệch ±30°, ±60°."""
        P = self.p
        sx, sy, sz = size
        if P.get("side_yaw") is not None:
            th0 = float(P["side_yaw"])
        else:
            try:
                b = self.mp.tf.lookup_transform(FRAME, "base_link", Time()).transform.translation
                bx, by = b.x * 1000, b.y * 1000
            except Exception:                                       # noqa: BLE001
                bx, by = 0.0, 0.0
            th0 = math.degrees(math.atan2(c[1] - by, c[0] - bx))
        zs = self.grasp_heights(c, sz)
        out = []
        for z in zs:
            for off in (0, 30, -30, 60, -60):
                th = math.radians(th0 + off)
                d = np.array([math.cos(th), math.sin(th), 0.0])     # hướng tiến vào vật
                half_depth = self.extent(d, size, yaw) / 2
                width = self.extent(np.array([-math.sin(th), math.cos(th), 0.0]), size, yaw)  # theo hướng đóng ngón
                if width > gap_open - 8:
                    continue
                ins = min(P["grasp_depth"], 40.0)                   # đầu ngón vượt qua mặt gần của vật
                p_dn = np.array([c[0], c[1], z]) + d * (ins - half_depth)
                # tool z = d (ngang), tool y = ngang vuông góc (hướng đóng ngón), tool x = y x z (thẳng đứng)
                zc = d
                yc = np.array([-math.sin(th), math.cos(th), 0.0])
                R = np.column_stack([np.cross(yc, zc), yc, zc])
                # chỉ CHÚI XUỐNG (quay dương quanh trục đóng ngón: trục tool hướng xuống dưới), không ngẩng lên
                for lb, Rc in self.tilts(R, axes=("y",), signs=(1,)):
                    p_up = p_dn - Rc[:, 2] * P["approach"]          # tiến vào DỌC TRỤC TOOL (ngón trượt theo trục)
                    out.append((f"hướng {th0 + off:.0f}°, {lb}, kẹp ở z {z:.0f} mm", Rc, p_up, p_dn, width))
        return out, (f"từ bên hông, đầu ngón vượt mặt gần {min(P['grasp_depth'], 40):.0f} mm, "
                     f"kẹp ở z {zs[0]:.0f}…{zs[-1]:.0f} mm")

    def rpy_candidates(self, c, size, yaw, gap_open, roll_deg, pitch_deg, yaw_deg=None):
        """Hướng tool CỐ ĐỊNH theo roll/pitch (độ, quy ước URDF R = Rz(yaw) Ry(pitch) Rx(roll), hệ world).
        Tiến vào vật dọc trục z của tool. yaw_deg = None: thử yaw để hướng tiến gần hướng đế robot -> vật nhất,
        lệch ±30°, ±60°. Roll/pitch giữ đúng như yêu cầu (không nghiêng thêm)."""
        P = self.p
        sx, sy, sz = size
        tool_z0 = rpy_to_mat(math.radians(roll_deg), math.radians(pitch_deg), 0.0)[:, 2]
        if yaw_deg is not None:
            yaws = [float(yaw_deg)]
        elif abs(tool_z0[2]) > 0.9:
            # tool gần thẳng đứng: yaw chỉ xoay gripper quanh trục đứng -> thử các hướng thẳng hàng với cạnh vật
            # (yaw vật + k*90°) rồi lệch ±45°; gripper đối xứng nên yaw và yaw+180° tương đương về kẹp,
            # nhưng khác nhau về giới hạn khớp J7 (±125°), nên thử cả hai
            yaws = [yaw + k for k in (0, 90, 180, -90, 45, -45, 135, -135)]
        else:
            try:
                b = self.mp.tf.lookup_transform(FRAME, "base_link", Time()).transform.translation
                bx, by = b.x * 1000, b.y * 1000
            except Exception:                                       # noqa: BLE001
                bx, by = 0.0, 0.0
            th0 = math.atan2(c[1] - by, c[0] - bx)                  # hướng đế robot -> vật
            # chọn yaw sao cho trục tool z (hướng tiến) gần th0 nhất: thử dày rồi lấy 5 hướng gần nhất
            best = []
            for yd in range(-180, 180, 5):
                z_ax = rpy_to_mat(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yd))[:, 2]
                hz = math.hypot(z_ax[0], z_ax[1])
                ang = math.atan2(z_ax[1], z_ax[0]) if hz > 1e-6 else th0
                diff = abs((ang - th0 + math.pi) % (2 * math.pi) - math.pi)
                best.append((diff, yd))
            y0 = min(best)[1]
            # gần hướng tự nhiên trước (0, ±30, ±60), rồi dày dần ra mọi hướng: vật cản sát vật có thể chỉ chừa
            # một khe tiếp cận lệch xa hướng đế -> vật
            offs = [0, 30, -30, 60, -60, 15, -15, 45, -45, 75, -75, 90, -90,
                    105, -105, 120, -120, 135, -135, 150, -150, 165, -165, 180]
            yaws = [y0 + o for o in offs]
        out = []
        horizontal = abs(tool_z0[2]) < 0.5
        zs = self.grasp_heights(c, sz) if horizontal else [None]
        for zg in zs:
            for yd in yaws:
                R = rpy_to_mat(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yd))
                d, yt = R[:, 2], R[:, 1]
                half_depth = self.extent(d, size, yaw) / 2         # nửa bề dày vật theo hướng tiến
                width = self.extent(yt, size, yaw)                  # bề rộng vật theo hướng đóng ngón
                if width > gap_open - 8:
                    continue
                ins = min(P["grasp_depth"], 40.0)
                p_dn = np.asarray(c, float) - d * half_depth + d * ins
                if zg is not None:                                  # tiến ngang: thử điểm kẹp cao dần
                    p_dn[2] = zg
                p_up = p_dn - d * P["approach"]
                lb = f"roll {roll_deg:.0f}°, pitch {pitch_deg:.0f}°, yaw {yd:.0f}°"
                out.append((lb + (f", kẹp ở z {zg:.0f} mm" if zg is not None else ""), R, p_up, p_dn, width))
        desc = f"theo hướng roll {roll_deg:.0f}° / pitch {pitch_deg:.0f}°, tiến dọc trục tool"
        if horizontal:
            desc += f", kẹp ở z {zs[0]:.0f}…{zs[-1]:.0f} mm"
        return out, desc

    def near_obstacles(self, px, py, within_mm):
        """Vật cản (hộp/trụ, trừ vật đang gắp) có mép đáy cách điểm (px, py) dưới within_mm theo phương ngang.
        Trả về {id: (tâm mm, yaw °, kích thước mm)}. Khoảng cách tới mép = khoảng cách tâm trừ nửa đường chéo đáy
        (ước lượng thận trọng: lấy thừa vật cản hơn là bỏ sót)."""
        out = {}
        try:
            world = self.sc.world_objects()
        except Exception:                                           # noqa: BLE001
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
            if pr.type == SolidPrimitive.CYLINDER:                  # trụ tròn: "cạnh" = phương tới tâm trụ
                oyaw = math.degrees(math.atan2(oc[1] - py, oc[0] - px))
            if math.hypot(oc[0] - px, oc[1] - py) - 0.5 * math.hypot(osz[0], osz[1]) < within_mm:
                out[oid] = (oc, oyaw, osz)
        return out

    def place_candidates(self, R_used, off, c, size, yaw, place, place_rpy=None):
        """Tư thế thả. Tay + vật quay như một khối cứng: R_rel = R_thả · R_gắp^T, vật mới có hướng R_rel · R_vật.
        place_rpy = None: giữ nguyên độ nghiêng của tay lúc gắp, chỉ xoay quanh trục đứng (vật luôn đứng thẳng).
        place_rpy = [roll, pitch] hoặc [roll, pitch, yaw]: hướng tool khi thả cố định; chỉ nhận các hướng làm vật
        nằm phẳng trên một mặt (lệch <= 3°), đáy vật cách mặt bàn (pick.floor_z) PLACE_CLEARANCE_MM."""
        P = self.p
        px, py, pyaw = place
        R_obj = rpy_to_mat(0, 0, math.radians(yaw))
        sxyz = np.asarray(size, float)
        try:
            b = self.mp.tf.lookup_transform(FRAME, "base_link", Time()).transform.translation
            bx, by = b.x * 1000, b.y * 1000
        except Exception:                                           # noqa: BLE001
            bx, by = 0.0, 0.0
        th_pl = math.atan2(py - by, px - bx)                        # hướng đế robot -> chỗ thả

        def make(name, R_pl):
            R_rel = R_pl @ R_used.T
            Ro = R_rel @ R_obj
            k = int(np.argmax(np.abs(Ro[2, :])))
            tilt = math.degrees(math.acos(min(1.0, abs(Ro[2, k]))))
            if tilt > 3.0:
                return None, tilt
            half_h = float(np.abs(Ro[2, :]) @ sxyz) / 2            # nửa chiều cao vật theo phương đứng
            c_pl = np.array([px, py, self.floor_z_mm + half_h + PLACE_CLEARANCE_MM])
            t_dn = c_pl + R_rel @ off
            return (name, R_pl, t_dn + np.array([0, 0, P["approach"]]), t_dn, R_rel), tilt

        out = []
        if place_rpy is None:
            dth = th_pl - math.atan2(c[1] - by, c[0] - bx) - math.radians(pyaw - yaw)
            variants = []
            # chỗ thả nằm sát vật cản (khe, góc tường): thử trước các hướng tay THẲNG HÀNG với cạnh vật cản. Các hướng
            # "theo đế robot" lệch bội 30° gần như không bao giờ song song vách, nên trong khe hẹp mọi tư thế đều sát vách
            # (lỗi S09: 7 mm < d_s trong khi đặt tay dọc khe thì cách ≥ 20 mm)
            h_used = math.atan2(R_used[1, 0], R_used[0, 0])           # hướng trục x của tool lúc gắp (quanh trục đứng)
            seen = []
            for oid, (oc, oyaw, osz) in self.near_obstacles(px, py, PLACE_ALIGN_MM).items():
                for k in range(4):
                    h = math.radians(oyaw + 90.0 * k)
                    a_ = h - h_used - math.radians(pyaw - yaw)
                    a_ = (a_ + math.pi) % (2 * math.pi) - math.pi
                    if any(abs((a_ - x + math.pi) % (2 * math.pi) - math.pi) < math.radians(5) for x in seen):
                        continue
                    seen.append(a_)
                    variants.append((f"thẳng hàng cạnh {oid}, tay {math.degrees(h) % 360:.0f}° "
                                     f"({math.degrees(a_):+.0f}° yaw vật)", a_))
            variants += [("như lúc gắp", 0.0), ("như lúc gắp, xoay 180°", math.pi)]
            for o in (0, 30, -30, 60, -60):
                for e in (0.0, math.pi):
                    a_ = dth + math.radians(o) + e
                    variants.append((f"xoay theo hướng đế robot{', lệch %+d°' % o if o else ''}"
                                     f"{', +180°' if e else ''} ({math.degrees(a_):+.0f}° yaw vật)", a_))
            for name, extra in variants:
                cnd, _ = make(name, rpy_to_mat(0, 0, math.radians(pyaw - yaw) + extra) @ R_used)
                if cnd is not None:
                    out.append(cnd)
            return out, "giữ độ nghiêng tay như lúc gắp"

        r, p_ = math.radians(place_rpy[0]), math.radians(place_rpy[1])
        if len(place_rpy) >= 3:
            yaws = [float(place_rpy[2])]
        else:                                                       # ưu tiên: tool hướng ra xa đế / vật đúng yaw
            def score(yd):
                R = rpy_to_mat(r, p_, math.radians(yd))
                z = R[:, 2]
                if math.hypot(z[0], z[1]) > 0.3:                    # tool nằm ngang / nghiêng: hướng tiến gần th_pl
                    return abs((math.atan2(z[1], z[0]) - th_pl + math.pi) % (2 * math.pi) - math.pi)
                return 0.0
            yaws = sorted(range(-180, 180, 15), key=score)
        worst = 0.0
        for yd in yaws:
            cnd, tilt = make(f"roll {place_rpy[0]:.0f}°, pitch {place_rpy[1]:.0f}°, yaw {yd:.0f}°",
                             rpy_to_mat(r, p_, math.radians(yd)))
            if cnd is None:
                worst = max(worst, tilt)
                continue
            out.append(cnd)
        if not out:
            raise Fail(f"hướng thả roll {place_rpy[0]:.0f}° / pitch {place_rpy[1]:.0f}° làm vật nghiêng "
                       f"{worst:.0f}° khi đặt xuống. Tay và vật quay như một khối: muốn vật đứng thẳng, độ nghiêng "
                       "của tool lúc thả phải bằng lúc gắp (chỉ khác yaw), hoặc lệch đúng 90° để đặt vật nằm "
                       "trên mặt bên")
        if len(place_rpy) < 3 and pyaw:
            print("  lưu ý: với --place-rpy mà bỏ yaw, yaw vật ở chỗ thả do hướng tay quyết định, không theo yaw "
                  "trong places")
        return out, f"tool roll {place_rpy[0]:.0f}° / pitch {place_rpy[1]:.0f}°"

    # ------------------------------------------------ chương trình
    def run(self, obj_id, place_xy_yaw, mode="top", rpy=None, place_rpy=None):
        P = self.p
        world = self.sc.world_objects()
        if obj_id not in world:
            raise Fail(f"không có vật '{obj_id}' trong Planning Scene (scene list để xem)")
        co = world[obj_id]
        if not co.primitives or co.primitives[0].type not in (SolidPrimitive.BOX, SolidPrimitive.CYLINDER):
            raise Fail("chỉ gắp được vật hình hộp hoặc hình trụ đứng")
        dims = [d * 1000 for d in co.primitives[0].dimensions]
        self.round = co.primitives[0].type == SolidPrimitive.CYLINDER
        size = (2 * dims[1], 2 * dims[1], dims[0]) if self.round else tuple(dims)   # trụ: [cao, bán kính]
        c, yaw = obj_pose_mm(co)
        c = np.asarray(c, float)
        gap_open = 2 * min(P["open"], FINGER_MAX_MM)
        if rpy is not None:
            mode = "rpy"
            cands, desc = self.rpy_candidates(c, size, yaw, gap_open, *rpy)
        elif mode == "side":
            cands, desc = self.side_candidates(c, size, yaw, gap_open)
        else:
            cands, desc = self.top_candidates(c, size, yaw)
        if not cands or min(x[4] for x in cands) > gap_open - 8:
            raise Fail(f"vật quá rộng so với khe gripper khi mở ({gap_open:.0f} mm, cần dư 4 mm mỗi bên; "
                       "tăng pick.open tới 30 = khe 60 mm)")
        print(f"vật '{obj_id}': tâm ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm, "
              f"{size[0]:.0f}x{size[1]:.0f}x{size[2]:.0f} mm, yaw {yaw:.0f}°; gắp {desc}")
        sz = size[2]
        bottom = c[2] - sz / 2
        if bottom < self.floor_z_mm - 1.0:
            print(f"  cảnh báo: đáy vật ở z = {bottom:.0f} mm, tức lún dưới mặt bàn (z = {self.floor_z_mm:.0f}). "
                  f"Với hình hộp đặt trên bàn, z tâm trong scene.yaml = mặt bàn + cao / 2 = "
                  f"{self.floor_z_mm + sz / 2:.0f} mm")

        self.excl = (obj_id,)
        ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        self.grasp_axes = None if self.round else \
            [np.array([ca, sa, 0.0]), np.array([-sa, ca, 0.0]), np.array([0.0, 0.0, 1.0])]   # trụ: kẹp hướng nào cũng được
        # lập trước tư thế gắp trong lúc gripper đang mở (giả định ngón đã mở hết P["open"])
        pre = self.prefetch(cands, "vật", [0, 0, P["lift"]], self.mp.arm_q(), P["open"])
        self.say(f"mở gripper ({P['open']} mm)")
        self.gripper(P["open"])
        self.say(f"tới điểm chờ cách vật {P['approach']} mm ({self.glob_name()}, tránh vật cản)")
        R_used, p_up, p_dn, width = self.access(cands, P["speed"], "vật", after_mm=[0, 0, P["lift"]], pre=pre)
        self.grasp_axes = None                # chỗ thả: không có thành phần kẹp
        self.say("tiến thẳng vào vật")
        for att in range(3):
            try:
                self.straight(p_dn - p_up, P["speed_slow"])
                break
            except Fail as e:
                # vật cản mới chắn đường tiến vào (robot đã dừng / lùi về điểm chờ): chọn lại tư thế kẹp với cảnh
                # hiện tại (tầng 2) rồi thử lại. MoveIt thuần (--line moveit) không có bước này.
                if att == 2 or self.line == "moveit":
                    raise
                print(f"  {e}\n  -> chọn lại tư thế kẹp với cảnh hiện tại (lần {att + 1})")
                self.grasp_axes = None if self.round else \
                    [np.array([ca, sa, 0.0]), np.array([-sa, ca, 0.0]), np.array([0.0, 0.0, 1.0])]
                R_used, p_up, p_dn, width = self.access(cands, P["speed"], "vật", after_mm=[0, 0, P["lift"]])
                self.grasp_axes = None
        self.say(f"gắn '{obj_id}' vào tay")
        self.attach_held(obj_id, co, c, yaw)
        self.excl = (f"{obj_id}:base_link",)  # đang cầm: vật vẫn được kiểm tra với tường / vật cản
        close_mm = max(FINGER_MIN_MM, width / 2 - P["squeeze"])
        if width / 2 - P["squeeze"] < FINGER_MIN_MM:
            print(f"  cảnh báo: vật rộng {width:.0f} mm gần mức đóng hết của gripper (khe 10 mm): lực kẹp nhỏ")
        lift = self.after_ok_mm if self.after_ok_mm is not None else P["lift"]
        px, py, pyaw = place_xy_yaw
        pc, pdesc = self.place_candidates(R_used, p_dn - c, c, size, yaw, (px, py, pyaw), place_rpy)
        # lập trước tư thế thả trong lúc đóng gripper + nhấc vật: trạng thái đầu = điểm cuối đường nhấc đã lập
        pre = None
        if self.lift_path is not None and lift >= P["lift"] - 1:
            pre = self.prefetch(pc, "chỗ thả", None, self.lift_path[-1], close_mm)
        self.say(f"đóng gripper ({close_mm:.1f} mm, vật rộng {width:.0f} mm theo hướng kẹp)")
        self.gripper(close_mm)
        self.say(f"nhấc thẳng {lift:.0f} mm" + ("" if lift >= P["lift"] - 1 else
                                                 " (tư thế này chỉ đi thẳng được tới đó, phần còn lại do OMPL)"))
        # dùng lại đường nhấc đã lập lúc chọn tư thế (kiểm tra lại với vật đang cầm trong _straight); nếu không dùng
        # được thì lập lại, và vì vật gắn vào tay có thể va sớm hơn -> chấp nhận đi một phần
        if self.lift_path is not None and lift >= P["lift"] - 1:
            self.approach_path, self.approach_info, self.approach_goal = self.lift_path, self.lift_info, None
        self.straight([0, 0, lift], P["speed_slow"], min_mm=P["min_lift"])

        self.say(f"mang vật tới phía trên chỗ thả ({px:.0f}, {py:.0f}) mm, {pdesc} ({self.glob_name()}, tránh vật cản cùng vật)")
        try:
            R_pl, pl_up, pl_dn, _ = self.access(pc, P["speed"], "chỗ thả", pre=pre)
        except PlanFail as e:
            extra = P.get("lift_extra", 60)
            print(f"  {e}\n  -> nhấc thêm {extra} mm (vật xa bàn hơn khi di chuyển) rồi thử lại")
            try:
                self.straight([0, 0, extra], P["speed_slow"], min_mm=10.0)
            except Fail as e2:
                print(f"  không nhấc thêm được ({e2})")
            R_pl, pl_up, pl_dn, _ = self.access(pc, P["speed"], "chỗ thả")
        self.say("hạ thẳng xuống chỗ thả")
        for att in range(3):
            try:
                self.straight(pl_dn - pl_up, P["speed_slow"])
                break
            except Fail as e:
                if att == 2 or self.line == "moveit":
                    raise
                print(f"  {e}\n  -> chọn lại tư thế thả với cảnh hiện tại (lần {att + 1})")
                R_pl, pl_up, pl_dn, _ = self.access(pc, P["speed"], "chỗ thả")
        # nhả VỪA ĐỦ (mỗi ngón cách mặt vật RELEASE_MM) thay vì mở hết: đường hạ / rút lên được kiểm với ngón đang kẹp,
        # mở hết (25–30 mm mỗi ngón) trong khe hẹp có thể đẩy ngón vào vách (S09: left_link chạm slot_r khi rút lên)
        rel = min(P["open"], width / 2 + RELEASE_MM)
        self.say(f"nhả vật ({rel:.1f} mm, mỗi ngón cách mặt vật {rel - width / 2:.0f} mm)")
        self.gripper(rel)
        self.say(f"tháo '{obj_id}' khỏi tay (vật ở lại chỗ thả)")
        self.sc.detach(obj_id)
        self.mp.scene_changed()
        self.excl = (obj_id,)
        # rút ra = đi ngược đúng đường vừa hạ xuống (thẳng đứng): đường này vừa đi qua không va chạm. Rút dọc trục
        # tool khi tay nghiêng quanh trục đóng ngón sẽ đẩy ngón kẹp ngang vào vật -> chỉ dùng làm phương án dự phòng.
        self.say(f"rút thẳng lên {P['approach']} mm")
        try:
            self.straight([0, 0, P["approach"]], P["speed_slow"], min_mm=P["min_lift"], on_path=self.prefetch_home)
        except Fail as e:
            if abs(R_pl[2, 2]) >= 0.9:
                raise
            print(f"  rút thẳng lên không được ({e}), rút ngược dọc trục tool")
            self.straight(-R_pl[:, 2] * P["approach"], P["speed_slow"], min_mm=P["min_lift"])
        self.say("về home")
        self.check(self.go_retry([0.0] * len(ARM_JOINTS), P["speed"]), "về home")
        ran, e0, e1 = self.mp.settle_to([0.0] * len(ARM_JOINTS))     # đoạn chạy chậm nhỏ: về đúng 0
        if ran:
            print(f"  chỉnh cuối về home: J1–J6 lệch {e0:.3f}° → {e1:.3f}°")
        p1, R1 = self.mp.pose(FRAME)
        print(f"\nXONG. tool ({FRAME}): {fmt(p1, R1)}")


def main():
    ap = argparse.ArgumentParser(prog="pick_place")
    ap.add_argument("--file", default=None, help="scene.yaml (mặc định trong package)")
    ap.add_argument("--scene", default=None,
                    help="tên kịch bản trong config/scenes của package (vd S06_nhieu_vat_can); 'list' để liệt kê")
    ap.add_argument("--object", default=None, help="id vật (mặc định: vật đầu tiên trong objects)")
    ap.add_argument("--place", default=None, help="tên chỗ thả trong places (mặc định: chỗ đầu tiên)")
    ap.add_argument("--place-xy", type=float, nargs="+", metavar="x y [yaw]", help="chỗ thả (mm, độ), hệ world")
    ap.add_argument("--no-load", action="store_true", help="không nạp lại scene.yaml")
    ap.add_argument("--step", action="store_true", help="chờ Enter trước mỗi bước")
    ap.add_argument("--grasp", choices=["top", "side"], default=None,
                    help="top: từ trên xuống; side: từ bên hông (mặc định: pick.grasp trong scene.yaml, hoặc top)")
    ap.add_argument("--rpy", type=float, nargs="+", metavar="roll pitch [yaw]",
                    help="hướng gripper cố định khi gắp (độ, hệ world, quy ước URDF); bỏ yaw = tự chọn theo hướng "
                         "đế robot -> vật. Ví dụ: --rpy -90 -90")
    # cấu hình chốt sau giai đoạn 5 (09/12/2026): --line cbf --global ompl+cbf. Các lựa chọn khác giữ lại để đối chứng.
    ap.add_argument("--line", choices=["own", "cbf", "paper", "moveit"], default="cbf",
                    help="các đoạn đi thẳng: cbf = CBF-QP (mặc định, thuật toán chính); own = IK vi phân + null-space "
                         "(giai đoạn 4, đối chứng); paper = luật bài báo ICMT2025 mở rộng 7 bậc (đối chứng); moveit = "
                         "compute_cartesian_path (đối chứng)")
    ap.add_argument("--global", dest="glob", choices=["ompl", "cbf", "ompl+cbf"], default="ompl+cbf",
                    help="đoạn di chuyển xa: ompl+cbf = OMPL lập đường, CBF-QP lọc để giữ ≥ d_s (mặc định) | ompl = "
                         "OMPL thô (đối chứng) | cbf = CBF-QP một mình theo đường thẳng khớp, không OMPL (thí nghiệm)")
    ap.add_argument("--alpha", type=float, default=None,
                    help="CBF-QP: α (1/s), chọn ≤ 1/(e·τ) với τ đo bằng measure_tau (mặc định 2)")
    ap.add_argument("--e-track", type=float, default=None,
                    help="CBF-QP: sai số bám e_bám (mm) cộng vào biên d_s = d₀ + e_bám (mặc định 2)")
    ap.add_argument("--null", choices=["on", "off"], default="on",
                    help="off: tắt tối ưu null-space của IK vi phân (để so sánh)")
    ap.add_argument("--place-rpy", type=float, nargs="+", metavar="roll pitch [yaw]",
                    help="hướng gripper cố định khi thả (độ, hệ world); bỏ yaw = tự chọn. Mặc định: giữ độ nghiêng "
                         "như lúc gắp. Ví dụ: --place-rpy -180 0")
    ap.add_argument("--planner", default=None, choices=["RRTConnect", "RRTstar", "BITstar", "ompl:RRTConnect", "ompl:RRTstar"],
                    help="bộ lập kế hoạch cho đoạn đi xa: RRTConnect (mặc định), RRTstar qua move_group; BITstar và "
                         "ompl:* chạy OMPL trong tiến trình (pip install ompl)")
    ap.add_argument("--planner-time", type=float, default=None,
                    help="thời gian cho RRTstar / BITstar (s, mặc định 1.0)")
    ap.add_argument("--no-smooth", action="store_true",
                    help="không làm mượt đường đi xa sau bộ lọc CBF-QP (như trước 12/12/2026)")
    ap.add_argument("--no-prefetch", action="store_true",
                    help="không lập trước bước kế tiếp trong lúc robot đang chạy (chạy tuần tự như trước 12/12/2026)")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    if a.scene:
        sdir = os.path.join(os.path.dirname(default_scene_file()), "scenes")
        names = sorted(f[:-5] for f in os.listdir(sdir) if f.endswith(".yaml")) if os.path.isdir(sdir) else []
        if a.scene == "list":
            for n in names:
                with open(os.path.join(sdir, n + ".yaml"), encoding="utf-8") as f:
                    head = f.readline().lstrip("# ").strip()
                print(head)
            return 0
        if a.scene not in names:
            print(f"không có kịch bản '{a.scene}' trong {sdir}. Có: {', '.join(names) or '(trống)'}")
            return 2
        a.file = os.path.join(sdir, a.scene + ".yaml")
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
    ex = make_executor()
    ex.add_node(mp)
    ex.add_node(sc)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if not a.no_load:
            if obj in sc.attached_objects():
                sc.detach(obj)
            gone = sc.load(objects_from_yaml(cfg))
            print(f"đã nạp scene ({len(objects_from_yaml(cfg))} đối tượng)"
                  + (f", xoá {', '.join(gone)} (không còn trong file)" if gone else ""))
        mp.current_state()
        mode = a.grasp or (cfg.get("pick") or {}).get("grasp", "top")
        rpy = None
        if a.rpy is not None:
            if len(a.rpy) not in (2, 3):
                print("--rpy cần 2 số (roll pitch) hoặc 3 số (roll pitch yaw)")
                return 2
            rpy = (a.rpy[0], a.rpy[1], a.rpy[2] if len(a.rpy) == 3 else None)
        elif (cfg.get("pick") or {}).get("grasp_rpy") is not None:
            g = list(cfg["pick"]["grasp_rpy"])
            rpy = (g[0], g[1], g[2] if len(g) > 2 else None)
        place_rpy = a.place_rpy or (cfg.get("pick") or {}).get("place_rpy")
        if place_rpy is not None and len(place_rpy) < 2:
            raise Fail("--place-rpy cần ít nhất roll và pitch")
        pp = PickPlace(mp, sc, cfg, a.step)
        pp.use_prefetch = not a.no_prefetch and not a.step
        if a.no_smooth:
            mp.smooth_far = False
        if a.planner:
            mp.planner = a.planner
        if a.planner_time:
            mp.planner_time = a.planner_time     # --step: chạy từng bước, không lập trước
        pp.line = a.line
        pp.glob = a.glob
        mp.line_method = a.line if a.line != "moveit" else "own"
        if a.alpha is not None:
            mp.cbf_params.alpha = a.alpha
        if a.e_track is not None:
            mp.cbf_params.e_track = a.e_track / 1000.0
        if a.line == "cbf":
            cp = mp.cbf_params
            print(f"CBF-QP: α = {cp.alpha:.2f} /s, d_s = {cp.d_safe * 1000:.1f} mm (d₀ {cp.d0 * 1000:.0f} + e_bám "
                  f"{cp.e_track * 1000:.0f}), τ = {cp.tau * 1000:.0f} ms → α hiệu dụng {cp.alpha_eff:.2f} /s")
        if a.null == "off":
            mp.null_w = kin.NullWeights(**kin.NULL_OFF)
        t0 = time.time()
        mp.rec = []
        pp.run(obj, place, mode, rpy, [float(v) for v in place_rpy] if place_rpy is not None else None)
        print(f"thời gian toàn bộ: {time.time() - t0:.1f} s (đi thẳng: {a.line}, đi xa: {a.glob}, null-space: {a.null})")
        # thống kê trên góc khớp ghi lại (≤ 300 mẫu): khoảng cách FCL trên mesh thật, bỏ vật được gắp
        fn = mp.dist_fn(exclude=(obj,), max_distance=0.15)
        for name, rec in (("các đoạn đi thẳng", pp.line_rec), ("cả quá trình (gồm OMPL)", mp.rec)):
            if not rec:
                continue
            Q = np.asarray(rec[::max(1, len(rec) // 300)])
            mm = np.array([kin.joint_margins_deg(q) for q in Q])
            pr = [fn(q) for q in Q]
            co = [x for x in (kin.min_obstacle(p) for p in pr) if x is not None]
            cs = [x for x in (kin.min_self(p) for p in pr) if x is not None]
            co, cs = (min(co, key=lambda x: x.d) if co else None), (min(cs, key=lambda x: x.d) if cs else None)
            print(f"{name}: J7 cách giới hạn ≥ {mm[:, 6].min():.0f}°, khớp gần giới hạn nhất ≥ {mm.min():.0f}°"
                  + (f", thân tay cách vật cản ≥ {co.d * 1000:.0f} mm ({co.name})" if co else ", thân tay cách vật cản > 150 mm")
                  + (f", hai khâu gần nhau nhất {cs.d * 1000:.0f} mm ({cs.name})" if cs else "")
                  + f", khả năng thao tác ≥ {100 * min(kin.manip_rel(q) for q in Q):.0f} % so với home")
        if mp.monitor_events:
            for ev in mp.monitor_events:
                print(f"vật cản mới chắn đường lúc {ev['what']}: dừng sau {ev['t_check_ms']:.0f} ms, "
                      + (f"cách vật cản {ev['d_stop_mm']:.0f} mm khi dừng" if ev["d_stop_mm"] is not None
                         else "cách vật cản > 60 mm khi dừng"))
        if pp.glob_stats:
            ok = [x for x in pp.glob_stats if x.get("code") == MoveItErrorCodes.SUCCESS]
            cl = [x["clear_mm"] for x in ok if x.get("clear_mm") is not None]
            raw = [x["raw_clear_mm"] for x in ok if x.get("raw_clear_mm") is not None]
            print(f"các đoạn đi xa ({pp.glob}): {len(ok)}/{len(pp.glob_stats)} lần thành công"
                  + (f", thân tay cách vật cản ≥ {min(cl):.0f} mm" if cl else "")
                  + (f"; nếu chạy đường OMPL thô: ≥ {min(raw):.0f} mm" if raw else "")
                  + (f"; {sum(1 for x in ok if x.get('fallback'))} lần phải chạy OMPL thô"
                     if any(x.get("fallback") for x in ok) else ""))
        mp.rec = None
        return 0
    except Fail as e:
        print(f"\nDỪNG: {e}")
        try:
            if obj in sc.attached_objects():
                print(f"  lưu ý: '{obj}' vẫn đang gắn vào tay trong Planning Scene "
                      f"(ros2 run robot7dof_bridge scene clear, hoặc chạy lại pick_place để nạp lại scene)")
        except (RuntimeError, TimeoutError):
            pass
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
