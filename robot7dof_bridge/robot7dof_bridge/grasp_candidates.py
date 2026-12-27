"""Sinh các hướng gắp và thả để thử: từ trên, từ bên hông, tự chọn, theo góc người dùng đặt. Phần của PickPlace, tách riêng ngày 25/12/2026.

Một hướng = (tên, R 3x3 của tool, điểm chờ mm, điểm đích mm, bề rộng kẹp mm), hệ world. Chấm điểm và chọn hướng: pick_access.py."""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np
from shape_msgs.msg import SolidPrimitive

from robot7dof_bridge import kin
from robot7dof_bridge.move_pose import rpy_to_mat
from robot7dof_bridge.pick_const import FINGER_MAX_MM, FRAME, PLACE_CLEARANCE_MM
from robot7dof_bridge.pick_safety import Fail
from robot7dof_bridge.scene import obj_pose_mm

GRASP_MODES = ("top", "side", "auto")
KIND_NAME = {"top": "trên", "side": "hông"}
PLACE_ALIGN_MM = 60.0
SQUARE_TOL_MM = 3.0        # hai cạnh đáy lệch nhau không quá mức này thì coi là đáy vuông: quay 90° vẫn song song
SKEW_MAX_DEG = 10.0     # trục đóng ngón lệch mặt vật quá mức này = kẹp lệch (vật hộp 28 mm, ngón tì lên cạnh, dễ xoay vật)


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
    auto: bool = False                          # so gắp trên với gắp hông: tính điểm trọng tâm
    place_ok: Optional[Callable] = None         # place_ok(R, đầu ngón mm) -> có nghiệm IK ở chỗ thả hay không

    def kind(self, R):
        return grasp_kind(R) if self.auto else ""

    def skew_deg(self, R):
        """Trục đóng ngón lệch khỏi pháp tuyến mặt kẹp bao nhiêu độ. Trụ đứng: lệch khỏi mặt phẳng ngang."""
        if self.axes is not None:
            return kin.grasp_misalignment_deg(R, self.axes)
        return math.degrees(math.asin(min(1.0, abs(float(np.asarray(R, float)[2, 1])))))

    def split_flat(self, cands):
        """(kẹp phẳng, kẹp lệch). Kẹp lệch quá SKEW_MAX_DEG thì ngón chỉ tì lên cạnh vật: chỉ dùng khi không còn hướng phẳng nào."""
        flat = [c for c in cands if self.skew_deg(c[1]) <= SKEW_MAX_DEG]
        return flat, [c for c in cands if self.skew_deg(c[1]) > SKEW_MAX_DEG]

    def lever_mm(self, R, tip_mm):
        return kin.grasp_lever_mm(R, tip_mm, self.center, self.size, self.yaw)


class GraspCandidates:
    """Mixin của PickPlace: dùng self.p (tham số pick), self.mp (MovePose), self.round."""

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

    def _place_turns(self, size):
        """Các góc quay thêm (rad) quanh trục đứng mà cạnh vật vẫn song song với hướng chỗ thả. None = trụ tròn, góc nào cũng được."""
        if getattr(self, "round", False):
            return None
        half = (0.0, math.pi)
        return half + (math.pi / 2, -math.pi / 2) if abs(size[0] - size[1]) <= SQUARE_TOL_MM else half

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
            turns = self._place_turns(size)
            if turns is not None:
                # cạnh vật luôn song song với hướng chỗ thả (yaw 0: trục X của vật // trục X world); thử trước góc ít phải xoay cổ tay nhất
                for a_ in sorted(turns, key=lambda t: abs((t - dth + math.pi) % (2 * math.pi) - math.pi)):
                    variants.append((f"cạnh vật song song hướng chỗ thả {pyaw:.0f}°, quay {math.degrees(a_):+.0f}°", a_))
            else:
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

            turns = self._place_turns(size)
            if turns is None:
                yaws = sorted(range(-180, 180, 15), key=score)
            else:                                    # yaw tay nào đưa cạnh vật về song song với hướng chỗ thả
                Ro = rpy_to_mat(r, p_, 0.0) @ R_used.T @ R_obj
                k = 0 if abs(Ro[2, 0]) < 0.7 else 1
                h0 = math.degrees(math.atan2(Ro[1, k], Ro[0, k])) - 90.0 * k
                yaws = sorted(((pyaw - h0 + math.degrees(t) + 180.0) % 360.0 - 180.0 for t in turns), key=score)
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
