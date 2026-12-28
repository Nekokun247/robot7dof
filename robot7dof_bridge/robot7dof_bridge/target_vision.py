#!/usr/bin/env python3
"""
target_vision.py - Bộ nhận, lọc ổn định đa khung, hình học 2D SAT và đồng bộ vật gắp từ /targets/json (Phần F - v4).

Đặc điểm chính:
  - Lazy JSON parsing + threading.Condition: không tốn GIL/CPU khi robot đang chạy, không lỡ khung hình mới.
  - Khóa đa khung hình với freshness barrier, trung vị tọa độ, trung bình tròn góc (bội 2 hoặc bội 4 cho đáy vuông),
    bỏ qua khung nhiễu tròn và loại trừ tạm ứng viên rung (jitter_fails >= 3) để tránh đói ứng viên đứng yên.
  - Giữ nguyên chẩn đoán gốc (last_diag) khi luồng vẫn tươi nhưng ứng viên bị lọc.
  - Kiểm tra tách trục 2D (SAT) chính xác cho ô thả trong chế độ --loop và gộp 1 RPC trong load_scene_preserve.
"""
from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np
from moveit_msgs.msg import CollisionObject
from std_msgs.msg import String

from robot7dof_bridge.scene import FRAME, SceneClient, make_object
from robot7dof_bridge.vision_freshness import fresh_age, result_capture_stamp, newer_capture, TARGET_MAX_AGE_S


@dataclass(frozen=True)
class TargetFilterConfig:
    """Tham số lọc và khóa mục tiêu từ /targets/json."""
    class_name: Optional[str] = None
    min_conf: float = 0.5
    require_stable: bool = True
    floor_z_mm: float = 0.0
    snap_bottom_to_floor: bool = True
    select: str = "nearest"                         # "nearest" | "conf"
    base_xy_mm: Tuple[float, float] = (0.0, 0.0)
    reach_mm: Tuple[float, float] = (80.0, 560.0)
    settle_s: float = 0.25
    lock_frames: int = 4
    max_pos_std_mm: float = 3.0
    nominal_size_mm: Optional[Tuple[float, float, float]] = None
    size_tol_mm: float = 18.0


@dataclass
class DetectedTarget:
    """Thông tin một vật gắp đã khóa ổn định trong hệ tọa độ world (đơn vị mm và độ)."""
    cls_id: int
    name: str
    conf: float
    center_mm: List[float]       # [x, y, z] tâm khối hình học (mm)
    top_center_mm: List[float]   # [x, y, z] tâm mặt trên (mm)
    size_mm: List[float]         # [dài L, rộng W, cao H] (mm)
    yaw_deg: float               # góc cạnh dài trong mặt phẳng ngang [-90, 90)
    grasp_width_mm: float
    is_round: bool
    stable: bool
    stamp_ros: float
    n_samples: int = 1
    pose_note: str = ""
    round_warn: bool = False
    pose_src: str = ""           # "color" / "depth"; trống: yolo_detector bản cũ không báo


# ------------------------------------------------------------------ hình học 2D thuần
def _circular_mean_yaw_deg(yaws_deg: Sequence[float], square_sym: bool = False) -> float:
    """Trung bình tròn góc yaw (độ).
    - Hình chữ nhật (square_sym=False): đối xứng 180° (bội 2), trả về [-90°, 90°).
    - Đáy vuông (square_sym=True, L/W <= 1.15): đối xứng 90° (bội 4), trả về [-45°, 45°).
    """
    k = 4.0 if square_sym else 2.0
    s = sum(math.sin(math.radians(a) * k) for a in yaws_deg)
    c = sum(math.cos(math.radians(a) * k) for a in yaws_deg)
    if abs(s) < 1e-9 and abs(c) < 1e-9:
        return float(yaws_deg[-1])
    ang = math.degrees(math.atan2(s, c)) / k
    if square_sym:
        return (ang + 45.0) % 90.0 - 45.0
    return (ang + 90.0) % 180.0 - 90.0


def box_2d_clear(
    c1_xy: Sequence[float],
    sz1_xy: Sequence[float],
    yaw1_deg: float,
    c2_xy: Sequence[float],
    sz2_xy: Sequence[float],
    yaw2_deg: float,
    clear_mm: float = 10.0,
    c2_is_circle: bool = False,
) -> bool:
    """Kiểm tra 2 hình trên mặt phẳng XY có cách nhau ít nhất `clear_mm` bằng định lý trục tách 2D (SAT)."""
    dx = float(c2_xy[0]) - float(c1_xy[0])
    dy = float(c2_xy[1]) - float(c1_xy[1])
    hx1, hy1 = 0.5 * float(sz1_xy[0]) + 0.5 * clear_mm, 0.5 * float(sz1_xy[1]) + 0.5 * clear_mm
    r1, r2 = math.radians(yaw1_deg), math.radians(yaw2_deg)
    u1x, u1y = math.cos(r1), math.sin(r1)
    v1x, v1y = -u1y, u1x

    if c2_is_circle:
        rad = 0.5 * float(sz2_xy[0]) + 0.5 * clear_mm
        lx = abs(dx * u1x + dy * u1y)
        ly = abs(dx * v1x + dy * v1y)
        qx = max(lx - hx1, 0.0)
        qy = max(ly - hy1, 0.0)
        return (qx * qx + qy * qy) > (rad * rad)

    hx2, hy2 = 0.5 * float(sz2_xy[0]) + 0.5 * clear_mm, 0.5 * float(sz2_xy[1]) + 0.5 * clear_mm
    u2x, u2y = math.cos(r2), math.sin(r2)
    v2x, v2y = -u2y, u2x

    for ax, ay in ((u1x, u1y), (v1x, v1y), (u2x, u2y), (v2x, v2y)):
        dist = abs(dx * ax + dy * ay)
        proj1 = hx1 * abs(u1x * ax + u1y * ay) + hy1 * abs(v1x * ax + v1y * ay)
        proj2 = hx2 * abs(u2x * ax + u2y * ay) + hy2 * abs(v2x * ax + v2y * ay)
        if dist > (proj1 + proj2):
            return True
    return False


def match_nominal_size(
    measured_mm: Sequence[float],
    nominal_mm: Sequence[float],
    tol_mm: float = 18.0,
) -> Tuple[Optional[List[float]], str]:
    """Khớp kích thước đo (L, W, H) với các tư thế đứng/nằm hợp lệ của khối danh định."""
    lm, wm, hm = float(measured_mm[0]), float(measured_mm[1]), float(measured_mm[2])
    if wm > lm:
        lm, wm = wm, lm
    d = [float(x) for x in nominal_mm[:3]]
    candidates, seen = [], set()
    for i in range(3):
        hc = d[i]
        rem = sorted([d[j] for j in range(3) if j != i], reverse=True)
        key = (round(rem[0], 2), round(rem[1], 2), round(hc, 2))
        if key not in seen:
            seen.add(key)
            candidates.append(list(key))

    best_cfg, best_err = None, math.inf
    for cfg in candidates:
        lc, wc, hc = cfg
        err = abs(hm - hc) + 0.5 * (abs(lm - lc) + abs(wm - wc))
        if err < best_err:
            best_err, best_cfg = err, cfg

    lc, wc, hc = best_cfg
    if abs(hm - hc) > tol_mm or abs(lm - lc) > tol_mm or abs(wm - wc) > tol_mm:
        return None, f"{lm:.0f}x{wm:.0f}x{hm:.0f} lệch {lc:.0f}x{wc:.0f}x{hc:.0f} mm"
    return best_cfg, ("đứng" if hc >= max(lc, wc) else "nằm ngang")


# ------------------------------------------------------------------ client ROS 2
class YoloTargetClient:
    """Lắng nghe /targets/json bằng lazy-parsing + threading.Condition."""

    def __init__(self, node, topic: str = "/targets/json", max_age_s: float = TARGET_MAX_AGE_S):
        self.node = node
        self.topic = topic
        self.max_age_s = float(max_age_s)
        self._cond = threading.Condition()
        self._raw_str: Optional[str] = None
        self._t_recv_mono: float = 0.0
        self._seq: int = 0
        self._parsed_seq: int = -1
        self._parsed_cache: Optional[dict] = None
        self.last_diag: str = ""
        self.sub = node.create_subscription(String, topic, self._on_msg, 10)

    def _on_msg(self, msg: String):
        with self._cond:
            self._raw_str = msg.data
            self._t_recv_mono = time.monotonic()
            self._seq += 1
            self._cond.notify_all()

    def _wait_next(self, last_seq: int, min_recv_mono: float, deadline: float) -> Tuple[Optional[dict], int, str]:
        """Chờ bản tin mới hơn `last_seq` và `min_recv_mono` tới tối đa `deadline`."""
        with self._cond:
            while True:
                now = time.monotonic()
                if self._raw_str is not None and self._seq > last_seq and self._t_recv_mono >= min_recv_mono:
                    if (now - self._t_recv_mono) <= self.max_age_s:
                        seq = self._seq
                        if self._parsed_seq == seq and self._parsed_cache is not None:
                            return self._parsed_cache, seq, ""
                        raw = self._raw_str
                        break
                rem = deadline - now
                if rem <= 0.0:
                    if self._raw_str is None:
                        return None, last_seq, f"chưa nhận được bản tin nào trên {self.topic}"
                    age = now - self._t_recv_mono
                    if age > self.max_age_s:
                        return None, last_seq, f"bản tin {self.topic} đã cũ ({age:.1f} s > {self.max_age_s:.1f} s)"
                    return None, last_seq, ""  # luồng vẫn tươi -> giữ nguyên last_diag thật từ _filter_frame
                self._cond.wait(timeout=min(rem, 0.05))

        try:
            data = json.loads(raw)
        except ValueError:
            return None, seq, "JSON không hợp lệ"
        with self._cond:
            if self._seq == seq:
                self._parsed_seq = seq
                self._parsed_cache = data
        return data, seq, ""

    def _filter_frame(
        self,
        data: dict,
        cfg: TargetFilterConfig,
        ignore_xy: Sequence[Tuple[float, float, float]],
    ) -> Tuple[List[DetectedTarget], str]:
        if not isinstance(data, dict):
            return [], "JSON không hợp lệ"
        stamp_capture = result_capture_stamp(data)
        if fresh_age(stamp_capture, self.node.get_clock().now().nanoseconds * 1e-9, self.max_age_s) is None:
            return [], "ảnh camera đã cũ hoặc timestamp không hợp lệ"
        wf = str(data.get("world_frame") or "").lstrip("/")
        if wf != FRAME:
            return [], f"thiếu TF sang '{FRAME}' (world_frame='{wf}')"
        raw_list = data.get("targets") or []
        if not raw_list:
            return [], "không có vật nào trong khung hình"

        stamp_ros = stamp_capture
        bx, by = cfg.base_xy_mm
        r_min, r_max = cfg.reach_mm
        counts = {"not_ok": 0, "unstable": 0, "conf": 0, "cls": 0, "ignore": 0, "reach": 0, "size": 0}
        out: List[DetectedTarget] = []

        for t in raw_list:
            if not isinstance(t, dict) or not t.get("observed", True) or not t.get("ok") or not t.get("graspable"):
                counts["not_ok"] += 1
                continue
            if cfg.require_stable and not t.get("stable", False):
                counts["unstable"] += 1
                continue
            conf = float(t.get("conf", 0.0))
            if conf < cfg.min_conf:
                counts["conf"] += 1
                continue
            name = str(t.get("name", ""))
            if cfg.class_name and name != cfg.class_name:
                counts["cls"] += 1
                continue

            cw = t.get("center_world_mm")
            tw = t.get("top_center_world_mm")
            sz = t.get("size_mm")
            if not cw or not sz or len(cw) < 3 or len(sz) < 3:
                counts["not_ok"] += 1
                continue
            cx, cy, cz = float(cw[0]), float(cw[1]), float(cw[2])
            l_mm, w_mm, h_mm = float(sz[0]), float(sz[1]), float(sz[2])
            if not all(math.isfinite(v) for v in (cx, cy, cz, l_mm, w_mm, h_mm)) or min(l_mm, w_mm, h_mm) <= 1.0:
                counts["not_ok"] += 1
                continue

            if any(math.hypot(cx - ix, cy - iy) <= ir for ix, iy, ir in ignore_xy):
                counts["ignore"] += 1
                continue

            dist_base = math.hypot(cx - bx, cy - by)
            if dist_base < r_min or dist_base > r_max:
                counts["reach"] += 1
                continue

            if cfg.snap_bottom_to_floor:
                top_z = float(tw[2]) if (tw and len(tw) >= 3) else (cz + h_mm / 2.0)
                h_eff = max(top_z - cfg.floor_z_mm, 5.0)
                cz = cfg.floor_z_mm + h_eff / 2.0
                h_mm = h_eff

            if cfg.nominal_size_mm is not None:
                matched, _ = match_nominal_size((l_mm, w_mm, h_mm), cfg.nominal_size_mm, tol_mm=cfg.size_tol_mm + 4.0)
                if matched is None:
                    counts["size"] += 1
                    continue

            out.append(
                DetectedTarget(
                    cls_id=int(t.get("cls", 0)),
                    name=name,
                    conf=conf,
                    center_mm=[cx, cy, cz],
                    top_center_mm=[
                        float(tw[0]) if tw else cx,
                        float(tw[1]) if tw else cy,
                        float(tw[2]) if tw else (cz + h_mm / 2.0),
                    ],
                    size_mm=[l_mm, w_mm, h_mm],
                    yaw_deg=float(t.get("yaw_world_deg", 0.0)),
                    grasp_width_mm=float(t.get("grasp_width_mm", min(l_mm, w_mm))),
                    is_round=bool(t.get("round", False)),
                    stable=bool(t.get("stable", False)),
                    pose_src=str(t.get("pose_src", "")),
                    stamp_ros=stamp_ros,
                )
            )

        if out:
            return out, ""
        parts = [f"{k}={v}" for k, v in counts.items() if v > 0]
        return [], f"thấy {len(raw_list)} vật nhưng đều bị loại ({', '.join(parts)})"

    def wait_for_target(
        self,
        cfg: TargetFilterConfig,
        timeout_s: float = 5.0,
        ignore_xy: Sequence[Tuple[float, float, float]] = (),
    ) -> Optional[DetectedTarget]:
        """Chờ khung mới sau `cfg.settle_s` giây và gom `cfg.lock_frames` khung để lấy trung vị."""
        if cfg.settle_s > 0.0:
            time.sleep(float(cfg.settle_s))
        min_recv = time.monotonic()
        capture_barrier = self.node.get_clock().now().nanoseconds * 1e-9
        last_capture_stamp = None
        deadline = min_recv + max(0.2, float(timeout_s))
        bx, by = cfg.base_xy_mm
        need_n = max(1, int(cfg.lock_frames))

        last_seq = -1
        samples: List[DetectedTarget] = []
        anchor_xy: Optional[Tuple[float, float]] = None
        local_reject: List[Tuple[float, float, float]] = []
        jitter_fails = 0
        self.last_diag = ""

        while time.monotonic() < deadline:
            data, last_seq, err = self._wait_next(last_seq, min_recv, deadline)
            if data is None:
                if err:
                    self.last_diag = err
                break

            stamp = result_capture_stamp(data)
            now_ros = self.node.get_clock().now().nanoseconds * 1e-9
            if now_ros + 0.03 < capture_barrier:
                self.last_diag = "đồng hồ ROS đổi epoch trong khi khóa mục tiêu"
                return None
            if (fresh_age(stamp, now_ros, self.max_age_s) is None
                    or stamp < capture_barrier
                    or not newer_capture(stamp, last_capture_stamp, now_ros)):
                self.last_diag = "ảnh cũ/trùng hoặc chụp trước khi robot ổn định"
                samples.clear()
                anchor_xy = None
                jitter_fails = 0
                continue
            if last_capture_stamp is not None and stamp <= last_capture_stamp:
                samples.clear()
                anchor_xy = None
                jitter_fails = 0
            last_capture_stamp = stamp

            all_ignore = list(ignore_xy) + local_reject
            cands, diag = self._filter_frame(data, cfg, all_ignore)
            if not cands:
                self.last_diag = diag
                samples.clear()
                anchor_xy = None
                jitter_fails = 0
                continue

            if anchor_xy is None:
                if cfg.select == "conf":
                    cands.sort(key=lambda x: -x.conf)
                else:
                    cands.sort(key=lambda x: math.hypot(x.center_mm[0] - bx, x.center_mm[1] - by))
                chosen = cands[0]
                anchor_xy = (chosen.center_mm[0], chosen.center_mm[1])
                samples = [chosen]
                jitter_fails = 0
            else:
                ax, ay = anchor_xy
                best = min(cands, key=lambda x: math.hypot(x.center_mm[0] - ax, x.center_mm[1] - ay))
                if math.hypot(best.center_mm[0] - ax, best.center_mm[1] - ay) > 15.0:
                    samples = [best]
                    anchor_xy = (best.center_mm[0], best.center_mm[1])
                    jitter_fails = 0
                else:
                    samples.append(best)

            if len(samples) < need_n:
                self.last_diag = f"đang gom khung ổn định ({len(samples)}/{need_n})"
                continue

            win = samples[-need_n:]
            pts = np.array([s.center_mm for s in win], dtype=float)
            std_xy = float(np.hypot(np.std(pts[:, 0]), np.std(pts[:, 1])))
            if std_xy > cfg.max_pos_std_mm:
                self.last_diag = f"vị trí chưa yên (std_xy={std_xy:.1f} mm > {cfg.max_pos_std_mm:.1f} mm)"
                jitter_fails += 1
                if jitter_fails >= 3 and anchor_xy is not None:
                    local_reject.append((anchor_xy[0], anchor_xy[1], 25.0))
                    samples.clear()
                    anchor_xy = None
                    jitter_fails = 0
                else:
                    samples = samples[-(need_n // 2):]
                continue
            jitter_fails = 0

            med_c = np.median(pts, axis=0).tolist()
            med_top = np.median(np.array([s.top_center_mm for s in win], float), axis=0).tolist()
            med_sz = np.median(np.array([s.size_mm for s in win], float), axis=0).tolist()
            pose_note = ""
            round_votes = sum(1 for s in win if s.is_round)
            round_warn = False

            if cfg.nominal_size_mm is not None:
                matched_sz, note = match_nominal_size(med_sz, cfg.nominal_size_mm, tol_mm=cfg.size_tol_mm)
                if matched_sz is None:
                    self.last_diag = f"sai kích thước danh định ({note})"
                    local_reject.append((med_c[0], med_c[1], 25.0))
                    samples.clear()
                    anchor_xy = None
                    continue
                med_sz, pose_note = matched_sz, note
                if cfg.snap_bottom_to_floor:
                    med_c[2] = cfg.floor_z_mm + med_sz[2] / 2.0
                    med_top[2] = cfg.floor_z_mm + med_sz[2]
                round_warn = round_votes > 0
                is_round = False
            else:
                is_round = round_votes > (len(win) // 2)

            ratio_xy = max(med_sz[0], med_sz[1]) / max(min(med_sz[0], med_sz[1]), 1.0)
            yaw_src = [s.yaw_deg for s in win if not s.is_round] or [s.yaw_deg for s in win]
            mean_yaw = 0.0 if is_round else _circular_mean_yaw_deg(yaw_src, square_sym=(ratio_xy <= 1.15))

            self.last_diag = ""
            return DetectedTarget(
                cls_id=win[-1].cls_id,
                name=win[-1].name,
                conf=float(np.mean([s.conf for s in win])),
                center_mm=med_c,
                top_center_mm=med_top,
                size_mm=med_sz,
                yaw_deg=mean_yaw,
                grasp_width_mm=min(med_sz[0], med_sz[1]),
                is_round=is_round,
                stable=True,
                stamp_ros=win[-1].stamp_ros,
                n_samples=len(win),
                pose_note=pose_note,
                round_warn=round_warn,
                pose_src="color" if all(s.pose_src == "color" for s in win) else ("depth" if any(s.pose_src for s in win) else ""),
            )
        return None


# ------------------------------------------------------------------ đồng bộ Planning Scene
def load_scene_preserve(
    sc: SceneClient,
    base_objs: Sequence[CollisionObject],
    preserve_prefixes: Tuple[str, ...] = ("cam_obs_",),
) -> List[str]:
    """Nạp đối tượng nền (table, vật cản tĩnh) bằng 1 lần sc.get(), KHÔNG xóa cam_obs_*."""
    keep = {o.id for o in base_objs}
    ps = sc.get()
    att_ids = [a.object.id for a in ps.robot_state.attached_collision_objects]
    detached = []
    for k in att_ids:
        if k in keep or k.startswith("yolo_"):
            sc.detach(k)
            detached.append(k)
    world_ids = {o.id for o in ps.world.collision_objects} | set(detached)
    gone = [
        k for k in world_ids
        if k not in keep and not any(k.startswith(pfx) for pfx in preserve_prefixes)
    ]
    rm = []
    for k in gone:
        c = CollisionObject(id=k, operation=CollisionObject.REMOVE)
        c.header.frame_id = FRAME
        rm.append(c)
    sc.apply(world_objects=rm + list(base_objs))
    return gone


def sync_target_to_scene(sc: SceneClient, target: DetectedTarget, obj_id: str) -> CollisionObject:
    """Nạp hoặc cập nhật vật gắp vào Planning Scene."""
    if obj_id in sc.attached_objects():
        sc.detach(obj_id)
    co = make_object(
        oid=obj_id,
        kind="box",
        size_mm=target.size_mm,
        pos_mm=target.center_mm,
        yaw_deg=target.yaw_deg,
        op=CollisionObject.ADD,
    )
    sc.apply(world_objects=[co])
    return co


def remove_from_scene(sc: SceneClient, obj_id: str) -> None:
    """Gỡ một đối tượng đơn lẻ khỏi Planning Scene (dùng khi bỏ qua ứng viên lỗi trong --loop)."""
    c = CollisionObject(id=obj_id, operation=CollisionObject.REMOVE)
    c.header.frame_id = FRAME
    sc.apply(world_objects=[c])