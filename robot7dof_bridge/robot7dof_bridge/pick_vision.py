"""Gắp theo YOLO: chờ vật ổn định, xác nhận từ màn hình, chạy nhiều vật liên tiếp; phát trạng thái nhiệm vụ. Tách từ pick_place ngày 25/12/2026."""
from __future__ import annotations

import dataclasses
import json
import math
import os
import time

from rclpy.duration import Duration as RclDuration
from std_msgs.msg import String

from robot7dof_bridge.move_pose import ARM_JOINTS
from robot7dof_bridge.pick_log import print  # noqa: A004
from robot7dof_bridge.pick_safety import Fail
from robot7dof_bridge.target_vision import TargetFilterConfig, remove_from_scene, sync_target_to_scene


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
            raise Fail("các ô thả dự kiến đều bị vật cản chiếm chỗ (thả nhiều vật liên tiếp: thêm --place-offset DX DY)")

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
        if tgt.pose_src == "depth":
            print("  CẢNH BÁO: tâm và góc lấy từ độ sâu (không khớp được cạnh trên ảnh màu): có thể lệch vài mm và 5-15°, kiểm khe trước khi kẹp")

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
                 size=[round(float(v), 1) for v in tgt.size_mm], yaw=round(float(tgt.yaw_deg), 1),
                 rough=getattr(tgt, "pose_src", "") == "depth")     # tâm và góc chỉ lấy từ độ sâu: có thể lệch vài mm và 5-15°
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
                d.update(self.pp.mp.blocked() if d["state"] == "RUN" else dict(wait=-1.0, wait_leave=False, wait_cam=False))    # đứng lại vì vật cản / mất camera
                if d["wait"] >= 1.0:
                    self.pp.timer.blocked()
                d["online"] = self.pp.mp.online is not None      # có né vật cản động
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
