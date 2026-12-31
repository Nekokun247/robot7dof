"""Đồng bộ vật cản từ camera (/obstacles/json) -> Planning Scene của MoveIt2 (tĩnh, bán tĩnh & động).

    ros2 run robot7dof_bridge vision_scene_sync
    ros2 run robot7dof_bridge vision_scene_sync --ros-args -p vel_pad_s:=0.15 -p inflate_xy_mm:=10.0

Bảo đảm an toàn & tối ưu:
  - Fail-safe mất luồng: chỉ xóa vật cản theo missing_s dựa trên mốc t_msg đang nhận; mất luồng -> giữ nguyên.
  - Vùng chết vận tốc đứng |vz| < 0.03 m/s + không cộng trùng pad_z_up; chặn trần bất định unc_mm.
  - Bù trễ theo đồng hồ ROS (tương thích cả sim_time và thực tế), không mất tín hiệu đánh thức worker.
  - Tự động hoãn _recheck_once() khi đang có vật cản động và cập nhật lại ngay khi đổi tham số lúc chạy.
  - /vision_scene_sync/status (std_msgs/String JSON, ~10 Hz, latched): {"ok", "age_s", "scene_ok", "n_obj",
    "n_moving", "n_occluded"}. ok = luồng vật cản còn tươi (age_s <= fresh_s) VÀ lần cập nhật Planning Scene
    gần nhất thành công. Nơi ra lệnh chuyển động nên chặn khi ok = false: khi mất luồng, scene giữ nguyên vật
    cản cũ (an toàn cho vật đã biết) nhưng không còn thấy vật cản MỚI.
"""
import json
import math
import signal
import threading
import time

import rclpy
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from robot7dof_bridge.scene import FRAME, make_object
from robot7dof_bridge.vision_freshness import (fresh_age, result_capture_stamp, newer_capture,
                                               age_since_receive, SCENE_INPUT_MAX_AGE_S)

# VisionGate cộng tuổi ảnh với tuổi của chính bản tin trạng thái rồi so với fresh_s (0.5 s). Phát 5 lần/giây thì riêng bản tin đã ăn tới 0.2 s,
# ảnh trễ 0.3 s (đỉnh đo được trên máy thật) là báo hỏng giả; 10 lần/giây còn 0.1 s.
STATUS_PERIOD_S = 0.1

# (tên_param_ros, tên_thuộc_tính, giá_trị_mặc_định, hàm_ép_kiểu)
_PARAM_SPECS = (
    ("prefix", "prefix", "cam_obs_", str),
    ("period", "period", 0.15, float),
    ("dyn_period", "dyn_period", 0.05, float),
    ("tol_pos_mm", "tol_pos", 8.0, float),
    ("tol_size_mm", "tol_size", 8.0, float),
    ("tol_deg", "tol_deg", 5.0, float),
    ("dyn_tol_pos_mm", "dyn_tol_pos", 4.0, float),
    ("round_ratio", "round_ratio", 1.15, float),
    ("inflate_xy_mm", "inflate_xy", 10.0, float),
    ("inflate_z_mm", "inflate_z", 5.0, float),
    ("vel_pad_s", "vel_pad_s", 0.15, float),
    ("max_vel_pad_mm", "max_vel_pad_mm", 120.0, float),
    ("k_vel_std", "k_vel_std", 1.0, float),
    ("compensate_latency", "comp_latency", True, bool),
    ("snap_to_board", "snap_to_board", True, bool),
    ("board_z_mm", "board_z", 2.0, float),
    ("skip_edge", "skip_edge", False, bool),
    ("missing_s", "missing_s", 0.15, float),
    ("stale_warn_s", "stale_warn_s", 3.0, float),
    ("check_s", "check_s", 2.0, float),
    ("srv_timeout_s", "srv_timeout", 2.0, float),
    ("clear_on_exit", "clear_on_exit", True, bool),
    ("fresh_s", "fresh_s", 0.5, float),
    ("capture_max_age_s", "capture_max_age_s", SCENE_INPUT_MAX_AGE_S, float),
)


def _remove_op(oid):
    c = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
    c.header.frame_id = FRAME
    return c


def _box_yaw_diff(a, b):
    """Độ lệch góc (độ) giữa hai hình hộp trên mặt ngang (đối xứng 180°)."""
    return abs((a - b + 90.0) % 180.0 - 90.0)


def box_equivalent(cur, prev, tol_pos, tol_size, tol_deg, round_ratio):
    """True nếu hai khối hộp (size, pos, yaw) nằm trong ngưỡng chống rung — xét cả hoán đổi L/W xoay 90°."""
    sz1, pos1, yaw1 = cur
    sz0, pos0, yaw0 = prev
    if max(abs(a - b) for a, b in zip(pos1, pos0)) > tol_pos:
        return False
    if abs(sz1[2] - sz0[2]) > tol_size:
        return False

    ratio = max(sz1[0], sz1[1]) / max(min(sz1[0], sz1[1]), 1.0)
    same_dims = abs(sz1[0] - sz0[0]) <= tol_size and abs(sz1[1] - sz0[1]) <= tol_size
    if same_dims and (ratio < round_ratio or _box_yaw_diff(yaw1, yaw0) <= tol_deg):
        return True
    swap_dims = abs(sz1[0] - sz0[1]) <= tol_size and abs(sz1[1] - sz0[0]) <= tol_size
    if swap_dims and (ratio < round_ratio or _box_yaw_diff(yaw1, yaw0 + 90.0) <= tol_deg):
        return True
    return False


def box_from_obstacle(o, prefix, inflate_xy, inflate_z, snap_to_board, board_z,
                      vel_pad_s=0.15, max_vel_pad_mm=120.0, latency_s=0.0, k_vel_std=1.0):
    """Chuyển 1 mục trong /obstacles/json -> (oid, size_mm, pos_mm, yaw_deg, is_moving) hoặc None."""
    cw = o.get("center_world_mm")
    sz = o.get("size_mm")
    if not cw or not sz or len(cw) < 3 or len(sz) < 3 or "id" not in o:
        return None
    try:
        vals = [
            float(cw[0]), float(cw[1]), float(cw[2]),
            float(sz[0]), float(sz[1]), float(sz[2]),
            float(o.get("yaw_world_deg", 0.0)),
        ]
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    px, py, pz, l_mm, w_mm, h_mm, yaw = vals
    if l_mm <= 0.0 or w_mm <= 0.0 or h_mm <= 0.0:
        return None

    sx = max(l_mm + inflate_xy, 5.0)
    sy = max(w_mm + inflate_xy, 5.0)
    if snap_to_board:
        z_bot = board_z
        z_top = max(pz + h_mm / 2.0 + inflate_z, h_mm + inflate_z, z_bot + 5.0)
    else:
        z_top = pz + (h_mm + inflate_z) / 2.0
        z_bot = max(pz - (h_mm + inflate_z) / 2.0, board_z)

    is_moving = bool(o.get("is_moving", False))
    vw = o.get("vel_world_mps")
    if is_moving and (vel_pad_s > 0.0 or latency_s > 0.0) and vw and len(vw) >= 3:
        try:
            vx, vy, vz = float(vw[0]), float(vw[1]), float(vw[2])
        except (TypeError, ValueError):
            vx = vy = vz = 0.0
        if all(math.isfinite(x) for x in (vx, vy, vz)):
            vz_eff = vz if abs(vz) >= 0.03 else 0.0  # vùng chết chống rung chiều cao khi trượt ngang
            lat = max(0.0, min(float(latency_s), 0.15))
            if lat > 0.0:
                px += vx * lat * 1000.0
                py += vy * lat * 1000.0
                if not snap_to_board and vz_eff != 0.0:
                    dz_l = vz_eff * lat * 1000.0
                    z_top += dz_l
                    z_bot = max(z_bot + dz_l, board_z)

            if vel_pad_s > 0.0:
                dx = vx * vel_pad_s * 1000.0
                dy = vy * vel_pad_s * 1000.0
                dz = vz_eff * vel_pad_s * 1000.0
                dxy = math.hypot(dx, dy)
                if dxy > max_vel_pad_mm and dxy > 1e-6:
                    sc = max_vel_pad_mm / dxy
                    dx, dy = dx * sc, dy * sc
                rad = math.radians(yaw)
                c, s = math.cos(rad), math.sin(rad)
                v_std = max(0.0, float(o.get("vel_std_mps", 0.0)))
                unc_mm = min(2.0 * k_vel_std * v_std * vel_pad_s * 1000.0, 0.4 * max_vel_pad_mm)

                pad_x = abs(dx * c + dy * s) + unc_mm
                pad_y = abs(-dx * s + dy * c) + unc_mm
                pad_z_up = max(0.0, dz)

                sv = o.get("size_vel_mps")
                if sv and len(sv) >= 3:
                    edge = bool(o.get("touches_edge"))
                    sv_xy_thr = 0.0 if edge else 0.05
                    sv_h_thr = 0.04 if edge else 0.08
                    try:
                        sv_l, sv_w, sv_h = float(sv[0]), float(sv[1]), float(sv[2])
                        if math.isfinite(sv_l) and sv_l > sv_xy_thr:
                            pad_x += sv_l * vel_pad_s * 1000.0
                        if math.isfinite(sv_w) and sv_w > sv_xy_thr:
                            pad_y += sv_w * vel_pad_s * 1000.0
                        if math.isfinite(sv_h) and sv_h > sv_h_thr:
                            pad_z_up = max(pad_z_up, sv_h * vel_pad_s * 1000.0)
                    except (TypeError, ValueError):
                        pass

                sx += min(pad_x, max_vel_pad_mm)
                sy += min(pad_y, max_vel_pad_mm)
                px += 0.5 * dx
                py += 0.5 * dy
                if pad_z_up > 0.0:
                    z_top += min(pad_z_up, max_vel_pad_mm)
                if dz < 0.0 and not snap_to_board:
                    z_bot = max(z_bot + max(dz, -max_vel_pad_mm), board_z)

    sh = max(z_top - z_bot, 5.0)
    pz_out = 0.5 * (z_bot + z_top)
    return f"{prefix}{o['id']}", [sx, sy, sh], [px, py, pz_out], yaw, is_moving


def _call_srv(cli, req, timeout=2.0):
    """Gọi dịch vụ bất đồng bộ không chặn; tự dọn pending request nếu quá hạn (chống rò rỉ RAM)."""
    if not cli.service_is_ready():
        return None
    done = threading.Event()
    fut = cli.call_async(req)
    fut.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout):
        try:
            cli.remove_pending_request(fut)
        except Exception:  # noqa: BLE001
            pass
        raise TimeoutError(f"dịch vụ {cli.srv_name} quá hạn {timeout:.1f} s")
    return fut.result()


class VisionSceneSync(Node):
    def __init__(self):
        super().__init__("vision_scene_sync")
        self.declare_parameter("topic", "/obstacles/json")
        for pname, _, default, _ in _PARAM_SPECS:
            self.declare_parameter(pname, default)

        self.lock = threading.Lock()
        self._load_params()
        self.add_post_set_parameters_callback(self._after_set)

        self.seen = {}        # oid -> (size_mm, pos_mm, yaw_deg, is_moving, t_last_msg)
        self.sent = {}        # oid -> (size_mm, pos_mm, yaw_deg, is_moving), chỉ truy cập trong worker
        self._last_raw = []   # lưu mẫu thô gần nhất để tính lại ngay khi đổi tham số lúc chạy
        self._last_lat = 0.0
        self.t_msg = 0.0
        self._capture_at_rx = None
        self._last_capture_stamp = None
        self._applied_at_rx = None
        self._applied_recv = 0.0
        self.has_moving = False
        self.n_occluded = 0
        self.dirty = False
        self.scene_ok = False          # lần áp dụng Planning Scene gần nhất thành công (hoặc không có gì đổi)
        self._t_status = 0.0
        self.pub_status = self.create_publisher(
            String, "~/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

        self.wake = threading.Event()
        self.stop_ev = threading.Event()
        self.apply_cli = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.get_cli = self.create_client(GetPlanningScene, "get_planning_scene")
        topic = str(self.get_parameter("topic").value)
        self.create_subscription(String, topic, self.on_obstacles, 10)
        self.worker = None

        self.get_logger().info(
            f"đồng bộ vật cản {topic} -> Planning Scene (tiền tố '{self.prefix}', "
            f"ngưỡng tĩnh/động {self.tol_pos:.0f}/{self.dyn_tol_pos:.0f} mm, "
            f"nới XY +{self.inflate_xy:.0f} / Z +{self.inflate_z:.0f} mm, "
            f"quét vận tốc {self.vel_pad_s:.2f} s, đáy z={self.board_z:.1f} mm)"
        )

    def _load_params(self):
        for pname, attr, _, cast in _PARAM_SPECS:
            setattr(self, attr, cast(self.get_parameter(pname).value))

    def _rebuild_seen_locked(self, now):
        """Tính lại danh sách seen từ mẫu thô gần nhất dưới self.lock (khi đổi tham số nóng)."""
        any_mov = False
        rebuilt = {}
        for o in self._last_raw:
            if self.skip_edge and o.get("touches_edge"):
                continue
            item = box_from_obstacle(
                o, self.prefix, self.inflate_xy, self.inflate_z, self.snap_to_board, self.board_z,
                self.vel_pad_s, self.max_vel_pad_mm, latency_s=self._last_lat, k_vel_std=self.k_vel_std,
            )
            if item is not None:
                oid, sz, pos, yaw, mov = item
                rebuilt[oid] = (sz, pos, yaw, mov, now)
                any_mov |= mov
        self.seen = rebuilt
        self.has_moving = any_mov

    def _after_set(self, params):
        changed = {p.name for p in params}
        with self.lock:
            self._load_params()
            if (age_since_receive(self._capture_at_rx, self.t_msg, time.monotonic()) <= self.fresh_s
                    and (changed & {
                "prefix", "inflate_xy_mm", "inflate_z_mm", "snap_to_board", "board_z_mm",
                "vel_pad_s", "max_vel_pad_mm", "k_vel_std", "skip_edge",
            })):
                self._rebuild_seen_locked(self.t_msg)
            self.dirty = True
        self.wake.set()

    def start(self):
        """Khởi động luồng worker sau khi node đã được gắn vào executor."""
        if self.worker is None:
            self.worker = threading.Thread(target=self._sync_loop, daemon=True, name="vision_scene_worker")
            self.worker.start()

    def _apply_ops(self, ops):
        ps = PlanningScene()
        ps.is_diff = True
        ps.robot_state.is_diff = True
        ps.world.collision_objects = list(ops)
        res = _call_srv(self.apply_cli, ApplyPlanningScene.Request(scene=ps), timeout=self.srv_timeout)
        if res is None:
            return None
        if not res.success:
            raise RuntimeError("move_group từ chối thay đổi Planning Scene")
        return True

    def _get_scene_ids(self):
        req = GetPlanningScene.Request()
        req.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        res = _call_srv(self.get_cli, req, timeout=self.srv_timeout)
        if res is None:
            return None
        w = {o.id for o in res.scene.world.collision_objects}
        a = {ao.object.id for ao in res.scene.robot_state.attached_collision_objects}
        return w, a

    def on_obstacles(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        wf = data.get("world_frame", "")
        if not wf:
            self.get_logger().warn(
                "dữ liệu /obstacles/json chưa có tọa độ world (kiểm tra camera_tf.launch.py)",
                throttle_duration_sec=5.0,
            )
            return
        if wf != FRAME:
            self.get_logger().warn(f"world_frame '{wf}' khác '{FRAME}'", throttle_duration_sec=5.0)
            return

        with self.lock:
            prefix, inf_xy, inf_z = self.prefix, self.inflate_xy, self.inflate_z
            snap_b, bz, vpad = self.snap_to_board, self.board_z, self.vel_pad_s
            max_vpad, k_vstd = self.max_vel_pad_mm, self.k_vel_std
            comp_lat, skip_edge = self.comp_latency, self.skip_edge

        now = time.monotonic()
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        stamp = result_capture_stamp(data)
        age = fresh_age(stamp, now_ros, self.capture_max_age_s)
        if age is None or not newer_capture(stamp, self._last_capture_stamp, now_ros):
            self.get_logger().warn("bỏ bản tin vật cản cũ/trùng timestamp hoặc sai đồng hồ",
                                   throttle_duration_sec=5.0)
            return
        lat_s = min(age, 0.15) if comp_lat else 0.0
        raw_obs = data.get("obstacles")
        if not isinstance(raw_obs, list) or any(not isinstance(o, dict) for o in raw_obs):
            return
        any_mov = False
        n_occ = sum(1 for o in raw_obs if o.get("occluded"))
        parsed = []
        for o in raw_obs:
            if skip_edge and o.get("touches_edge"):
                continue
            item = box_from_obstacle(
                o, prefix, inf_xy, inf_z, snap_b, bz, vpad, max_vpad,
                latency_s=lat_s, k_vel_std=k_vstd,
            )
            if item is None:
                # Malformed obstacle geometry is not evidence of free space.
                self.get_logger().warn(f"bỏ cả bản tin vật cản: vật id {o.get('id')} sai kích thước/tọa độ", throttle_duration_sec=5.0)
                return
            parsed.append(item)
            any_mov |= item[4]

        with self.lock:
            if self.t_msg > 0 and age_since_receive(self._capture_at_rx, self.t_msg, now) > self.fresh_s:
                self.seen = {oid: (*v[:4], now) for oid, v in self.seen.items()}
            self._last_raw = raw_obs
            self._last_lat = lat_s
            self.t_msg = now
            self._capture_at_rx = age
            self._last_capture_stamp = stamp
            self.has_moving = any_mov
            self.n_occluded = n_occ
            self.dirty = True
            for oid, sz, pos, yaw, mov in parsed:
                self.seen[oid] = (sz, pos, yaw, mov, now)
        self.wake.set()

    def _sync_loop(self):
        t_last_sync = 0.0
        t_last_check = 0.0
        while not self.stop_ev.is_set():
            # Xóa cờ wake TRƯỚC khi đọc self.dirty để không bao giờ bỏ lỡ tín hiệu đánh thức
            self.wake.clear()
            now = time.monotonic()
            with self.lock:
                mov = self.has_moving
                dirty = self.dirty
                period, dyn_period, check_s = self.period, self.dyn_period, self.check_s
            min_dt = dyn_period if mov else period * 0.5
            idle_dt = dyn_period if mov else period
            eff_check_s = (5.0 * check_s) if mov else check_s

            sync_due = (now - t_last_sync >= min_dt) if dirty else (now - t_last_sync >= idle_dt)
            check_due = (now - t_last_check >= eff_check_s)

            if sync_due:
                with self.lock:
                    self.dirty = False
                self._sync_once(now)
                t_last_sync = time.monotonic()

            if check_due:
                self._recheck_once()
                t_last_check = time.monotonic()

            if time.monotonic() - self._t_status >= STATUS_PERIOD_S:
                self._publish_status()

            if sync_due or check_due:
                continue

            rem_sync = (min_dt if dirty else idle_dt) - (now - t_last_sync)
            rem_check = eff_check_s - (now - t_last_check)
            rem_status = STATUS_PERIOD_S - (time.monotonic() - self._t_status)
            self.wake.wait(timeout=max(0.005, min(rem_sync, rem_check, rem_status)))

    def status(self, now=None):
        """Trạng thái cho nơi ra lệnh chuyển động (xem docstring module)."""
        now = time.monotonic() if now is None else now
        with self.lock:
            t_msg, fresh_s = self.t_msg, self.fresh_s
            n_obj = len(self.seen)
            n_mov = sum(1 for v in self.seen.values() if v[3])
            n_occ = self.n_occluded
            age_at_rx, applied_age_at_rx, applied_recv = self._capture_at_rx, self._applied_at_rx, self._applied_recv
            scene_ok = bool(self.scene_ok)
        age = age_since_receive(age_at_rx, t_msg, now)
        applied_age = age_since_receive(applied_age_at_rx, applied_recv, now)
        rx_age = (now - t_msg) if t_msg > 0 else float("inf")
        ok = bool(age <= fresh_s and applied_age <= fresh_s and scene_ok)
        return {"ok": ok, "age_s": round(age, 3) if math.isfinite(age) else -1.0,
                "applied_capture_age_s": round(applied_age, 3) if math.isfinite(applied_age) else -1.0,
                "receive_age_s": round(rx_age, 3) if math.isfinite(rx_age) else -1.0,
                "fresh_s": fresh_s, "scene_ok": scene_ok,
                "n_obj": n_obj, "n_moving": n_mov, "n_occluded": n_occ}

    def _publish_status(self):
        self._t_status = time.monotonic()
        st = self.status(self._t_status)
        st["status_stamp"] = self.get_clock().now().nanoseconds * 1e-9
        self.pub_status.publish(String(data=json.dumps(st, ensure_ascii=False)))

    def _sync_once(self, now):
        with self.lock:
            t_msg = self.t_msg
            if t_msg == 0.0:
                return
            capture_at_rx = self._capture_at_rx
            if age_since_receive(capture_at_rx, t_msg, now) > self.fresh_s:
                self.has_moving = False
                self.get_logger().warn(
                    "luồng /obstacles/json không còn tươi (giữ nguyên vật cản hiện tại)",
                    throttle_duration_sec=5.0,
                )
                return
            for oid in [k for k, v in self.seen.items() if (t_msg - v[4]) > self.missing_s]:
                del self.seen[oid]
            snap = dict(self.seen)
            tol_pos, dyn_tol_pos = self.tol_pos, self.dyn_tol_pos
            tol_size, tol_deg, round_ratio = self.tol_size, self.tol_deg, self.round_ratio

        ops, log = [], []
        next_sent = dict(self.sent)
        for oid, (sz, pos, yaw, mov, _) in snap.items():
            cur = (sz, pos, yaw)
            tp = dyn_tol_pos if mov else tol_pos
            prev_rec = next_sent.get(oid)
            stopped_now = prev_rec is not None and prev_rec[3] and not mov
            started_now = prev_rec is not None and not prev_rec[3] and mov
            if prev_rec is None or stopped_now or started_now or not box_equivalent(
                cur, prev_rec[:3], tp, tol_size, tol_deg, round_ratio
            ):
                ops.append(make_object(oid, "box", sz, pos, yaw))
                tag = "động" if mov else ("thêm" if prev_rec is None else ("dừng" if stopped_now else "cập nhật"))
                log.append(
                    f"{tag} {oid}: cỡ {sz[0]:.0f}x{sz[1]:.0f}x{sz[2]:.0f} mm "
                    f"tâm ({pos[0]:.0f}, {pos[1]:.0f}, {pos[2]:.0f}) mm yaw {yaw:+.0f}°"
                )
                next_sent[oid] = (sz, pos, yaw, mov)

        for oid in [k for k in next_sent if k not in snap]:
            ops.append(_remove_op(oid))
            log.append(f"xóa {oid}")
            del next_sent[oid]

        if not ops:
            with self.lock:
                self.scene_ok = self.apply_cli.service_is_ready() or self.scene_ok
                if self.scene_ok:
                    self._applied_at_rx, self._applied_recv = capture_at_rx, t_msg
            return
        try:
            ok = self._apply_ops(ops)
            if ok is None:
                self.scene_ok = False
                self.get_logger().info("đang chờ move_group (apply_planning_scene)...", throttle_duration_sec=5.0)
                return
            self.sent = next_sent
            with self.lock:
                self.scene_ok = True
                self._applied_at_rx, self._applied_recv = capture_at_rx, t_msg
            for s in log:
                self.get_logger().info(s)
        except Exception as e:  # noqa: BLE001
            self.scene_ok = False
            self.get_logger().warn(f"chưa cập nhật được Planning Scene: {e}", throttle_duration_sec=5.0)
            self.sent.clear()

    def _recheck_once(self):
        """Khôi phục vật bị xóa nhầm (scene clear/load) và dọn vật cản cam_obs_* mồ côi từ phiên cũ."""
        try:
            res = self._get_scene_ids()
        except Exception:  # noqa: BLE001
            return
        if res is None:
            return
        world_ids, attached_ids = res
        have = world_ids | attached_ids
        need_resync = False
        for oid in [k for k in list(self.sent) if k not in have]:
            del self.sent[oid]
            need_resync = True
        if need_resync:
            with self.lock:
                self.dirty = True
            self.wake.set()

        with self.lock:
            active = set(self.seen.keys())
            have_stream = age_since_receive(self._capture_at_rx, self.t_msg, time.monotonic()) <= self.fresh_s
            prefix = self.prefix
        if not have_stream:
            return
        orphans = [oid for oid in world_ids if oid.startswith(prefix) and oid not in self.sent and oid not in active]
        if orphans:
            try:
                if self._apply_ops([_remove_op(oid) for oid in orphans]):
                    self.get_logger().info(f"đã dọn vật cản mồ côi: {', '.join(sorted(orphans))}")
            except Exception:  # noqa: BLE001
                pass

    def stop_and_cleanup(self):
        self.stop_ev.set()
        self.wake.set()
        if self.worker is not None:
            self.worker.join(timeout=2.5)
        if not self.clear_on_exit or not self.sent:
            return
        ops = [_remove_op(oid) for oid in list(self.sent)]
        self.sent.clear()
        try:
            if self._apply_ops(ops):
                self.get_logger().info(f"đã dọn {len(ops)} vật cản camera khi thoát")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"không dọn được vật cản khi thoát: {e}")


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop_ev = threading.Event()
    signal.signal(signal.SIGINT, lambda _s, _f: stop_ev.set())
    signal.signal(signal.SIGTERM, lambda _s, _f: stop_ev.set())

    node = VisionSceneSync()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    node.start()
    try:
        while not stop_ev.wait(0.1):
            if not rclpy.ok():
                break
    finally:
        node.stop_and_cleanup()
        ex.shutdown()
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()