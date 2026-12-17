"""Giai đoạn 3 — vật cản ĐỘNG cho vòng điều khiển trực tuyến (không phụ thuộc ROS).

Nguồn: /obstacles/json của robot7dof_vision/obstacle_detector (camera thật) hoặc dyn_obstacle_sim (mô phỏng), cùng
một định dạng: {"stamp", "world_frame", "obstacles": [{"id", "center_world_mm", "size_mm", "yaw_world_deg",
"vel_world_mps", "vel_std_mps", "is_moving", "motion", "touches_edge", ...}]}.

Mỗi vật cản là một hộp định hướng chuyển động thẳng đều trong khoảng dự đoán ngắn:
    c(t) = c(t_đo) + v (t − t_đo),   |t − t_đo| ≤ horizon
Khoảng cách robot – vật cản tính tại thời điểm robot THẬT SỰ ở tư thế đang lệnh (t + τ_chấp hành), nên phần trễ
cảm biến + trễ chấp hành được bù bằng dự đoán; phần bất định còn lại (σ_v · tuổi dữ liệu) cộng vào bán kính hộp.

Mỗi cặp (thân robot, vật cản) cho một DynProximity = kin.Proximity + vận tốc điểm gần nhất của vật cản v_O (hệ base),
dùng trong ràng buộc CBF phụ thuộc thời gian của online_cbf:
    nᵀ J_p q̇ ≥ −α (d − d_s) + nᵀ v_O
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.safety import box_distance

try:
    import coal
except ImportError:            # pragma: no cover
    coal = None


@dataclass
class DynProximity(kin.Proximity):
    v_o: np.ndarray | None = None       # m/s, hệ base: vận tốc vật cản
    v_std: float = 0.0
    motion: str = "static"
    oid: str = ""
    moving: bool = False


@dataclass
class DynObstacle:
    oid: str
    center: np.ndarray        # m, hệ world, tại thời điểm stamp
    size: np.ndarray          # m (dài, rộng, cao) — chưa nới
    yaw: float                # rad quanh z world
    vel: np.ndarray           # m/s hệ world
    vel_std: float
    stamp: float              # s (đồng hồ của nguồn tin, đã quy về đồng hồ máy nhận)
    moving: bool
    motion: str

    def R(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    def center_at(self, t, horizon=0.5):
        dt = min(max(t - self.stamp, 0.0), horizon)
        return self.center + (self.vel * dt if self.moving else 0.0)

    def pad_at(self, t, z_d=0.0, k_std=2.0, horizon=0.5):
        """Nới mỗi phía (m): bất định cảm biến + bất định vận tốc tích luỹ theo tuổi dữ liệu."""
        dt = min(max(t - self.stamp, 0.0), horizon)
        return z_d + (k_std * self.vel_std * dt if self.moving else 0.0)


def parse_obstacles_json(data: dict, t_recv: float, clock_offset: float = 0.0, only_moving=False,
                         min_speed=0.03):
    """dict /obstacles/json -> [DynObstacle]. stamp của tin cộng clock_offset để quy về đồng hồ máy nhận
    (camera thật: stamp ROS; mô phỏng: cùng đồng hồ). Thiếu stamp: dùng t_recv."""
    st = data.get("stamp")
    try:
        stamp = float(st) + clock_offset if st else t_recv
    except (TypeError, ValueError):
        stamp = t_recv
    if not math.isfinite(stamp) or stamp > t_recv + 0.05:      # stamp ở tương lai (đồng hồ lệch): tin đo lúc nhận
        stamp = t_recv
    out = []
    for o in data.get("obstacles", []) or []:
        try:
            c = np.array(o["center_world_mm"][:3], float) / 1000.0
            sz = np.array(o["size_mm"][:3], float) / 1000.0
        except (KeyError, TypeError, ValueError):
            continue
        if not (np.all(np.isfinite(c)) and np.all(np.isfinite(sz)) and np.all(sz > 0)):
            continue
        v = np.array((o.get("vel_world_mps") or [0.0, 0.0, 0.0])[:3], float)
        if not np.all(np.isfinite(v)):
            v = np.zeros(3)
        moving = bool(o.get("is_moving", False)) and float(np.linalg.norm(v)) >= min_speed
        if only_moving and not moving:
            continue
        motion = str(o.get("motion", "moving" if moving else "static"))
        if not moving and motion == "moving":
            motion = "static"
        out.append(DynObstacle(str(o.get("id", len(out))), c, sz, math.radians(float(o.get("yaw_world_deg", 0.0))),
                               v if moving else np.zeros(3), float(o.get("vel_std_mps", 0.0) or 0.0), stamp,
                               moving, motion))
    return out


class ObstacleStore:
    """Bộ nhớ vật cản động an toàn luồng. Fail-safe: mất luồng thì GIỮ vật cản cũ (chỉ báo stale), không xoá."""

    def __init__(self, stale_s=0.5):
        self._lock = threading.Lock()
        self._obs: list[DynObstacle] = []
        self.t_recv = 0.0
        self.stale_s = stale_s
        self.n_msgs = 0

    def update(self, obs, t_recv):
        with self._lock:
            self._obs = list(obs)
            self.t_recv = t_recv
            self.n_msgs += 1

    def snapshot(self):
        with self._lock:
            return list(self._obs), self.t_recv

    def stale(self, t_now):
        return self.t_recv <= 0.0 or (t_now - self.t_recv) > self.stale_s


# ------------------------------------------------------------------ khoảng cách robot – vật cản động
def dyn_proximities(sg, q, obstacles, t_eval, T_base_world, max_distance=0.15, z_d=0.0, k_std=2.0,
                    horizon=0.5, exclude=()):
    """Cặp (thân robot đang chuyển động, vật cản động) gần hơn max_distance ở tư thế q, vật cản dự đoán tới t_eval.
    sg: geom.SceneGeom (mesh lồi của robot + vật đang cầm). T_base_world: 4×4 world -> base_link.
    Trả về [DynProximity] trong hệ base_link (cùng quy ước kin.Proximity: n từ vật cản sang thân)."""
    if not obstacles:
        return []
    Rb, tb = T_base_world[:3, :3], T_base_world[:3, 3]
    if sg._core_ready():                                      # lõi C++ (robot7dof_geom_cpp)
        st = sg._static_st()
        idx = np.array([i for i in range(st.n_moving) if st.k[i] > 0], np.int64)
        L = sg._L(q)
        out = []
        for ob in obstacles:
            if ob.oid in exclude:
                continue
            half = ob.size / 2.0 + ob.pad_at(t_eval, z_d, k_std, horizon)
            Tb = np.eye(4)
            Tb[:3, :3], Tb[:3, 3] = ob.R(), ob.center_at(t_eval, horizon)
            v_b = Rb @ ob.vel
            ii, d, P, PO, N = sg.core.box_distances(L, idx, np.asarray(half, float), Tb, float(max_distance))
            for i, dd, p, po, n in zip(ii, d, P, PO, N):
                out.append(DynProximity(float(dd), int(st.k[i]), Rb @ p + tb, Rb @ n, -1, Rb @ po + tb,
                                        st.bodies[i].name, f"dyn_{ob.oid}", v_o=v_b, v_std=ob.vel_std,
                                        motion=ob.motion, oid=ob.oid, moving=ob.moving))
        return out
    st = sg.place(q)
    out = []
    req = coal.DistanceRequest()
    req.enable_signed_distance = True
    for ob in obstacles:
        if ob.oid in exclude:
            continue
        pad = ob.pad_at(t_eval, z_d, k_std, horizon)
        c = ob.center_at(t_eval, horizon)
        R = ob.R()
        half = ob.size / 2.0 + pad
        r_ob = float(np.linalg.norm(half))
        box = coal.Box(*(2.0 * half))
        tf_o = coal.Transform3s(R, c)
        v_b = Rb @ ob.vel
        for i in range(st.n_moving):
            b = st.bodies[i]
            if st.k[i] <= 0:                                  # đế / khâu 0 không chuyển động: không điều khiển được
                continue
            if np.linalg.norm(st.C[i] - c) - b.r - r_ob >= max_distance:
                continue
            rs = coal.DistanceResult()
            d = coal.distance(b.shape, sg._tf(st, i), box, tf_o, req, rs)
            if d >= max_distance:
                continue
            p, po = np.array(rs.getNearestPoint1()), np.array(rs.getNearestPoint2())
            v = p - po
            nv = np.linalg.norm(v)
            if d > 1e-5 and nv > 1e-9:
                n = v / nv
            else:
                n = -np.array(rs.normal, float)
                n = n / (np.linalg.norm(n) or 1.0)
            out.append(DynProximity(float(d), int(st.k[i]), Rb @ p + tb, Rb @ n, -1, Rb @ po + tb, b.name,
                                    f"dyn_{ob.oid}", v_o=v_b, v_std=ob.vel_std, motion=ob.motion, oid=ob.oid,
                                    moving=ob.moving))
    return out


def sphere_proximities(F, obstacles, t_eval, T_base_world, spheres=None, max_distance=0.3, z_d=0.0, k_std=2.0,
                       horizon=0.5):
    """Như dyn_proximities nhưng robot là chuỗi mặt cầu (safety.robot_spheres), không cần coal — dùng ở tầng giám sát
    độc lập. Một mục cho mỗi vật cản (cặp gần nhất). Trả về [DynProximity] (k = khâu ước lượng, p = tâm cầu)."""
    from robot7dof_bridge.safety import robot_spheres
    C, r, ks = spheres if spheres is not None else robot_spheres(F)
    Rb, tb = T_base_world[:3, :3], T_base_world[:3, 3]
    out = []
    for ob in obstacles:
        c = Rb @ ob.center_at(t_eval, horizon) + tb
        R = Rb @ ob.R()
        half = ob.size / 2.0 + ob.pad_at(t_eval, z_d, k_std, horizon)
        d, n = box_distance(C, c, half, R)
        d = d - r
        i = int(np.argmin(d))
        if d[i] >= max_distance:
            continue
        out.append(DynProximity(float(d[i]), int(ks[i]), C[i] - r[i] * n[i], n[i], -1, None, f"sphere{i}", f"dyn_{ob.oid}",
                                v_o=Rb @ ob.vel, v_std=ob.vel_std, motion=ob.motion, oid=ob.oid, moving=ob.moving))
    return out
