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


def parse_obstacles_json(data: dict, t_recv: float, clock_offset: float = 0.0, min_speed=0.03, bad: list | None = None):
    """dict /obstacles/json -> [DynObstacle]. stamp của tin cộng clock_offset để quy về đồng hồ máy nhận
    (camera thật: stamp ROS; mô phỏng: cùng đồng hồ). Thiếu stamp: dùng t_recv.
    Phần tử hỏng (NaN, thiếu tâm / cỡ, sai kiểu) không có trong kết quả; bad: nơi ghi lại lý do, để ObstacleStore.feed không coi chỗ đó là trống."""
    bad = [] if bad is None else bad
    if not isinstance(data, dict) or not isinstance(data.get("obstacles"), list):       # thiếu khoá hoặc null KHÔNG phải là bàn trống ([])
        bad.append("tin không có danh sách vật cản")
        return []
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
            v = np.array((o.get("vel_world_mps") or [0.0, 0.0, 0.0])[:3], float)
            yaw, v_std = float(o.get("yaw_world_deg") or 0.0), float(o.get("vel_std_mps") or 0.0)
            ok = c.shape == sz.shape == v.shape == (3,) and np.all(np.isfinite([*c, *sz, *v, yaw, v_std])) and np.all(sz >= 0)
        except (AttributeError, KeyError, IndexError, TypeError, ValueError):
            ok = False
        if not ok:
            bad.append(f"vật '{o.get('id', '?') if isinstance(o, dict) else o}' có số không hợp lệ")
            continue
        sz = np.maximum(sz, 1e-3)                          # cạnh làm tròn về 0: vật rất mỏng, vẫn là vật
        moving = bool(o.get("is_moving", False)) and float(np.linalg.norm(v)) >= min_speed
        motion = str(o.get("motion", "moving" if moving else "static"))
        if not moving and motion == "moving":
            motion = "static"
        out.append(DynObstacle(str(o.get("id", len(out))), c, sz, math.radians(yaw), v if moving else np.zeros(3), max(v_std, 0.0), stamp,
                               moving, motion))
    return out


NEW_S = 0.6          # s: vật mới thấy chưa lâu hơn mức này thì vận tốc chưa đáng tin (camera cần 2-3 khung), chưa kết luận được là đứng yên
LINGER_S = 1.0       # s: vật vừa đứng lại vẫn được coi là vật cản động (vận tốc 0) thêm ngần này
T_ACT_S = 0.10       # s: từ lúc tính xong điểm đặt tới lúc khớp chuyển động: 8 điểm chờ trong MCU x 10 ms + trễ driver đo được 10-20 ms
REACT_MAX_S = 0.6    # s: trần của thời gian phản ứng ước lượng


class ObstacleStore:
    """Bộ nhớ vật cản an toàn luồng. Fail-safe: mất luồng thì GIỮ vật cản cũ (chỉ báo stale), không xoá.

    dynamic_only (bộ điều khiển trực tuyến): chỉ giữ vật đang chuyển động và vật VỪA đứng lại trong LINGER_S. Lý do của phần sau: khối cam_obs_*
    trong Planning Scene còn nới theo vận tốc cũ thêm vài trăm ms; bỏ bản chính xác ngay lúc vật dừng thì khối nới đó thành vật cản tĩnh, bộ điều
    khiển thấy mình ở sâu trong vật 40 mm trong khi thật ra cách 38 mm (robot ảo, 25/12/2026).
    reaction_s(): thời gian phản ứng ĐO được từ chính luồng tin (chu kỳ + tuổi của tin) cộng T_ACT_S, cho công thức SSM."""

    def __init__(self, stale_s=0.5, dynamic_only=False):
        self._lock = threading.Lock()
        self._obs: list[DynObstacle] = []
        self._t_moving = {}               # oid -> lần cuối thấy vật chuyển động
        self._t_first = {}                # oid -> lần đầu thấy vật (kể cả vật đứng yên)
        self._period = self._age = None   # s, trung bình trượt
        self.t_recv = 0.0
        self.stale_s = stale_s
        self.dynamic_only = dynamic_only
        self.n_msgs = self.n_bad = 0
        self._stamp, self._t_new = None, 0.0        # stamp của tin gần nhất; lúc nhận tin có stamp MỚI gần nhất

    def feed(self, data, t_recv):
        """Nhận một tin /obstacles/json (dict). Trả về lý do khi tin hỏng, "" khi dùng được.
        Tin có vật hỏng: bỏ CẢ tin, giữ các vật đang biết và để đồng hồ "mất luồng" chạy tiếp. Trước 31/12/2026 chỉ bỏ riêng vật đó, tức là coi chỗ
        của nó đã trống, và robot chạy hết tốc độ; yaw = null thì ném ngoại lệ ra khỏi callback."""
        bad: list = []
        obs = parse_obstacles_json(data, t_recv, bad=bad)
        if bad:
            self.n_bad += 1
            return "; ".join(bad)
        self.update(obs, t_recv, data.get("stamp"))
        return ""

    def update(self, obs, t_recv, stamp=None):
        """stamp: lúc chụp ghi trong tin; None = không biết (coi mỗi tin là dữ liệu mới)."""
        obs = list(obs)
        with self._lock:
            if not stamp or stamp != self._stamp:
                self._stamp, self._t_new = stamp, t_recv
            self._t_first = {o.oid: self._t_first.get(o.oid, t_recv) for o in obs}
            if self.dynamic_only:
                self._t_moving.update({o.oid: t_recv for o in obs if o.moving})
                self._t_moving = {k: t for k, t in self._t_moving.items() if t_recv - t <= LINGER_S}
                obs = [o for o in obs if o.oid in self._t_moving]
            if self.t_recv > 0.0 and 0.0 < t_recv - self.t_recv < 1.0:
                self._period = self._mean(self._period, t_recv - self.t_recv)
            if obs:
                self._age = self._mean(self._age, max(0.0, t_recv - max(o.stamp for o in obs)))
            self._obs = obs
            self.t_recv = t_recv
            self.n_msgs += 1

    @staticmethod
    def _mean(old, new, a=0.1):
        return new if old is None else (1.0 - a) * old + a * new

    def reaction_s(self):
        """Vật đổi hướng ngay sau một khung thì khung sau mới thấy: chu kỳ + tuổi của tin + trễ chấp hành. None: chưa có tin."""
        with self._lock:
            if self._period is None:
                return None
            return min(self._period + (self._age or 0.0) + T_ACT_S, REACT_MAX_S)

    def blind_s(self, t_now):
        """Luồng vật cản không có dữ liệu mới đã bao lâu (s). Chưa từng có luồng: 0."""
        return max(0.0, t_now - self._t_new) if self.n_msgs else 0.0

    def blind(self, t_now):
        """Đã từng có luồng vật cản và luồng đó đã mất: không còn thấy vật cản mới. Chưa từng có luồng (chạy không camera): False."""
        return self.t_recv > 0.0 and self.stale(t_now)

    def snapshot(self):
        with self._lock:
            return list(self._obs), self.t_recv

    def just_seen(self, t_now):
        """Có vật mới thấy chưa quá NEW_S: chưa biết nó đứng yên hay đang chạy."""
        with self._lock:
            return any(t_now - t < NEW_S for t in self._t_first.values())

    def stale(self, t_now):
        """Mất luồng: không có tin, hoặc tin vẫn tới mà stamp đứng yên (cùng một khung ảnh được phát lại: camera đã treo)."""
        return self.t_recv <= 0.0 or t_now - self._t_new > self.stale_s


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


def predicted_boxes(obstacles, times, T_base_world):
    """Hộp của từng vật cản động tại các mốc times, hệ base: [(tâm (k, 3), nửa cạnh (k, 3), R)]. Dự đoán xa tới 2.6 s để CHỌN HƯỚNG né (escape.py),
    nên bất định vận tốc chỉ cộng một nửa độ lệch chuẩn: cộng đủ 2 lần thì sau 1 s hướng nào cũng như va chạm."""
    Rb, tb = T_base_world[:3, :3], T_base_world[:3, 3]
    return [(np.array([Rb @ o.center_at(t, 2.7) + tb for t in times]),
             np.array([o.size / 2.0 + o.pad_at(t, 0.0, 0.5, 1.5) for t in times]), Rb @ o.R()) for o in obstacles]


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
