"""Giai đoạn 3 — tầng giám sát an toàn ĐỘC LẬP đặt trong bridge, giữa bộ điều khiển trực tuyến và MCU.

Mỗi điểm đặt q_cmd đến từ bộ điều khiển (100 Hz) đi qua ServoGuard trước khi vào bộ đệm MCU:
  1. Khoảng cách tới vật cản ĐỘNG tính bằng mô hình cầu của robot (safety.robot_spheres) và hộp vật cản dự đoán tới
     thời điểm hiện tại — KHÔNG dùng chung mô hình mesh / coal / Planning Scene với bộ điều khiển.
  2. Máy trạng thái SSM (safety.SSMMonitor, ISO 10218-2:2025): full / reduced / stop.
  3. Lọc điểm đặt:
       reduced: tốc độ tiến về vật cản của mọi mặt cầu ≤ v_allow — bước lệnh bị co lại theo tỉ lệ;
       stop   : vật cản theo hồ sơ NGƯỜI (đi vào từ mép ảnh, K = 2 m/s) ⇒ dừng loại 2 (giảm tốc a_brake rồi giữ yên);
                vật cản thường ⇒ chỉ cấm tiến lại (cho lùi ra xa, bộ điều khiển đang né).
  4. Mất luồng vật cản (stale) khi đang có vật cản động ⇒ giới hạn tốc độ v_reduced (không còn thấy vật cản mới).
Bộ điều khiển đọc lại q_sent, qd_sent (/robot/servo_state) và đồng bộ khi bị ghi đè.

Điểm đang bay. Bộ điều khiển chỉ biết điểm k bị sửa sau một vòng đi về; các điểm tính trong lúc đó nằm trên đường cũ. Mỗi điểm mang theo ack = số thứ tự
trạng thái mới nhất bộ điều khiển đã bù, nên ở đây biết điểm nào còn thiếu những độ lệch nào và cộng vào. Trước lượt 3 (31/12/2026) các điểm đó được cho qua
nguyên vẹn: tay nhảy tới đường cũ rồi nhảy về đường mới ở mức trần 1.4 x vmax (55 °/s), hãm tiếp từ vận tốc giả đó và đu qua lại; đường tin trễ 25-40 ms thì có
lượt gripper đập vào khâu 1 sâu 21 mm.
"""
from __future__ import annotations

import math

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.dyn_obstacles import ObstacleStore
from robot7dof_bridge.safety import FULL, REDUCED, STOP, SSMConfig, SSMMonitor, approach_speed, box_distance, \
    robot_spheres


RELEASE_ACC = 1.25           # x a_brake: thôi hãm thì vận tốc đổi không gấp hơn mức này. Luồng bình thường <= 1.0 nên không bị đụng tới
LOST_DEG = 10.0              # °, J1..J6: điểm đặt xa chỗ robot đang ở hơn mức này thì hãm, không đuổi theo (lệch bình thường lúc bị hãm <= 3°)


class ServoGuard:
    def __init__(self, cfg: SSMConfig | None = None, store: ObstacleStore | None = None, T_base_world=None,
                 dt: float = 0.01, a_brake: float = 2.0944, range_m: float = 0.6, enable: bool = True):
        self.cfg = cfg or SSMConfig()
        self.mon = SSMMonitor(self.cfg)
        self.store = store or ObstacleStore()
        self.T = np.eye(4) if T_base_world is None else np.asarray(T_base_world, float)
        self.dt, self.a_brake, self.range_m, self.enable = dt, a_brake, range_m, enable
        self.T_r0 = self.cfg.T_r                              # cấu hình là mức sàn; luồng camera chậm hơn thì lấy số đo
        self.q = None
        self.qd = np.zeros(kin.N)
        self.n_scaled = self.n_braked = self.n_clamped = 0
        from robot7dof_bridge.trajectory import DEFAULT_VMAX
        self.max_step = np.radians(DEFAULT_VMAX) * dt * 1.4
        self.d_min = math.inf
        self.last = {}
        self._shift, self._in = {}, None                      # {số thứ tự điểm: độ lệch đã sửa, bộ điều khiển chưa bù}; (số thứ tự, điểm vào đã bù) đang xét

    def set_dt(self, dt):
        from robot7dof_bridge.trajectory import DEFAULT_VMAX
        self.dt = float(dt)
        self.max_step = np.radians(DEFAULT_VMAX) * self.dt * 1.4

    def reset(self, q, qd=None):
        self.q = np.asarray(q, float).copy()
        self.qd = np.zeros(kin.N) if qd is None else np.asarray(qd, float).copy()
        self._shift, self._in = {}, None

    def _take(self, q_cmd, seq, ack):
        """Điểm vào, cộng các độ lệch mà bộ điều khiển chưa biết lúc tính nó. Bên gửi không báo ack: để nguyên."""
        if seq is None or ack is None:
            self._shift, self._in = {}, None
            return q_cmd
        self._shift = {j: d for j, d in self._shift.items() if j > ack}
        q = q_cmd + sum(self._shift.values(), np.zeros(kin.N))
        self._in = (seq, q)
        return q

    def _set(self, q_out):
        """Ghi điểm vừa gửi; nhớ độ lệch so với điểm vào."""
        self.qd, self.q = (q_out - self.q) / self.dt, q_out.copy()
        if self._in is not None:
            seq, q = self._in
            if np.all(np.isfinite(q)) and np.max(np.abs(q_out - q)) > 1e-6:
                self._shift[seq] = q_out - q
        return q_out

    def _items(self, q, t):
        """[(d, v_h, C, human, n_all (m×3), d_all (m))] cho từng vật cản động trong tầm."""
        obs, _ = self.store.snapshot()
        if not self.enable:                                   # tắt SSM: chỉ còn giới hạn bước nhảy
            obs = []
        F = kin.fk_frames(q)
        C, r, ks = robot_spheres(F)
        Rb, tb = self.T[:3, :3], self.T[:3, 3]
        out = []
        for ob in obs:
            if not ob.moving and ob.motion not in ("entering", "human"):
                continue
            c = Rb @ ob.center_at(t) + tb
            half = ob.size / 2.0 + ob.pad_at(t)
            d, n = box_distance(C, c, half, Rb @ ob.R())
            d = d - r
            prof = self.cfg.profile_for(ob.motion)
            if prof.name != "human":
                # vật thường: bỏ trụ khâu 1 quanh trục J1 (chỉ xoay tại chỗ, không tiến về vật cản được) — tránh dừng
                # oan khi vật cản đi sát chân đế; với người vẫn tính (nguy cơ kẹp ở chân đế)
                d = np.where(ks >= 2, d, np.inf)
            i = int(np.argmin(d))
            if d[i] > self.range_m:
                continue
            v_h = approach_speed(n[i], Rb @ ob.vel, ob.vel_std, prof)
            out.append((float(d[i]), v_h, prof.C, prof.name == "human", n, d))
        return out, C

    def _brake(self):
        qd = self.qd
        step = self.a_brake * self.dt
        qd_new = np.sign(qd) * np.maximum(np.abs(qd) - step, 0.0)
        return self.q + qd_new * self.dt

    def hold(self):
        """Một nhịp hãm dần về đứng yên, bỏ qua điểm đặt. Trả về q gửi xuống MCU."""
        return self._set(np.clip(self._brake(), kin.Q_MIN, kin.Q_MAX))

    def _lost(self, q_cmd):
        """Điểm đặt không thể là của một luồng 100 Hz đang bám robot: lý do, hoặc "". Luồng đúng chỉ lệch vài độ (điểm đang bay lúc bị hãm). Trước
        31/12/2026 robot đuổi theo mọi điểm, bị chặn ở 1.4 x vmax: bộ điều khiển trôi 150° thì tay chạy 56 °/s theo nó."""
        if not np.all(np.isfinite(q_cmd)):
            return "điểm đặt có số không hợp lệ"
        far = math.degrees(float(np.max(np.abs(q_cmd - self.q)[:6])))
        return f"điểm đặt cách chỗ robot đang ở {far:.0f}°" if far > LOST_DEG else ""

    def filter(self, q_cmd, t, seq=None, ack=None):
        """Trả về (q gửi xuống MCU, info). seq, ack: số thứ tự của điểm này và của trạng thái mới nhất mà bên gửi đã bù (đầu tệp)."""
        self._in = None
        q_cmd = np.asarray(q_cmd, float)
        if self.q is None:
            self.reset(q_cmd)
            self.last = {"mode": FULL, "scale": 1.0, "v_allow": None, "d_min": None, "override": False}
            return q_cmd, self.last
        q_cmd = self._take(q_cmd, seq, ack)
        lost = self._lost(q_cmd)
        if lost:
            self.last = {"mode": STOP, "scale": 0.0, "v_allow": None, "d_min": None, "override": True, "lost": lost}
            return self.hold(), self.last
        self.cfg.T_r = max(self.T_r0, self.store.reaction_s() or 0.0)
        items, C0 = self._items(self.q, t)
        stale = self.enable and self.store.stale(t) and any(o.moving for o in self.store.snapshot()[0])
        mode, scale, v_allow = self.mon.step([(d, vh, c) for d, vh, c, _, _, _ in items], t)
        if stale:
            v_allow = min(v_allow, self.cfg.v_reduced)
            if mode == FULL:
                mode = REDUCED
        self.d_min = min([self.d_min] + [it[0] for it in items])
        C1, _, _ = robot_spheres(kin.fk_frames(q_cmd))
        dC = (C1 - C0) / self.dt                                    # vận tốc từng mặt cầu (m/s)
        v_dir = 0.0                                                 # tốc độ tiến lại của phần robot GẦN vật cản nhất
        for d, _, _, _, n, d_all in items:
            near = d_all < d + 0.02
            if np.any(near):
                v_dir = max(v_dir, float(np.max(-np.sum(n[near] * dC[near], axis=1))))
        # khoảng cách nhỏ nhất SAU lệnh này (mô hình cầu): lệnh làm robot tách xa vật cản thì luôn cho qua
        d_new = min([it[0] for it in self._items(q_cmd, t)[0]], default=math.inf)
        d_old = min([it[0] for it in items], default=math.inf)
        retreat = d_new >= d_old - 5e-4
        override = False
        q_out = q_cmd
        if mode == STOP:
            human = any(h for _, _, _, h, _, _ in items)
            if human or not retreat:                                # người: dừng loại 2; vật: chỉ cấm tiến lại
                q_out = self._brake()
                override = True
                self.n_braked += 1
        elif mode == REDUCED and not retreat and v_dir > v_allow > 0.0:
            s = v_allow / v_dir
            q_out = self.q + s * (q_cmd - self.q)
            override = True
            self.n_scaled += 1
        elif mode == REDUCED and v_allow <= 0.0 and not retreat:
            q_out = self._brake()
            override = True
            self.n_braked += 1
        if self._in is not None:                                # vận tốc đổi dần sau khi thôi hãm; chính tầng này bắt chậm lại thì không hạn chế
            dv, z = RELEASE_ACC * self.a_brake * self.dt, 0.0 if override else self.qd
            q_out = self.q + np.clip((q_out - self.q) / self.dt, np.minimum(self.qd, z) - dv, np.maximum(self.qd, z) + dv) * self.dt
        q_out = np.clip(q_out, kin.Q_MIN, kin.Q_MAX)
        # không bao giờ gửi bước nhảy quá giới hạn kiểm tra của MCU (1.5 × vmax × dt): co lại, robot chậm đi một nhịp
        step = np.clip(q_out - self.q, -self.max_step, self.max_step)
        if np.any(step != q_out - self.q):
            self.n_clamped += 1
            q_out = self.q + step
        self._set(q_out)
        self.last = {"mode": mode, "scale": scale, "v_allow": v_allow, "v_dir": v_dir, "stale": bool(stale),
                     "human": any(h for _, _, _, h, _, _ in items),
                     "d_min": min([it[0] for it in items]) if items else None, "override": override,
                     "n_items": len(items)}
        return q_out, self.last
