"""Bộ kịch bản vòng kín (loop_sim): vật động, vật đặt thêm lúc đang chạy, camera và MoveIt trục trặc, máy chậm. Không cần ROS đang chạy.

    python3 test/loop_suite.py -n 12                        # tập PHÁT TRIỂN (seed 1): dùng khi sửa thuật toán
    python3 test/loop_suite.py -n 12 --seed 12              # tập ĐÁNH GIÁ, chỉ chạy lúc kết thúc, không dùng để chỉnh. Đã dùng: 2 - 11. Lần sau lấy số mới
    python3 test/loop_suite.py --groups hai_ben -n 30 --csv kq.csv     |  --only dong:7 (một ca, in chi tiết)

Vật động chỉ vào từ bên trái / phải (lệch tối đa 15° so với trục y), 0.10 - 0.30 m/s; đứng lại giữa chừng 2-4 s rồi đi tiếp hoặc rút ra.

Nhóm        | mục đích                                         | đầu vào                                            | mong đợi
dong        | một vật động, vòng kín đủ (chờ, lập lại)          | cắt ngang / đứng giữa / dừng cách khâu 90 mm         | né, tới đích
hai_ben     | hai vật từ hai bên, lệch giờ                     | hai vật ngẫu nhiên                                 | né, tới đích
dong_tinh   | né vật động mà không đâm vật tĩnh                 | thêm 2 vật tĩnh trên bàn                            | né, tới đích
doi_y       | vật đổi tốc độ, dừng rồi lao tiếp, quay lại       | 0.1 -> 0.3 m/s                                     | né, tới đích
mat_khung   | camera hụt khung, đổi số hiệu, trễ dao động       | mất 0.3-0.6 s, trễ 60-150 ms                        | né hoặc đứng yên, rồi tới đích
mang_vat    | đang cầm hộp 28x28x92                            | như dong                                           | né, tới đích
nguoi       | tay người thò vào từ mép ảnh                      | 80x300x120, dừng 2 s, rút                           | dừng, chạy lại, tới đích
may_cham    | máy tính bận                                     | đường truyền 25-40 ms, mỗi bước 8 ms, MoveIt 80 ms    | né, tới đích
treo        | MoveIt treo 4-8 s, lúc đó có hộp đặt lên đường     | quỹ đạo nạp trước (nửa) / đang né trực tuyến (nửa)     | dừng, sau đó tới đích
ban_tinh    | hộp đặt thêm chắn đường lúc đang chạy              | hộp 40-80 mm trên phần đường còn lại                  | dừng, lập lại, tới đích
sat_canh    | hộp đặt sát đường (không chắn hẳn)                 | hộp cách đường đầu công cụ 25-60 mm                   | giữ biên, tới đích
dich_bi_chan| hộp đặt đúng đích                                | hộp trùm lên đích                                  | dừng, báo lỗi, không chạm
ha_thap     | vật tới lúc đang hạ thẳng vào chỗ gắp / nhấc lên    | đoạn thẳng 85 mm, ray 45 mm                         | rút dọc ray, không chạm
lap_luc_qua | vật đang đi ngang đúng lúc lập đường đầu tiên       | vật ở giữa đường lúc t = 0.3 s                       | chờ, rồi tới đích
lao_vao     | vật lao vào khuỷu tay, chỗ khó né nhất             | dừng cách tâm khuỷu 90 mm, 0.2 - 0.3 m/s             | né, tới đích
Từ lượt 3, các tình huống trùng nhau hoặc ở chỗ chuyển trạng thái:
treo_dong   | MoveIt treo ĐÚNG lúc vật động tới                  | treo 4-8 s: lúc chuyển giao / lệch ±0.8 s so với lúc vật tới | vẫn né, sau đó tới đích
dat_dung_luc| hộp đặt lên đường quanh lúc bắt đầu chạy            | -0.45..+0.35 s, MoveIt trả lời 12 hoặc 50 ms           | không chạy qua, tới đích
tinh_dong   | vật đang đứng yên cạnh đường bỗng chuyển động       | lúc bắt đầu còn 0.9-1.6 s mới chạm (nếu tay đứng yên)   | né, tới đích
bo_cham     | vật bò chậm hơn ngưỡng "đang chuyển động" 0.03 m/s   | 0.015-0.05 m/s, tới giữa đường, đứng 3 s, rút ra        | không chạm, tới đích
sai_so      | camera đo lệch vị trí và cỡ                       | lệch 4-10 mm, đo hụt 0-6 mm; vật động / hộp mới đặt     | không chạm, tới đích
mat_cam     | camera chết khi đang chạy, 1.3 s sau có hộp đặt lên  | chết hẳn (nửa) / 1.6-2.8 s rồi sống lại (nửa)          | dừng; chết hẳn: báo lỗi; sống lại: tới đích
mat_cam_dong| camera chết lúc vật động đang tới gần             | chết hẳn (nửa) / 2.5 s; vật dừng ở chỗ thấy lần cuối 4 s  | không chạm; chết hẳn: báo lỗi trong 30 s
gan_gioi_han| xuất phát lúc có khớp cách giới hạn 2-6°            | như dong                                           | né, tới đích
tim_tu_the  | robot đứng yên để tìm tư thế gắp, vật lao vào tay    | 0.1-0.3 m/s, dừng cách tâm khâu 30 mm, lúc hiện ra còn 0.8-2 s | né tại chỗ, không chạm
dung_lenh   | bấm STOP lúc đang chạy / đang né / đang chờ          | như dong, STOP ở 0.5-6 s                             | robot đứng hẳn, không tự chạy lại

ĐẠT khi: không chạm vật động, vật tĩnh hay tự chạm; không ngoại lệ; MCU không từ chối điểm nào; hết chương trình thì robot đứng yên (< 0.5 °/s); và
  "tới đích": lệch đích <= 1° trong 60 s. Nhóm dich_bi_chan: phải báo lỗi. ha_thap: chỉ đòi an toàn (vật còn đó thì không được tới đích).
Chạm được ghi riêng: "tự đâm" khi robot đang tiến về vật > 1 cm/s lúc chạm, còn lại là "bị đâm" (robot đứng yên hoặc đang lùi)."""
import argparse
import contextlib
import csv
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import avoid_suite as av                                                 # noqa: E402
import loop_sim as L                                                     # noqa: E402
from moveit_msgs.msg import MoveItErrorCodes                             # noqa: E402

from robot7dof_bridge import kin                                         # noqa: E402
from robot7dof_bridge.dyn_obstacles import DynObstacle, dyn_proximities  # noqa: E402
from robot7dof_bridge.path_timing import run_law                         # noqa: E402

GROUPS = ("dong", "hai_ben", "dong_tinh", "doi_y", "mat_khung", "mang_vat", "nguoi", "may_cham", "treo", "ban_tinh", "sat_canh", "dich_bi_chan",
          "ha_thap", "lap_luc_qua", "lao_vao",
          "treo_dong", "dat_dung_luc", "tinh_dong", "bo_cham", "sai_so", "mat_cam", "gan_gioi_han", "dung_lenh", "tim_tu_the", "mat_cam_dong")      # thêm ở lượt 3 (31/12/2026)
START = 0.75                                                             # s: lúc robot thường bắt đầu chạy (chờ 0.3 + lập đường)
BASE = np.array([0.07, 0.25])


class NoPlace(Exception):
    pass


class Maker(av.Maker):
    speeds = (0.1, 0.2, 0.3)
    ttc = (0.9, 1.6)                                                     # s, nhóm tinh_dong: thời gian tới lúc chạm khi vật bắt đầu chuyển động

    def pair(self, held, tight=False):
        """(q0, q1) gắp -> thả cách nhau >= 200 mm, bàn trống."""
        zmin = 180 if held else 140
        while True:
            a, b = self.spot((220, 460), (zmin, 270)), self.spot((220, 460), (zmin, 270))
            if math.hypot(a[0] - b[0], a[1] - b[1]) < 200:
                continue
            self.load([], held)
            q0 = self.ik(*a, **(dict(margin=2.0) if tight else {}))
            if q0 is None or (tight and np.min(kin.joint_margins_deg(q0)) > 6.0):
                continue
            q1 = self.ik(*b)
            if q0 is not None and q1 is not None and np.max(np.abs(q0 - q1)) < math.radians(130):
                return q0, q1

    def at(self, q, k=8):
        """Gốc khung k ở tư thế q, m, hệ world."""
        return (self.W @ kin.fk_frames(q)[k])[:3, 3]

    def near_movers(self, q, movers, t):
        ob = [DynObstacle(m.oid, m.center(t), m.size, 0.0, np.zeros(3), 0.0, 0.0, False, "static") for m in movers]
        return min((x.d for x in dyn_proximities(self.sg, q, ob, 0.0, self.T_bw, max_distance=0.5)), default=0.5)

    def mover(self, oid, q0, q1, ts, kind=None, t_hit=None, v=None, at=(4, 6, 8)):
        """Một vật đi vào từ bên trái / phải, nhắm chỗ một khâu (at) sẽ có mặt lúc t_hit. Không có chỗ nào hợp lệ: NoPlace, chọn cặp q0, q1 khác."""
        R = self.rng
        for _ in range(500):
            kd = kind or str(R.choice(["cross", "stop", "charge"]))
            vv = float(R.choice([0.1, 0.2, 0.3])) if v is None else v
            th = R.uniform(0.25, 0.85) * ts if t_hit is None else t_hit
            p = self.at(q0 + min(max(th / ts, 0.0), 1.0) * (q1 - q0), int(R.choice(at)))
            a = R.choice([-1.0, 1.0]) * math.pi / 2 + R.uniform(-1, 1) * math.radians(15)
            u = np.array([math.cos(a), math.sin(a)])
            D = max(R.uniform(0.38, 0.5), vv * (th + START))
            s = np.linspace(-D, D if kd != "charge" else -0.09, 60)[:, None]
            if np.min(np.linalg.norm(p[:2] + s * u - BASE, axis=1)) < 0.20 or np.min(np.linalg.norm(p[:2] + s * u - [0.59, 0.25], axis=1)) < 0.08:
                continue
            size, t = (R.uniform(0.05, 0.08), R.uniform(0.05, 0.08), min(p[2] + 0.05, 0.45)), START + th
            way = [(t - D / vv, *(p[:2] - D * u))]
            if kd == "cross":
                way.append((t + D / vv, *(p[:2] + D * u)))
            else:
                back, hold = 0.09 if kd == "charge" else 0.0, R.uniform(2.0, 4.0)
                way += [(t - back / vv, *(p[:2] - back * u)), (t - back / vv + hold, *(p[:2] - back * u)), (t + hold + D / vv, *(p[:2] - D * u))]
            m = L.Mover(oid, size, way)
            m.kind, m.v = kd, vv
            if self.near_movers(q0, [m], 0.0) > 0.15:
                return m
        raise NoPlace

    wait_ttc = (0.8, 2.0)                                                # s, nhóm tim_tu_the: thời gian tới lúc chạm (tay đứng yên) khi vật hiện ra

    def charger(self, q, v=None):
        """Vật từ bên trái / phải lao vào một khâu của tay đang đứng ở q, dừng cách tâm khâu 30 mm. None: chỗ này không hợp lệ, thử lại."""
        R = self.rng
        p, v = self.at(q, int(R.choice((4, 6, 8)))), float(R.choice([0.1, 0.2, 0.3])) if v is None else v
        a = R.choice([-1.0, 1.0]) * math.pi / 2 + R.uniform(-1, 1) * math.radians(15)
        u, D = np.array([math.cos(a), math.sin(a)]), R.uniform(0.15, 0.7)
        if np.min(np.linalg.norm(p[:2] - np.linspace(0.03, D, 40)[:, None] * u - BASE, axis=1)) < 0.20:
            return None
        t0, th = 0.8, (D - 0.03) / v
        m = L.Mover("a", (R.uniform(0.05, 0.08), R.uniform(0.05, 0.08), min(p[2] + 0.05, 0.45)),
                    [(t0, *(p[:2] - D * u)), (t0 + th, *(p[:2] - 0.03 * u)), (t0 + th + 2.0, *(p[:2] - 0.03 * u)), (t0 + th + 4.0, *(p[:2] - 0.45 * u))], t_on=t0)
        m.kind, m.v = "charge", v
        return m if self.wait_ttc[0] <= self.near_movers(q, [m], t0) / v <= self.wait_ttc[1] else None

    def case(self, g):
        while True:
            with contextlib.suppress(NoPlace):
                return self._case(g)

    def _case(self, g):
        R = self.rng
        while True:
            held = g == "mang_vat" or (g in ("ban_tinh", "sat_canh") and R.random() < 0.5)
            q0, q1 = self.pair(held, tight=g == "gan_gioi_han")
            ts = float(run_law(q0 + np.linspace(0, 1, 60)[:, None] * (q1 - q0), av.SPEED)[0][-1])
            if ts < (2.8 if g == "mat_cam" else 1.5):
                continue
            c = dict(q0=q0, q1=q1, held=held, statics=[], movers=[], world=dict(cam_hz=float(R.choice([9.4, 30.0]))), want="goal")
            W = c["world"]
            if g in ("dong", "mang_vat", "gan_gioi_han", "dung_lenh", "mat_cam_dong"):
                c["movers"] = [self.mover("a", q0, q1, ts)]
                if g == "mat_cam_dong":
                    m, dead = c["movers"][0], R.random() < 0.5
                    t = float(m.T[0] + (0.25 if m.kind == "cross" else 0.5) * (m.T[1] - m.T[0]))
                    p, k = m.center(t)[:2], m.T < t
                    back = t + 4.0 + float(np.linalg.norm(p - m.P[0])) / m.v
                    m.T, m.P = np.r_[m.T[k], t, t + 4.0, back], np.vstack([m.P[k], p, p, m.P[0]])
                    W["drop"], c["want"], c["t_max"] = [(t, t + (999.0 if dead else 2.5))], "refuse" if dead else "goal", 30.0 if dead else 60.0
                if g == "dung_lenh":
                    W["stop_at"], c["want"] = R.uniform(0.5, 6.0), "stopped"
            elif g == "tim_tu_the":
                m = self.charger(q0)
                if m is None:
                    continue
                c.update(stand=5.0, movers=[m], want="safe", q1=q0)
            elif g == "treo_dong":
                m = self.mover("a", q0, q1, ts)
                t = m.T[1] if m.kind != "cross" else 0.5 * (m.T[0] + m.T[1])             # lúc vật ở sát đường nhất
                a = t - 0.25 / m.v + R.uniform(-0.8, 0.8)                                 # vật còn cách khoảng 25 cm
                hung = R.uniform(4, 8)
                c["movers"] = [m]
                if R.random() < 0.5:
                    W["hang_at_handoff"] = hung
                else:
                    W["hang"] = [(max(a, 0.4), max(a, 0.4) + hung)]
            elif g == "tinh_dong":
                th = R.uniform(0.3, 0.8) * ts
                p, sd = self.at(q0 + th / ts * (q1 - q0), int(R.choice((4, 6, 8)))), float(R.choice([-1.0, 1.0]))
                gap, v = R.uniform(0.12, 0.45), float(R.choice(self.speeds))
                y, t0 = p[1] + sd * gap, START + th - R.uniform(0.0, 0.6)
                way = [(t0, p[0], y), (t0 + gap / v, p[0], p[1]), (t0 + gap / v + 2.0, p[0], p[1]), (t0 + gap / v + 2.0 + 0.4 / 0.2, p[0], p[1] + sd * 0.4)]
                m = L.Mover("a", (R.uniform(0.05, 0.08), R.uniform(0.05, 0.08), min(p[2] + 0.05, 0.45)), way)
                m.kind, m.v = "tinh_dong", v
                ttc = self.near_movers(q0 + min(max((t0 - START) / ts, 0.0), 1.0) * (q1 - q0), [m], t0) / v
                if not (self.ttc[0] <= ttc <= self.ttc[1]):
                    continue
                if min(np.hypot(*(np.array([p[0], y_]) - BASE)) for y_ in np.linspace(p[1], y, 40)) < 0.20 or self.near_movers(q0, [m], 0.0) < 0.05:
                    continue
                if min(self.near_movers(q0 + x * (q1 - q0), [m], 0.0) for x in np.linspace(0, 1, 15)) < 0.025:       # chỗ đứng đầu tiên không chắn đường
                    continue
                c["movers"] = [m]
            elif g == "bo_cham":
                p, sd, v = self.at(q0 + R.uniform(0.3, 0.7) * (q1 - q0), int(R.choice((4, 6, 8)))), float(R.choice([-1.0, 1.0])), float(R.choice([0.015, 0.025, 0.05]))
                gap = R.uniform(0.06, 0.14)
                t1 = START + R.uniform(0.3, 1.0) * ts + 1.0
                m = L.Mover("a", (R.uniform(0.05, 0.08), R.uniform(0.05, 0.08), min(p[2] + 0.05, 0.45)),
                            [(t1 - gap / v, p[0], p[1] + sd * gap), (t1, p[0], p[1]), (t1 + 3.0, p[0], p[1]), (t1 + 5.0, p[0], p[1] + sd * 0.4)])
                m.kind, m.v = "bo", v
                if np.hypot(*(p[:2] - BASE)) < 0.20 or self.near_movers(q0, [m], 0.0) < 0.04 or self.near_movers(q0, [m], t1) < 0.04:
                    continue
                c["movers"] = [m]
            elif g == "hai_ben":
                c["movers"] = [self.mover("a", q0, q1, ts), self.mover("b", q0, q1, ts)]
            elif g == "lao_vao":
                c["movers"] = [self.mover("a", q0, q1, ts, kind="charge", v=float(R.choice([0.2, 0.3])), at=(4,))]
            elif g == "dong_tinh":
                c["statics"] = [self.thing(i, *self.clear_spot(), h=(80, 220)) for i in range(2)]
                c["movers"] = [self.mover("a", q0, q1, ts)]
            elif g == "doi_y":
                m = self.mover("a", q0, q1, ts, kind="cross", v=0.1)
                d = (m.P[1] - m.P[0]) / np.linalg.norm(m.P[1] - m.P[0])
                D, t0 = np.linalg.norm(m.P[1] - m.P[0]) / 2, m.T[0]
                s1 = R.uniform(0.35, 0.7) * D
                hold, t1 = R.uniform(0.6, 2.0), t0 + s1 / 0.1
                way = [(t0, *m.P[0]), (t1, *(m.P[0] + s1 * d)), (t1 + hold, *(m.P[0] + s1 * d))]
                if R.random() < 0.6:                                # lao tiếp nhanh hơn
                    way.append((t1 + hold + (2 * D - s1) / 0.3, *(m.P[0] + 2 * D * d)))
                else:                                               # quay ra rồi vào lại
                    way += [(t1 + hold + 0.5, *(m.P[0] + (s1 - 0.1) * d)), (t1 + hold + 0.5 + (D + 0.1 - s1) / 0.2, *(m.P[0] + D * d)),
                            (t1 + hold + 2.5 + (D + 0.1 - s1) / 0.2, *(m.P[0] + D * d)), (t1 + hold + 2.5 + (2 * D + 0.1 - s1) / 0.2, *m.P[0])]
                c["movers"] = [L.Mover("a", m.size, way)]
            elif g == "mat_khung":
                m = self.mover("a", q0, q1, ts)
                t = m.T[0] + R.uniform(0.4, 0.95) * (START + ts * 0.6 - m.T[0])
                W.update(drop=[(max(t, 0.5), max(t, 0.5) + R.uniform(0.3, 0.6))], lat_jitter=0.09, swap_id=[max(t, 0.5) + R.uniform(0.6, 1.5)])
                c["movers"] = [m]
            elif g == "nguoi":
                m = self.mover("a", q0, q1, ts, kind="stop", v=0.2)
                d = (m.P[1] - m.P[0]) / np.linalg.norm(m.P[1] - m.P[0])
                p = m.P[1] - R.uniform(0.18, 0.30) * d              # bàn tay dừng trước đường đi, cẳng tay ở phía ngoài
                h = L.Mover("a", (0.08, 0.3, 0.12), [(m.T[0], *(m.P[0] - 0.3 * d)), (m.T[1], *p), (m.T[1] + 2.0, *p), (m.T[1] + 4.5, *(m.P[0] - 0.3 * d))],
                            z0=0.05, entering=True)
                c["movers"] = [h]
                W["wire"] = float(R.choice([0.004, 0.025]))
            elif g == "may_cham":
                c["movers"] = [self.mover("a", q0, q1, ts)]
                W.update(wire=R.uniform(0.025, 0.040), step_cost=0.008, ms_scene=0.08)
            elif g == "sai_so" and R.random() < 0.5:
                c["movers"] = [self.mover("a", q0, q1, ts)]
            elif g in ("treo", "ban_tinh", "sat_canh", "dich_bi_chan", "dat_dung_luc", "sai_so", "mat_cam"):
                t_on = START + R.uniform(0.15, 0.45) * ts
                u = min((t_on - START) / ts + R.uniform(0.2, 0.5), 0.92) if g != "dich_bi_chan" else 1.0
                p, a = self.at(q0 + u * (q1 - q0)), R.uniform(0, 2 * math.pi)
                if g == "dat_dung_luc":
                    t_on, u = START + R.uniform(-0.45, 0.35), R.uniform(0.35, 0.85)
                    W["ms_scene"] = float(R.choice([0.012, 0.05]))
                if g == "mat_cam":
                    a = START + R.uniform(0.05, 0.2) * ts
                    t_on = a + 1.3
                    W["drop"] = [(a, a + (999.0 if R.random() < 0.5 else R.uniform(1.6, 2.8)))]     # pick_place chờ camera 3 s (--vision-wait) rồi báo lỗi
                    c["want"] = "refuse" if W["drop"][0][1] > 90 else "goal"
                    u = min((t_on - START) / ts + R.uniform(0.15, 0.4), 0.92)
                off = R.uniform(0.0, 0.03) if g in ("treo", "ban_tinh", "dat_dung_luc", "sai_so", "mat_cam") else R.uniform(0.045, 0.08) if g == "sat_canh" else 0.0
                bx = L.Mover("hop", (R.uniform(0.04, 0.08), R.uniform(0.04, 0.08), p[2] + R.uniform(0.0, 0.05)),
                             [(0.0, p[0] + off * math.cos(a), p[1] + off * math.sin(a))], t_on=t_on)
                k = (t_on + 0.25 - START) / ts                      # lúc hộp được đặt, tay phải còn cách nó: không ai đặt vật chồng lên tay
                if min(self.near_movers(q0 + x * (q1 - q0), [bx], t_on) for x in np.linspace(max(k - 0.12, 0), min(k + 0.08, 1), 5)) < 0.05:
                    continue
                if g != "dich_bi_chan" and self.near_movers(q1, [bx], t_on) < 0.035:
                    continue
                c["movers"] = [bx]
                if g == "dich_bi_chan":
                    c["want"] = "refuse"
                if g == "treo":
                    if R.random() < 0.5:
                        W["hang"] = [(t_on - 0.2, t_on + R.uniform(4, 8))]
                    else:
                        m = self.mover("a", q0, q1, ts, kind="cross", t_hit=0.15 * ts, v=0.2)
                        bx.t_on = START + 0.45 * ts + 1.0
                        W["hang"] = [(START + 0.1 * ts, bx.t_on + 5.0)]
                        c["movers"] = [m, bx]
                if g == "mat_cam":
                    k = (W["drop"][0][0] + 1.2 - START) / ts        # robot phải đứng lại ở khoảng này (0.5 s luồng cũ + 0.5 s BLIND_STOP_S), chỗ đó không có hộp
                    if min(self.near_movers(q0 + min(k + x, 1.0) * (q1 - q0), [bx], t_on) for x in np.linspace(-0.1, 0.12, 6)) < 0.04:
                        continue
            elif g == "lap_luc_qua":
                m = self.mover("a", q0, q1, ts, kind="cross", v=0.1, t_hit=0.5 * ts)
                m.T += 0.3 + R.uniform(-0.3, 0.6) - 0.5 * (m.T[0] + m.T[1])
                if self.near_movers(q0, [m], 0.3) < 0.10:
                    continue
                c["movers"] = [m]
            elif g == "ha_thap":
                T = kin.fk(q0)
                T[:3, 3] -= [0, 0, 0.085]
                if self.at(q0)[2] - 0.085 < 0.055:
                    continue
                r = kin.follow_line(q0, T)
                if not r.ok or len(r.qs) < 5 or np.min(kin.joint_margins_deg(r.qs[-1])) < 5 or self.near(r.qs[-1]) < 0.01:
                    continue
                down = bool(R.random() < 0.5)
                line = np.array(r.qs if down else r.qs[::-1])
                tl = float(run_law(line, 0.2)[0][-1])
                p, sd = self.at(r.qs[-1]), float(R.choice([-1.0, 1.0]))
                v, gap = float(R.choice([0.1, 0.2])), R.uniform(0.0, 0.05)
                t_in = 0.3 + R.uniform(0.3, 1.0) * tl
                y1 = p[1] + sd * gap
                m = L.Mover("a", (0.06, 0.06, 0.20), [(t_in - 0.35 / v, p[0], y1 + sd * 0.35), (t_in, p[0], y1), (t_in + 2.5, p[0], y1), (t_in + 2.5 + 0.35 / v, p[0], y1 + sd * 0.35)])
                if self.near_movers(line[0], [m], 0.0) < 0.15:
                    continue
                c.update(q0=line[0], line=line, rail=(-1 if down else 1, 0.045), movers=[m], want="safe")
            if g == "sai_so":
                a, e = R.uniform(0, 2 * math.pi), R.uniform(0.004, 0.010)
                W.update(bias=(e * math.cos(a), e * math.sin(a), 0.0), shrink=R.uniform(0.0, 0.006))
            if c["want"] == "goal" and self.near_movers(q1, c["movers"], 1e3) < 0.010:
                c["want"] = "refuse"                                # vật dừng hẳn ngay trên đích: không tới được mới là đúng (lượt 3, treo:1 hạt giống 7)
            self.load(c["statics"], held)
            if self.near(c["q0"]) < 0.010 or (c.get("line") is None and self.near(q1) < 0.010) or not self.sg.valid(c["q0"]):
                continue
            return c


def judge(c, r):
    bad = []
    if c["want"] == "stopped":
        t = c["world"]["stop_at"]
        after = [np.asarray(q) for x, q, _ in r["world"].log if x > t + 1.0]
        if t < r["t"] and (not after or np.degrees(np.max(np.abs(np.array(after) - after[0]))) > 0.3):
            bad.append("robot còn chạy sau STOP")
        if t < r["t"] and "Stopped" not in str(r["code"]):
            bad.append(f"không báo STOP (mã {r['code']})")
        if r["hit"] is not None and r["hit"][0] < t:
            bad.append("chạm trước lúc STOP")
        return bad
    if isinstance(r["code"], str):
        bad.append(r["code"])
    if r["hit"] is not None:
        bad.append(f"{'TỰ ĐÂM' if r['hit'][2] > 0.01 else 'bị đâm'} {r['hit'][1]} lúc {r['hit'][0]:.1f} s ({1000 * r['d_dyn'][0]:.0f} mm)")
    if r["d_stat"][0] <= 0.0:
        bad.append(f"chạm vật tĩnh / tự chạm {r['d_stat'][1]}")
    if r["rejects"]:
        bad.append(f"MCU từ chối: {r['rejects'][0][1]}")
    if r["v_end"] > 0.5:
        bad.append("xong rồi robot còn chạy")
    if c["want"] == "refuse" and r["t"] > c.get("t_max", math.inf):
        bad.append(f"báo lỗi quá chậm ({r['t']:.0f} s)")
    if c["want"] == "goal" and (r["code"] != MoveItErrorCodes.SUCCESS or r["at_goal"] > 1.0 or r["t"] > 60):
        bad.append(f"không tới đích (mã {r['code']}, lệch {r['at_goal']:.0f}°, {r['t']:.0f} s)")
    if c["want"] == "refuse" and r["code"] == MoveItErrorCodes.SUCCESS and r["at_goal"] < 1.0:
        bad.append("báo xong dù đích bị chắn")
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", type=int, default=12)
    ap.add_argument("--groups", nargs="+", default=list(GROUPS), choices=GROUPS)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--only", default="", help="nhóm:ca, in đủ chi tiết")
    ap.add_argument("--repeat", type=int, default=0, help="chạy lại một ca (--only) ngần này lần, mỗi lần một mầm nhiễu camera / độ trễ")
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    env = L.setup()
    rows, only = [], a.only.split(":") if a.only else None
    for g in ([only[0]] if only else a.groups):
        mk = Maker(env[0], env[2], a.seed * 1000 + GROUPS.index(g))
        for i in range(int(only[1]) + 1 if only else a.n):
            c = mk.case(g)
            if only and i < int(only[1]):
                continue
            if only and a.repeat:
                D = []
                for k in range(a.repeat):
                    mk = Maker(env[0], env[2], a.seed * 1000 + GROUPS.index(g))
                    c = [mk.case(g) for _ in range(i + 1)][-1]
                    r = L.run(env, c, seed=100 * a.seed + i + 1000 * k)
                    D.append((1000 * r["d_dyn"][0], 1000 * r["d_stat"][0], not judge(c, r)))
                    print(f"{k:3d} {'ĐẠT ' if D[-1][2] else 'HỎNG'} động {D[-1][0]:5.0f}  tĩnh {D[-1][1]:5.0f} mm  {'; '.join(judge(c, r))}", flush=True)
                D = np.array(D)
                print(f"đạt {int(D[:, 2].sum())}/{len(D)}, chạm vật động {int((D[:, 0] <= 0).sum())}, chạm vật tĩnh / tự chạm {int((D[:, 1] <= 0).sum())}, tĩnh nhỏ nhất {D[:, 1].min():.1f} mm")
                return
            t = time.perf_counter()
            r = L.run(env, c, seed=100 * a.seed + i, quiet=not only)
            bad = judge(c, r)
            row = dict(group=g, case=i, ok=not bad, why="; ".join(bad), hit="" if r["hit"] is None else ("tu_dam" if r["hit"][2] > 0.01 else "bi_dam"),
                       code=r["code"], t=round(r["t"], 1), d_dyn=round(1000 * r["d_dyn"][0], 1), pair_dyn=r["d_dyn"][1], d_stat=round(1000 * r["d_stat"][0], 1),
                       pair_stat=r["d_stat"][1], handoff=r["handoff"], react=max(r["react"], default=""), override=r["override"], resync=r["resync"],
                       starts=r["starts"], a_max=round(r["a_max"]), hz=c["world"].get("cam_hz"), kinds="+".join(getattr(m, "kind", "") + f"{getattr(m, 'v', '')}" for m in c["movers"]))
            rows.append(row)
            print(f"{g:12s} {i:2d} {'ĐẠT ' if not bad else 'HỎNG'} {row['t']:5.1f} s | động {row['d_dyn']:6.0f} {row['pair_dyn'][:16]:16s} tĩnh {row['d_stat']:6.0f} | "
                  f"giao {r['handoff']} pư {row['react']} ghi đè {r['override']} chạy lại {r['starts']} | {row['kinds']:12s} {row['why'][:120]}", flush=True)
            if only:
                print("\n".join(r["log"]), "\n", {k: v for k, v in r.items() if k not in ("log", "world", "cmd")}, f"\n{time.perf_counter() - t:.1f} s thật")
    if not only:
        print("\nnhóm         | đạt | tự đâm | bị đâm | chạm tĩnh | không tới đích | động nhỏ nhất mm | tĩnh nhỏ nhất mm | thời gian tb s | chạy lại tb")
        for g in a.groups:
            R = [r for r in rows if r["group"] == g]
            print(f"{g:12s} | {sum(r['ok'] for r in R)}/{len(R)} | {sum(r['hit'] == 'tu_dam' for r in R)} | {sum(r['hit'] == 'bi_dam' for r in R)} | "
                  f"{sum(r['d_stat'] <= 0 for r in R)} | {sum('không tới' in r['why'] for r in R)} | {min(r['d_dyn'] for r in R):.0f} | {min(r['d_stat'] for r in R):.1f} | "
                  f"{np.mean([r['t'] for r in R]):.1f} | {np.mean([r['starts'] for r in R]):.1f}")
        print(f"TỔNG {sum(r['ok'] for r in rows)}/{len(rows)}")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
