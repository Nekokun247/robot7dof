"""Bộ kịch bản đoạn đi xa (không cần ROS đang chạy): lập đường bằng đúng mã của pick_place, rồi kiểm ĐỘC LẬP chuỗi điểm sẽ gửi xuống MCU.

    python3 test/avoid_suite.py                      # mọi nhóm, 20 ca mỗi nhóm
    python3 test/avoid_suite.py -n 40 --groups khe tu_va_cham --csv kq.csv
    python3 test/avoid_suite.py --repeat 5 -n 6      # mỗi ca chạy 5 lần, xem kết quả có lặp lại không

Đi qua: FarMove.go_joints_cbf (cbf+plan) -> run_law -> luật thời gian của bridge (robot_bridge.execute, timing: scurve) -> dãy điểm 20 ms.
Bộ kiểm dùng geom bản Python (coal trực tiếp), không dùng lõi C++ mà bộ lập đường dùng.

Nhóm        | mục đích                                                    | đầu vào
trong       | không có vật nào: không được chậm hay đi vòng               | gắp / thả ngẫu nhiên trong vùng làm việc, có hoặc không cầm vật
nhieu_vat   | nhiều vật                                                   | 5..8 hộp, trụ đứng trên ván, một vật ngay trên đường
sat_duong   | vật chắn hoặc sát đường đi thẳng                            | 1..2 vật cách chỗ đầu công cụ / cổ tay / khuỷu đi qua 0..60 mm
khe         | không gian hẹp                                              | hai cột cao chắn ngang, khe 90..130 mm lệch đường tới 70 mm
mep         | mép vùng làm việc, khớp sát giới hạn, gần kỳ dị              | đích ở tầm với 430..500 mm hoặc sát đế, 2 vật
sat_dich    | đích vốn cách một vật 5..9.5 mm                             | 1 vật sát đích + 1 vật gần giữa đường
tu_va_cham  | tay phải gập sát thân, đế, khung camera                     | đích sát đế 150..200 mm, xoay J1 lớn
khong_duong | (gần như) không có đường an toàn: từ chối, không chạy bừa    | tường cao hơn tầm với chia đôi bàn, chỉ chừa vòm quanh đế; hoặc đích trong
            |                                                             | thùng kín

ĐẠT khi (định trước, không chỉnh theo kết quả):
  có đường   : báo thành công; dãy điểm gửi xuống không va chạm, cách vật (và giữa các khâu) >= 8 mm = d0 (phần 2 mm còn lại của d_s dành cho sai
               số bám), hai đầu vốn sát hơn thì không sát hơn hai đầu; trong giới hạn khớp; vận tốc, gia tốc trong bảng khớp; lập <= 5 s
  không đường: báo lỗi, không gửi điểm nào, trong <= 15 s. Chui được qua vòm quanh đế thì đường đó phải đạt mọi tiêu chí trên (lập <= 15 s)"""
import argparse
import csv
import math
import os
import sys
import threading
import time
import types

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dyn_bench import setup                                                          # noqa: E402
from moveit_msgs.msg import AttachedCollisionObject, MoveItErrorCodes, PlanningScene  # noqa: E402

import robot7dof_bridge                                                             # noqa: E402
from robot7dof_bridge import cbf_qp, geom, kin                                      # noqa: E402
from robot7dof_bridge.move_pose import MovePose                                     # noqa: E402
from robot7dof_bridge.path_timing import drop_close, run_law                        # noqa: E402
from robot7dof_bridge.scene import make_object                                      # noqa: E402
from robot7dof_bridge.trajectory import DEFAULT_AMAX, DEFAULT_VMAX                  # noqa: E402

sys.path.insert(0, os.path.dirname(robot7dof_bridge.__file__))                       # robot_bridge dùng import phẳng
from robot_bridge import ACC_CAP, fir_smooth, quintic_resample, retime_quintic, retime_scurve   # noqa: E402
from timing import stretch_to_cap                                                    # noqa: E402

SPEED, DT = 0.5, 0.02
D_CMD, T_PLAN, T_REFUSE = 0.008, 5.0, 15.0
HELD = (28.0, 28.0, 92.0)
COLUMN = (590.0, 250.0)                                # cột khung camera (world mm)
GROUPS = ("trong", "nhieu_vat", "sat_duong", "khe", "mep", "sat_dich", "tu_va_cham", "khong_duong")


def stream(qs):
    """Dãy điểm (rad, mỗi DT) mà bridge gửi xuống MCU cho đường khớp qs: như RobotBridge.execute với timing: scurve."""
    qs = drop_close(np.asarray(qs, float))
    ts, v, a = run_law(qs, SPEED)
    p, v, a = np.degrees(qs), np.degrees(v), np.degrees(a)
    _, q1, T1 = retime_scurve(ts, p, v, a, DT)
    _, q2, T2 = retime_quintic(ts, p, v, a, DT)
    _, qf = quintic_resample(ts, p, v, a, DT)
    qf, _, _ = fir_smooth(qf, DT, 0.2, 2, 0.5)
    qf, _ = stretch_to_cap(qf, DT, ACC_CAP)
    T, q, name = min(((T1, q1, "chữ S"), (T2, q2, "bậc 5"), ((len(qf) - 1) * DT, qf, "FIR")), key=lambda c: c[0])
    return np.radians(q), T, name


class Mirror(geom.SceneMirror):
    def __init__(self, sg):
        self.geom, self.lock, self.node = sg, threading.RLock(), types.SimpleNamespace(js=None)

    def refresh(self, force=False):
        pass


class Rig(MovePose):
    """MovePose không có ROS: cảnh nạp tay, exec_joint_path chỉ ghi lại đường được giao chạy."""

    def __init__(self, sg, T_bw):
        self._mirror, self.geom_mode, self.T_bw = Mirror(sg), "inproc", T_bw
        self._risk_cache, self._prepared, self.smooth_far, self._inproc_ignore = {}, None, True, ()
        self.far_secondary = kin.NullWeights(**{**kin.NULL_OFF, "joint_limit": 10.0, "manip": kin.MANIP_GAIN, "self_coll": 6.0})
        self.cbf_params, self.wait_since, self.wait_leave = cbf_qp.CBFParams(), None, False
        self.q, self.sent = np.zeros(7), []

    mirror = property(lambda self: self._mirror)

    def arm_q(self):
        return self.q.copy()

    def _assumed(self):
        return None

    def T_base(self, frame="world", wait_s=0.0):
        return self.T_bw

    def exec_joint_path(self, qs, speed, monitor=None):
        self.sent.append(np.asarray(qs, float))
        self.q = np.asarray(qs[-1], float)
        return MoveItErrorCodes.SUCCESS

    def wait_reached(self, *_a, **_k):
        pass


# ------------------------------------------------------------------ dựng ca
class Maker:
    def __init__(self, sg, T_bw, seed):
        self.sg, self.rng = sg, np.random.default_rng(seed)
        self.W = np.linalg.inv(T_bw)
        self.T_bw = T_bw

    def load(self, objs, held):
        s = PlanningScene()
        s.world.collision_objects = list(objs)
        if held:
            a = AttachedCollisionObject()
            a.link_name, a.touch_links = "tool_link", ["tool_link", "left_link", "right_link"]
            a.object = make_object("held", "box", list(HELD), [0.0, 0.0, HELD[2] / 2 - 25.0], 0.0)
            a.object.header.frame_id = "tool_link"
            s.robot_state.attached_collision_objects = [a]
        self.sg.load_scene(s)
        return s

    def down(self, x, y, z, yaw):
        """Đầu công cụ thẳng đứng xuống ở (x, y, z) mm hệ world, xoay yaw độ -> hệ base."""
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        T = np.eye(4)
        T[:3, :3] = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])
        T[:3, 3] = np.array([x, y, z]) / 1000.0
        return self.T_bw @ T

    def near(self, q, ignore=()):
        return min((r[0] for r in self.sg.distances(q, 0.06, True, ignore)), default=0.06)

    def ik(self, x, y, z, yaw=None, room=0.012, margin=8.0, tries=12):
        """Một tư thế với tới được, cách mọi thứ >= room, khớp cách giới hạn >= margin độ. None nếu không có."""
        T = self.down(x, y, z, self.rng.uniform(-90, 90) if yaw is None else yaw)
        for _ in range(tries):
            r = kin.ik_point(T, kin.Q_MIN + self.rng.random(7) * (kin.Q_MAX - kin.Q_MIN), max_restarts=0, max_iter=60, tol_p=1e-4, tol_o=1e-3, rng=self.rng)
            if r.ok and np.min(kin.joint_margins_deg(r.q)) >= margin and self.sg.valid(r.q) and self.near(r.q) >= room:
                return r.q
        return None

    def spot(self, r=(200, 470), z=(130, 260)):
        while True:
            a, d = self.rng.uniform(-1.35, 1.35), self.rng.uniform(*r)
            x, y = 70 + d * math.cos(a), 250 + d * math.sin(a)
            if 20 < y < 480 and x > 90 and math.hypot(x - COLUMN[0], y - COLUMN[1]) > 90:
                return x, y, self.rng.uniform(*z)

    def thing(self, i, x, y, h=(60, 250)):
        """Hộp hoặc trụ đứng trên ván."""
        h = self.rng.uniform(*h)
        if self.rng.random() < 0.4:
            return make_object(f"v{i}", "cylinder", [h, self.rng.uniform(15, 35)], [x, y, h / 2], 0.0)
        return make_object(f"v{i}", "box", [self.rng.uniform(30, 80), self.rng.uniform(30, 80), h], [x, y, h / 2], self.rng.uniform(0, 90))

    def clear_spot(self, k=70):
        while True:
            x, y, _ = self.spot((170, 480))
            if math.hypot(x - 70, y - 250) > 110 + k / 2:
                return x, y

    def case(self, g):
        """(vật, có cầm vật, q0, q1, phải có đường?) của một ca thuộc nhóm g. Vật của nhóm sat_duong, khe, nhieu_vat đặt theo chính đường
        khớp thẳng q0 -> q1 (chỗ đầu công cụ hay khuỷu sẽ đi qua), nên phần lớn ca đi thẳng là đâm."""
        R = self.rng
        self.wall = bool(R.random() < 0.6)                    # khong_duong: tường hay thùng kín
        while True:
            held, hard = bool(R.random() < 0.5), g == "mep"
            zmin = 175 if held else 130                      # vật cầm thò xuống 67 mm dưới đầu công cụ
            a, b = self.spot(z=(zmin, 270)), self.spot(z=(zmin, 270))
            if g == "mep":
                a = self.spot((440, 500), (zmin, 230)) if R.random() < 0.6 else self.spot((150, 190), (zmin, 230))
            elif g == "tu_va_cham":
                a = self.spot((150, 200), (zmin, 220))
                b = (a[0], 500 - a[1], a[2]) if abs(a[1] - 250) > 60 else self.spot((150, 200), (zmin, 220))
            elif g == "khong_duong":
                a, b = (a[0], R.uniform(330, 470), a[2]), (b[0], R.uniform(30, 170), b[2])
            elif math.hypot(a[0] - b[0], a[1] - b[1]) < 150:
                continue
            self.load([], held)
            m0 = 3.0 if hard else 8.0
            q0, q1 = self.ik(*a, margin=m0), self.ik(*b, margin=m0)
            if q0 is None or q1 is None:
                continue
            objs, box_in = self.things(g, a, b, q0, q1)
            if any(math.hypot(o.primitive_poses[0].position.x - 0.07, o.primitive_poses[0].position.y - 0.25) < 0.115
                   for o in objs if o.id != "tuong3"):
                continue                                      # vật không đứng chồng lên đế robot
            self.load(objs, held)
            if not self.sg.valid(q0) or self.near(q0) < 0.012:
                continue
            if g == "sat_dich":
                if not (self.sg.valid(q1) and 0.005 < self.near(q1, ("v1",)) < 0.0095 and self.near(q1, ("dich",)) > 0.012):
                    continue
            elif not box_in and (not self.sg.valid(q1) or self.near(q1) < 0.012):
                continue
            return objs, held, q0, q1, g != "khong_duong"

    def things(self, g, a, b, q0, q1):
        """(vật cản của ca, đích nằm trong thùng kín?)"""
        R = self.rng

        def on_path(u, k=8):                                  # điểm (mm, world) của khung k khi robot ở u phần đường khớp thẳng
            return 1000.0 * (self.W @ kin.fk_frames(q0 + u * (q1 - q0))[k])[:3, 3]
        if g == "nhieu_vat":
            c = [self.thing(i, *self.clear_spot()) for i in range(R.integers(4, 8))]
            p = on_path(R.uniform(0.3, 0.7))
            return c + [self.thing(9, p[0], p[1], h=(max(60.0, p[2] - 60), p[2] + 40))], False
        if g == "sat_duong":
            out = []
            for i in range(R.integers(1, 3)):
                k = int(R.choice([8, 8, 6, 4]))
                p, t, s = on_path(R.uniform(0.25, 0.75), k), R.uniform(0, 2 * math.pi), R.uniform(0, 60)
                out.append(self.thing(i, p[0] + s * math.cos(t), p[1] + s * math.sin(t), h=(max(60.0, p[2] - 60), p[2] + 40)))
            return out, False
        if g == "khe":
            p, d = on_path(0.5), on_path(0.52) - on_path(0.48)
            d = d[:2] / max(np.linalg.norm(d[:2]), 1e-9)
            n, yaw = np.array([-d[1], d[0]]), math.degrees(math.atan2(d[1], d[0]))
            gap, w, h, off = R.uniform(90, 130), R.uniform(40, 80), R.uniform(230, 330), R.uniform(-70, 70)
            return [make_object(f"v{i}", "box", [30.0, w, h], [*(p[:2] + (off + s * (gap + w) / 2) * n), h / 2], yaw) for i, s in enumerate((-1, 1))], False
        if g == "mep":
            return [self.thing(i, *self.clear_spot()) for i in range(2)], False
        if g == "sat_dich":
            t, s, p = R.uniform(0, 2 * math.pi), R.uniform(35, 80), on_path(R.uniform(0.35, 0.65))
            t2 = R.uniform(0, 2 * math.pi)
            return [make_object("dich", "box", [30.0, 30.0, b[2] + 20], [b[0] + s * math.cos(t), b[1] + s * math.sin(t), (b[2] + 20) / 2], 0.0),
                    self.thing(1, p[0] + 50 * math.cos(t2), p[1] + 50 * math.sin(t2), h=(max(60.0, p[2] - 60), p[2] + 40))], False
        if g == "khong_duong":
            if self.wall:                                     # tường cao hơn tầm với, hai bên đế: mặt bàn bị chia đôi hẳn
                return [make_object("tuong1", "box", [620.0, 20.0, 1000.0], [505.0, 250.0, 500.0], 0.0),
                        make_object("tuong2", "box", [600.0, 20.0, 1000.0], [-350.0, 250.0, 500.0], 0.0),
                        make_object("tuong3", "box", [245.0, 20.0, 600.0], [72.5, 250.0, 700.0], 0.0)], False      # bịt khoảng trên đầu đế
            x, y, _z = b                                      # đích ở trong thùng có nắp
            out = [make_object(f"t{i}", "box", [q_[0], q_[1], 420.0], [x + q_[2], y + q_[3], 210.0], 0.0)
                   for i, q_ in enumerate(((20, 260, -130, 0), (20, 260, 130, 0), (260, 20, 0, -130), (260, 20, 0, 130)))]
            return [*out, make_object("nap", "box", [280.0, 280.0, 20.0], [x, y, 430.0], 0.0)], True
        return [], False


# ------------------------------------------------------------------ chạy và kiểm một ca
def dmin(sg, Q, stop_below=None):
    """(cách nhỏ nhất m, cặp) dọc dãy tư thế; chỉ tính cặp gần hơn 30 mm."""
    d, pair = 0.03, ""
    for q in Q:
        for r in sg.distances(q, 0.03, True):
            if r[0] < d:
                d, pair = r[0], f"{r[1]}–{r[4]}"
    return d, pair


def thin(Q, step=math.radians(0.4)):
    keep = [0]
    for i in range(1, len(Q)):
        if np.max(np.abs(Q[i] - Q[keep[-1]])) >= step:
            keep.append(i)
    return Q[keep + ([len(Q) - 1] if keep[-1] != len(Q) - 1 else [])]


def run_case(rig, chk, scene, q0, q1, want):
    rig._risk_cache.clear()
    rig.q, rig.sent, log = q0.copy(), [], []
    t = time.perf_counter()
    try:
        code, st = rig.go_joints_cbf(q1, SPEED, "cbf+plan", log=log.append)
    except Exception as e:                                   # noqa: BLE001 - ngoại lệ là KHÔNG ĐẠT, không phải dừng cả bộ thử
        code, st = f"ngoại lệ {type(e).__name__}: {e}", {}
    r = dict(t_plan=time.perf_counter() - t, code=code, tier=st.get("tier", 0), T=None, d_path=None, d_cmd=None, pair="", why="", turn=None)
    bad = []
    if not want and code == MoveItErrorCodes.SUCCESS and rig.sent:
        want, r["note"] = True, "có đường qua vòm"            # tường vẫn chừa khoảng quanh đế: tìm được đường thì đường đó phải an toàn như mọi đường khác
    if not want:
        if rig.sent:
            bad.append("đã cho chạy")
        if isinstance(code, str):
            bad.append(code)
        if r["t_plan"] > T_REFUSE:
            bad.append(f"từ chối mất {r['t_plan']:.1f} s")
        r["why"] = "; ".join(bad)
        return r
    if code != MoveItErrorCodes.SUCCESS or not rig.sent:
        r["why"] = f"không có đường ({code})"
        return r
    chk.load_scene(scene)
    P = rig.sent[-1]
    Q, r["T"], law = stream(P)
    r["law"], r["turn"] = law, float(np.degrees(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))))
    r["d_path"], _ = dmin(chk, thin(P))
    r["d_cmd"], r["pair"] = dmin(chk, thin(Q))
    d_end, _ = dmin(chk, [q0, q1])
    if r["d_cmd"] <= 0.0:
        bad.append("VA CHẠM")
    if r["d_cmd"] < min(D_CMD, d_end - 5e-4):
        bad.append(f"cách {1000 * r['d_cmd']:.1f} mm ({r['pair']})")
    if np.any(Q < kin.Q_MIN - 1e-6) or np.any(Q > kin.Q_MAX + 1e-6):
        bad.append("vượt giới hạn khớp")
    V = np.degrees(np.diff(Q, axis=0)) / DT
    A = np.diff(V, axis=0) / DT
    r["v"], r["a"] = float(np.max(np.abs(V) / DEFAULT_VMAX)), float(np.max(np.abs(A) / DEFAULT_AMAX))
    if r["v"] > 1.02 or r["a"] > 1.05:
        bad.append(f"vượt bảng khớp v {r['v']:.2f} a {r['a']:.2f}")
    if r["t_plan"] > (T_REFUSE if r.get("note") else T_PLAN):
        bad.append(f"lập {r['t_plan']:.1f} s")
    r["why"] = "; ".join(bad)
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", type=int, default=20)
    ap.add_argument("--groups", nargs="+", default=list(GROUPS), choices=GROUPS)
    ap.add_argument("--seed", type=int, default=31)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    sg = setup()
    from eval_dynamic import robot_model
    acm = sg.acm
    geom.ACM.from_msg = classmethod(lambda cls, m: acm.copy())         # cảnh dựng tay không có ma trận va chạm: dùng của SRDF như MoveIt
    import dyn_bench
    T_bw = dyn_bench.T_BW.copy()
    chk = geom.SceneGeom(robot_model())
    chk.core = None                                                     # bản Python: không cùng lõi với bộ lập đường
    rig, rows = Rig(sg, T_bw), []
    for gi, g in enumerate(a.groups):
        mk = Maker(sg, T_bw, a.seed * 1000 + GROUPS.index(g))
        for i in range(a.n):
            objs, held, q0, q1, want = mk.case(g)
            for k in range(a.repeat):
                scene = mk.load(objs, held)
                r = dict(group=g, case=i, rep=k, held=held, **run_case(rig, chk, scene, q0, q1, want))
                rows.append(r)
                f = lambda x, s=1.0, n=1: "-" if x is None else f"{s * x:.{n}f}"                    # noqa: E731
                print(f"{g:11s} {i:2d}.{k} {'ĐẠT ' if not r['why'] else 'HỎNG'} lập {r['t_plan']:5.2f} s, tầng {r['tier']}, chạy {f(r['T'], 1, 2)} s, "
                      f"cách: đường {f(r['d_path'], 1e3)} / lệnh {f(r['d_cmd'], 1e3)} mm {r['pair'][:28]:28s} {r['why']}", flush=True)
    print("\nnhóm        | đạt | va chạm | cách nhỏ nhất, lệnh mm | lập s: trung vị / lớn nhất | chạy s, trung vị | dài °, trung vị")
    for g in a.groups:
        R = [r for r in rows if r["group"] == g]
        d, T = [1000 * r["d_cmd"] for r in R if r["d_cmd"] is not None], [r["T"] for r in R if r["T"]]
        t = [r["t_plan"] for r in R]
        print(f"{g:11s} | {sum(not r['why'] for r in R)}/{len(R)} | {sum('VA CHẠM' in r['why'] for r in R)} | {min(d):.1f}" if d else
              f"{g:11s} | {sum(not r['why'] for r in R)}/{len(R)} | {sum('đã cho chạy' in r['why'] for r in R)} | -", end="")
        print(f" | {np.median(t):.2f} / {max(t):.2f} | {np.median(T) if T else float('nan'):.2f} | {np.median([r['turn'] for r in R if r['turn']] or [float('nan')]):.0f}")
    if a.repeat > 1:
        for g in a.groups:
            sp = []
            for i in range(a.n):
                R = [r for r in rows if r["group"] == g and r["case"] == i]
                sp.append((len({not r["why"] for r in R}) == 1, np.ptp([r["T"] for r in R if r["T"]] or [0])))
            print(f"lặp lại {g}: cùng kết luận {sum(x[0] for x in sp)}/{len(sp)} ca, thời gian chạy lệch nhau nhiều nhất {max(x[1] for x in sp):.2f} s")
    if a.csv:
        keys = list(dict.fromkeys(k for r in rows for k in r))
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            w.writerows(rows)
    return int(any(r["why"] for r in rows))


if __name__ == "__main__":
    sys.exit(main())
