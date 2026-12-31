"""Lập đường đi xa KHÔNG dùng OMPL: CBF-QP là lõi, ba tầng từ rẻ tới đắt (24/12/2026, pick_place --global cbf+plan).

CBF-QP chỉ nhìn gần: tường nằm giữa robot và đích thì vận tốc kéo về đích và ràng buộc "không lại gần tường" triệt tiêu
nhau, robot đứng yên ở biên d_s (cực tiểu địa phương). Module này thêm phần "đi vòng phía nào":

  Tầng 1  CBF-QP bám đường thẳng trong không gian khớp q0 -> q1 (cbf_qp.follow_path). Tới đích thì xong.
  Tầng 2  Điểm vòng: lấy vật đang chặn, sinh vài vị trí đầu công cụ đi QUA TRÊN, vòng HAI BÊN, hoặc THU TAY về phía đế; IK tự viết
          (kin.ik_point) cho tư thế q_v; CBF-QP bám q0 -> q_v -> q1. Thử theo độ dài tăng dần, không có yếu tố ngẫu nhiên.
  Tầng 3  CBF-RRT hai cây: như RRT-Connect nhưng mỗi nhánh do CBF-QP lái (steer) thay cho đoạn thẳng, nên nhánh trượt dọc biên an
          toàn thay vì bị bỏ khi chạm vật cản, và mọi nút đã cách vật cản >= d_s ngay khi sinh ra. Nền tảng: Yang, Belta, Tron và
          cộng sự, "Sampling-based Motion Planning via Control Barrier Functions", 2019 (arXiv 1907.06722).

Uốn đường (shape_opt, 25/12/2026, khi có `shape`): trước khi thử từng điểm vòng bằng CBF-QP, tối ưu thẳng một đường cong trơn xuất phát từ
đoạn thẳng q0 -> q1 rồi từ các đường gấp khúc q0 -> q_v -> q1, lấy đường CHẠY NHANH NHẤT trong số đạt. Không đường nào đạt thì mới chạy tầng 2, 3
như trên, và kết quả của chúng (cả tầng 1 khi đường bị trượt cong) cũng được uốn lại.

Đường của tầng 2, 3 được cắt ngắn (shorten) rồi cho follow_path lọc lần cuối, cùng bộ ràng buộc với tầng 1.
Hệ toạ độ: base_link (như kin). Không phụ thuộc ROS: khoảng cách qua dist_fn(q) -> [kin.Proximity], hợp lệ qua ok(q) -> bool."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from robot7dof_bridge import cbf_qp, kin, shape_opt, smooth


@dataclass
class Box:
    """Hình hộp bao một vật cản: tâm c, trục R (cột), nửa cạnh h (m, hệ base)."""
    name: str
    c: np.ndarray
    R: np.ndarray
    h: np.ndarray

    def top(self):
        return float(self.c[2] + np.abs(self.R[2]) @ self.h)


@dataclass
class PlanParams:
    over_m: tuple = (0.03, 0.06, 0.10)      # hở giữa đáy tay / vật cầm và mặt trên vật cản
    side_m: tuple = (0.07, 0.10)            # đầu công cụ cách mặt bên vật cản (gripper rộng ~55 mm mỗi phía)
    retract_m: tuple = (0.08, 0.14)         # thu tay về phía trục J1
    max_via: int = 5                        # số điểm vòng tối đa chạy thử bằng CBF-QP
    t_via: float = 2.5                      # s: ngân sách tầng 2, quá thì sang tầng 3
    t_tree: float = 6.0                     # s: ngân sách tối đa một lần tầng 3 (far_move cho hai lần)
    n_sol: int = 3                          # tầng 3: lấy đường ngắn nhất trong ngần này lời giải ...
    t_more: float = 1.5                     # s: ... nhưng không tìm thêm quá ngần này sau lời giải đầu
    p_via: float = 0.2                      # xác suất lấy mẫu quanh điểm vòng (còn lại: đều trong không gian khớp)
    p_slide: float = 0.3                    # xác suất nhánh bị chặn được trượt dọc biên bằng CBF-QP (xem tree_search)
    dt: float = 0.05                        # s: chu kỳ lái một nhánh
    v: float = 0.9                          # rad/s (chuẩn Euclid) khi lái
    n_short: int = 60                       # số lần cắt tắt ngẫu nhiên
    t_shape: float = 1.5                    # s: ngân sách uốn đường từ các điểm vòng
    max_shape: int = 5                      # số đường xuất phát tối đa


@dataclass
class Shape:
    """Hàm do lớp gọi đưa vào để uốn đường: ok(đường dày) -> bool, cost(đường) -> thời gian chạy (s)."""
    path_ok: object
    cost: object
    urgent: bool = False                    # robot đang đứng chờ (vật cản mới chắn đường): lấy đường đầu tiên đạt


@dataclass
class Plan:
    r: kin.LineResult | None                # kết quả follow_path cuối; None: không tìm được đường
    tier: int = 0                           # 1 thẳng, 2 điểm vòng, 3 CBF-RRT, 0 thất bại
    how: str = ""
    t: float = 0.0
    n_via: int = 0
    n_sample: int = 0
    r1: kin.LineResult | None = None        # kết quả tầng 1 (vì sao kẹt)
    times: dict = field(default_factory=dict)
    shaped: bool = False                    # đường cuối là đường cong của shape_opt (không cần làm mượt nữa)
    cost: float = 0.0                       # thời gian chạy dự tính (s), chỉ khi có shape
    n_shape: int = 0


def _dmin(dist_fn, q):
    return min((x.d for x in dist_fn(q)), default=math.inf)


def _room(dist_fn, q, cbf):
    """min (d − d_s của cặp) ở q: ≥ 0 là giữ đủ biên với mọi cặp."""
    return min((x.d - cbf.ds(x.name) for x in dist_fn(q)), default=math.inf)


def _slerp(Ra, Rb, u):
    return kin.rot_exp(u * kin.rot_log(Rb @ Ra.T)) @ Ra


# ------------------------------------------------------------------ tầng 2: điểm vòng
def blockers(r: kin.LineResult, boxes, p0, p1):
    """Vật cản đang giữ robot lại: cặp sát biên lúc kẹt. Không có (bị tự va chạm chặn): các vật gần đoạn nối hai đầu nhất."""
    near = [n for n, _ in r.info.get("near_at_end", [])]
    out = [b for b in boxes if any(n.split("–")[-1] == b.name for n in near)]
    if out:
        return out
    mid = [p0 + u * (p1 - p0) for u in np.linspace(0, 1, 9)]
    return sorted(boxes, key=lambda b: min(np.linalg.norm(np.maximum(np.abs(b.R.T @ (m - b.c)) - b.h, 0)) for m in mid))[:2]


def via_poses(q0, q1, box: Box | None, hang, prm: PlanParams):
    """[(tên, tư thế 4x4 của đầu công cụ)]. hang: phần thấp nhất của tay kẹp / vật cầm nằm dưới đầu công cụ bao nhiêu mét."""
    T0, T1 = kin.fk(q0), kin.fk(q1)
    p0, p1 = T0[:3, 3], T1[:3, 3]
    Rm = _slerp(T0[:3, :3], T1[:3, :3], 0.5)
    zc = max(p0[2], p1[2])
    out = []

    def add(name, p):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Rm, p
        out.append((name, T))
    if box is not None:
        d = (p1 - p0)[:2]
        u = float(np.clip((box.c[:2] - p0[:2]) @ d / max(d @ d, 1e-9), 0.15, 0.85))      # chỗ đường nối hai đầu ngang qua vật
        m = p0 + u * (p1 - p0)
        for g in prm.over_m:
            add(f"qua trên +{1000 * g:.0f}", np.array([m[0], m[1], max(box.top() + hang + g, m[2])]))
        # vòng bên: theo trục ngang dài nhất của vật (tường: vòng qua đầu tường)
        hz = [i for i in range(3) if abs(box.R[2, i]) < 0.7] or [0, 1]
        i = max(hz, key=lambda j: box.h[j])
        a = np.array([box.R[0, i], box.R[1, i], 0.0])
        a /= max(np.linalg.norm(a), 1e-9)
        for w in prm.side_m:
            for sg in (1.0, -1.0):
                e = box.c + sg * a * (box.h[i] + w)
                add(f"vòng bên {'+' if sg > 0 else '-'}{1000 * w:.0f}", np.array([e[0], e[1], zc]))
    # thu tay: giữa hai phương vị, bán kính nhỏ hơn cả hai đầu
    a0, a1 = math.atan2(p0[1], p0[0]), math.atan2(p1[1], p1[0])
    am = a0 + 0.5 * ((a1 - a0 + math.pi) % (2 * math.pi) - math.pi)
    r0 = min(np.hypot(*p0[:2]), np.hypot(*p1[:2]))
    for w in prm.retract_m:
        rr = max(r0 - w, 0.12)
        add(f"thu tay {1000 * w:.0f}", np.array([rr * math.cos(am), rr * math.sin(am), zc + 0.03]))
    return out


def via_candidates(q0, q1, poses, dist_fn, d_safe, ok=None):
    """[(chi phí, tên, q_v)] tăng dần. Chi phí = độ dài đường khớp + phạt mỗi chặng mà đoạn thẳng khớp còn bị chặn."""
    out = []
    for name, T in poses:
        for seed in ((q0 + q1) / 2, q0, q1):
            ik = kin.ik_point(T, seed, max_restarts=0, max_iter=40, tol_p=1e-3, tol_o=1e-2, null_opt=False)
            if not ik.ok or _dmin(dist_fn, ik.q) < d_safe:
                continue
            if any(np.max(np.abs(ik.q - c[2])) < math.radians(3) for c in out):
                continue
            L = float(np.linalg.norm(ik.q - q0) + np.linalg.norm(q1 - ik.q))
            if ok is not None:
                L += 0.8 * sum(not smooth.segment_ok(a, b, ok, math.radians(2)) for a, b in ((q0, ik.q), (ik.q, q1)))
            out.append((L, name, ik.q))
    out.sort(key=lambda x: x[0])
    return out


# ------------------------------------------------------------------ tầng 3: CBF-RRT hai cây
def steer(q, q_to, dist_fn, cbf: cbf_qp.CBFParams, prm: PlanParams, kmax=60, ok=None, slide=True):
    """Một nhánh: CBF-QP lái từ q về q_to, trượt dọc biên an toàn khi gặp vật cản. Trả về (các điểm, đã tới q_to?).
    ok(q): phép kiểm rẻ "cách mọi vật >= d_s". Có nó thì ở chỗ trống nhánh đi thẳng (không giải QP), chỉ khi bước thẳng bị chặn mới gọi CBF-QP
    để trượt; nhanh hơn nhiều lần vì phần lớn nhánh nằm ở chỗ trống. slide=False: bị chặn thì dừng luôn (cần ok).
    Dừng khi khoảng cách tới q_to thôi giảm, hoặc khi mẫu vừa đi tới nằm dưới biên (kiểm lại vì bước lớn)."""
    floor = None
    Q, best, k_best, planes, prox = [q.copy()], float(np.linalg.norm(q_to - q)), 0, [], None
    for k in range(kmax):
        e = q_to - q
        n = float(np.linalg.norm(e))
        if n < 0.02:
            return Q, True
        if ok is not None:
            q_new = q + e * min(1.0, prm.v * prm.dt / n)
            if ok(q_new):
                q = q_new
                Q.append(q.copy())
                best, k_best, planes, prox = min(best, float(np.linalg.norm(q_to - q))), k, [], None
                continue
            if not slide:
                break
        if floor is None:                                            # đầu nhánh vốn đã sát vật thì chỉ đòi không sát hơn
            floor = min(0.0, _room(dist_fn, Q[0], cbf)) - 1e-3
        F = kin.fk_frames(q)
        prox = dist_fn(q) if prox is None else prox                  # bước trước đã tính ở đúng tư thế này
        planes = cbf_qp.update_planes(planes, prox, F, k, prm.dt, cbf)
        qd, _ = cbf_qp.joint_step(q, F, e / n * min(prm.v, n / prm.dt), prox, prm.dt, cbf, planes)
        q_new = np.clip(q + prm.dt * qd, kin.Q_MIN, kin.Q_MAX)
        prox = dist_fn(q_new)
        if min((x.d - cbf.ds(x.name) for x in prox), default=math.inf) < floor:
            break
        q = q_new
        Q.append(q.copy())
        m = float(np.linalg.norm(q_to - q))
        if m < best - 0.01:
            best, k_best = m, k
        elif k - k_best > 5:
            break
    return Q, False


def _branch(tree, i):
    out = []
    while i >= 0:
        out = tree[i][2] + out
        i = tree[i][1]
    return out


def tree_search(q0, q1, dist_fn, cbf, poses, prm: PlanParams, rng, t_end, ok=None, stop=lambda: False):
    """Một lần tìm. Trả về (đường N×7 hoặc None, số mẫu).
    Chỉ prm.p_slide số nhánh được trượt bằng CBF-QP. Trượt giúp chui qua khe mà RRT thuần không vào được, nhưng tốn 60..150 bước mỗi nhánh:
    cho mọi nhánh trượt thì chỉ kịp ~20 mẫu/s và cây không phủ được không gian. 31/12/2026, tay phải chui qua vòm hẹp (8 cảnh giải được x 2 lần,
    tối đa 16 s): mọi nhánh trượt giải 7/16, 30 % giải 12/16, 10 % giải 10/16; RRT thuần (0 %) 0/3 ở cảnh đã thử, sau 9000 mẫu."""
    trees = [[(q0, -1, [q0])], [(q1, -1, [q1])]]
    a, n = 0, 0
    while time.perf_counter() < t_end and not stop():
        n += 1
        qs, slide = None, ok is None or rng.random() < prm.p_slide
        if poses and rng.random() < prm.p_via:
            T = poses[rng.integers(len(poses))][1].copy()
            T[:3, :3] = kin.rot_exp(np.array([0.0, 0.0, rng.uniform(-1.0, 1.0)])) @ T[:3, :3]
            T[:3, 3] += rng.normal(0.0, 0.05, 3)
            ik = kin.ik_point(T, q0 + rng.random() * (q1 - q0) + rng.normal(0, 0.4, kin.N), max_restarts=0, max_iter=30,
                              tol_p=3e-3, tol_o=3e-2, null_opt=False)
            qs = ik.q if ik.ok else None
        if qs is None:
            qs = kin.Q_MIN + rng.random(kin.N) * (kin.Q_MAX - kin.Q_MIN)
        A, B, swapped = trees[a], trees[1 - a], a == 1
        a = 1 - a
        i = int(np.argmin(np.linalg.norm(np.array([x[0] for x in A]) - qs, axis=1)))
        Q, _ = steer(A[i][0], qs, dist_fn, cbf, prm, ok=ok, slide=slide)
        if len(Q) < 3:
            continue
        A.append((Q[-1], i, Q))
        j = int(np.argmin(np.linalg.norm(np.array([x[0] for x in B]) - Q[-1], axis=1)))
        Q2, hit = steer(B[j][0], Q[-1], dist_fn, cbf, prm, kmax=150, ok=ok, slide=slide)
        if len(Q2) >= 3 or hit:
            B.append((Q2[-1], j, Q2))
        if hit:
            path = _branch(A, len(A) - 1) + _branch(B, len(B) - 1)[::-1]
            path = np.array(path[::-1] if swapped else path)
            keep = np.r_[True, np.max(np.abs(np.diff(path, axis=0)), axis=1) > 1e-9]
            return path[keep], n
    return None, n


def shorten(path, ok, rng, n_iter=60, step=math.radians(1.0)):
    """Cắt tắt: tham lam một lượt, rồi nối thẳng hai điểm bất kỳ trên đường khi đoạn nối hợp lệ. Không bao giờ dài hơn."""
    P = smooth.shortcut(np.asarray(path, float), ok, step)
    for _ in range(n_iter):
        if len(P) < 3:
            break
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
        u, v = np.sort(rng.random(2)) * s[-1]
        i, j = (int(np.clip(np.searchsorted(s, x, side="right") - 1, 0, len(P) - 2)) for x in (u, v))
        if i == j:
            continue
        a = P[i] + (P[i + 1] - P[i]) * (u - s[i]) / (s[i + 1] - s[i])
        b = P[j] + (P[j + 1] - P[j]) * (v - s[j]) / (s[j + 1] - s[j])
        if np.linalg.norm(b - a) < (v - u) - 1e-3 and ok(a) and ok(b) and smooth.segment_ok(a, b, ok, step):
            P = np.vstack([P[:i + 1], a, b, P[j + 1:]])
            P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-9]]
    return P


def _as_result(qs, dist_fn, cbf, r1):
    """Gói một đường của shape_opt thành LineResult như follow_path."""
    d, pair, d_arm, p_arm = cbf_qp.path_clearance(qs, dist_fn)
    m = np.array([kin.joint_margins_deg(q) for q in qs])
    r = kin.LineResult(True, list(qs), 1.0, "", max_jump=float(np.max(np.abs(np.diff(qs, axis=0)))), min_margin_deg=float(m.min()),
                       min_j7_margin_deg=float(m[:, 6].min()), min_clear=d_arm, min_clear_pair=p_arm)
    r.info.update({**r1.info, "method": "shape", "d_min": d, "d_min_pair": pair, "h_min": None if d is None else d - cbf.d_safe,
                   "dev_max_deg": 0.0, "progress": 1.0, "near_at_end": [], "err_end_deg": 0.0, "steps": len(qs) - 1, "n": len(qs) - 1})
    return r


# ------------------------------------------------------------------ ghép ba tầng
def plan(q0, q1, dist_fn, cbf: cbf_qp.CBFParams, boxes=(), hang=0.0, ok=None, secondary=None, prm: PlanParams | None = None,
         seed=0, only_tree=False, shape: Shape | None = None, stop=lambda: False):
    """Đường từ q0 tới q1 cách mọi vật cản >= d_s. ok(q): hợp lệ nhanh (khoảng cách >= d_s); None: suy từ dist_fn.
    shape: có thì uốn đường (xem đầu file) và chọn theo thời gian chạy.
    stop() -> bool: bên gọi không cần đường này nữa, trả về sớm (r = None).
    only_tree: bỏ tầng 1, 2 (lần thử lại sau khi tầng dưới đã cho đường không dùng được)."""
    prm = prm or PlanParams()
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    ok = ok or (lambda q: _room(dist_fn, q, cbf) >= -1e-4)
    t0 = time.perf_counter()
    out = Plan(None)

    def done(r, tier, how):
        if shape is not None and not out.shaped:                     # đường của ba tầng: uốn lại, chỉ nhận khi nhanh hơn
            q, inf = shape_opt.optimise(r.qs, dist_fn, cbf, shape.path_ok, shape.cost, bound=bound) if r is not None else (None, {})
            out.cost = inf.get("cost_out", 0.0)
            if inf.get("used"):
                r, out.shaped = _as_result(q, dist_fn, cbf, r1), True
        out.r, out.tier, out.how, out.t = r, tier, how, time.perf_counter() - t0
        return out

    def follow(P, **kw):
        return cbf_qp.follow_path(np.asarray(P), dist_fn, cbf, secondary=secondary, **kw)

    bound = shape.cost(np.array([q0, q1])) if shape is not None else 0.0
    r1 = out.r1 = follow([q0, q1], stuck_s=0.8)
    out.times["t1"] = time.perf_counter() - t0
    if r1.ok and not only_tree:
        return done(r1, 1, "thẳng")
    p0, p1 = kin.fk(q0)[:3, 3], kin.fk(q1)[:3, 3]
    poses = [x for b in (blockers(r1, boxes, p0, p1) if boxes else []) for x in via_poses(q0, q1, b, hang, prm)]
    if not poses:
        poses = via_poses(q0, q1, None, hang, prm)
    rng = np.random.default_rng(seed)

    if shape is not None and not only_tree:
        ts, best = time.perf_counter(), None
        seeds = [("thẳng", [q0, q1])] + [(n, [q0, qv, q1]) for _, n, qv in via_candidates(q0, q1, poses, dist_fn, cbf.d_safe, ok)]
        for name, P in seeds[:prm.max_shape]:
            if stop():
                return done(None, 0, "bỏ")
            out.n_shape += 1
            q, inf = shape_opt.optimise(smooth.densify(P), dist_fn, cbf, shape.path_ok, shape.cost, valid=False, bound=bound)
            if q is not None and (best is None or inf["cost_out"] < best[0]):
                best = (inf["cost_out"], name, q)
            if best is not None and (shape.urgent or best[0] <= bound * 1.05) or time.perf_counter() - ts > prm.t_shape:
                break
        out.times["shape"] = time.perf_counter() - ts
        if best is not None:
            out.shaped, out.cost = True, best[0]
            return done(_as_result(best[2], dist_fn, cbf, r1), 2, best[1])

    def by_via():
        """Tầng 2: CBF-QP bám q0 -> q_v -> q1, lấy điểm vòng đầu tiên đi được (danh sách đã xếp theo chi phí)."""
        t2 = time.perf_counter()
        try:
            for _, name, qv in via_candidates(q0, q1, poses, dist_fn, cbf.d_safe, ok)[:prm.max_via]:
                if stop() or time.perf_counter() - t2 > prm.t_via:
                    return None
                out.n_via += 1
                r = follow([q0, qv, q1], stuck_s=0.8)
                if r.ok:
                    r2 = follow(shorten(r.qs, ok, rng, prm.n_short))
                    return (r2 if r2.ok else r), 2, name
            return None
        finally:
            out.times["t2"] = time.perf_counter() - t2

    def by_tree():
        """Tầng 3: CBF-RRT, vài lời giải, lấy đường ngắn nhất đi được."""
        t3, best_t = time.perf_counter(), None
        sols, t_end = [], t3 + prm.t_tree
        while len(sols) < (1 if shape is not None and shape.urgent else prm.n_sol) and time.perf_counter() < t_end:
            P, n = tree_search(q0, q1, dist_fn, cbf, poses, prm, rng, t_end, ok, stop)
            out.n_sample += n
            if P is None:
                break
            sols.append(shorten(P, ok, rng, prm.n_short))
            t_end = min(t_end, max(time.perf_counter(), t3 + prm.t_more))
        out.times["t3"] = time.perf_counter() - t3
        how, sols = f"{len(sols)} lời giải, {out.n_sample} mẫu", sorted(sols, key=smooth.path_len)
        if shape is not None:                                        # uốn thẳng từ lời giải của cây; bám đường (follow) dễ kẹt khi xuất phát sát vật
            for P in sols:
                q, inf = shape_opt.optimise(smooth.densify(P), dist_fn, cbf, shape.path_ok, shape.cost, valid=False, bound=bound)
                if q is None and shape.path_ok(smooth.densify(P)):
                    q = smooth.densify(P)
                    inf["cost_out"] = shape.cost(q)
                if q is not None and (best_t is None or inf["cost_out"] < best_t[0]):
                    best_t = (inf["cost_out"], q)
                if best_t is not None and shape.urgent:
                    break
            if best_t is not None:
                out.shaped, out.cost = True, best_t[0]
                return _as_result(best_t[1], dist_fn, cbf, r1), 3, how
        for P in sols:
            r = follow(P)
            if r.ok:
                return r, 3, how
        return None

    # có uốn đường thì cây đi trước: các điểm vòng vừa được thử ở bước uốn rồi, còn đường dài của cây sẽ được uốn lại
    order = (by_tree,) if only_tree else (by_tree, by_via) if shape is not None else (by_via, by_tree)
    for stage in order:
        got = stage()
        if got is not None:
            return done(*got)
    return done(None, 0, "kẹt")
