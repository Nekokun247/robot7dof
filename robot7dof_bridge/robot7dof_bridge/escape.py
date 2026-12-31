"""Chọn hướng né vật cản động: thử trước 80 cách chuyển động khớp và lấy cách giữ tay xa vật nhất (numpy thuần, không phụ thuộc ROS).

Vì sao cần: ràng buộc CBF chỉ nhìn chu kỳ hiện tại. Vật đi vào giữa khuỷu và đầu công cụ thì lùi khỏi khâu này là tiến về khâu kia; hai hàng ràng
buộc cãi nhau, biến chùng tăng, robot gần như đứng yên cho tới lúc bị chạm (test/dyn_bench.py, 26/12/2026: vật chỉ 0.1 m/s vẫn chạm 8/30 ca).
Muốn thoát phải chọn SỚM một hướng đi hẳn ra ngoài, ví dụ nhấc cả tay lên. Cách làm như cửa sổ động (DWA) của robot tự hành, nhưng trong không gian khớp:

    với mỗi mẫu u (đứng yên, chạy nhanh về đích, mọi tổ hợp -1 / 0 / +1 của J1..J4):
        cho robot chạy theo u với đúng trần vận tốc và gia tốc trong HORIZON giây, vật cản đi thẳng đều
        điểm(u) = min(khoảng cách nhỏ nhất trên cả đoạn, D_OK) + thưởng chạm muộn hơn - phạt quãng đi - phạt xa đích - phạt sát giới hạn khớp
Né ÊM (28/12/2026): robot thật giật mạnh vì mẫu nào cũng chạy hết tốc độ và 30 ms lại có thể đổi hướng. Nay:
    1. chọn hướng, có phạt đổi vận tốc so với vận tốc đang có (W_DV) nên không đổi hướng khi hướng cũ vẫn dùng được;
    2. với vài hướng tốt nhất, thử thêm các mức chậm hơn (SCALES) và lấy mức chậm vẫn giữ đủ khoảng cách: vật chậm thì né chậm;
    3. thử với gia tốc êm (a_soft) trước, dự đoán không kịp (< D_HURRY) mới dùng gia tốc lớn nhất.
Mẫu tốt nhất cho vận tốc tham chiếu của QP, qua bộ làm êm Smoother. QP vẫn giữ mọi ràng buộc CBF, SSM, tự va chạm và giới hạn khớp: chọn sai mẫu chỉ làm né kém đi.

Khoảng cách ở đây dùng chuỗi mặt cầu của safety.py (bao ngoài mesh, thiên về an toàn), tính cả 82 mẫu x 5 mốc trong một lần: ~2 ms."""
from __future__ import annotations

import itertools
import math

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.safety import SPHERE_CHAIN, _n_spheres

HORIZON = np.array([0.2, 0.5, 0.9, 1.4, 2.0, 2.6])     # s: các mốc kiểm khoảng cách của mỗi mẫu. Tới 27/12 là 1.3 s: né chậm thì nhìn vậy quá gần
SUB_S = 0.21               # s: giữa hai mốc cách nhau hơn mức này thì nội suy thêm. Tới lượt 3 (31/12/2026) chỉ xét đúng 6 mốc: vật 0.3 m/s đi 15-18 cm giữa hai mốc,
#                            hơn bề dày tay + vật, nên có mẫu "cách 30 mm" mà thật ra vật đi xuyên qua tay ở giữa (dự đoán hơn thật tới 85 mm, 1/10 số lần > 43 mm)
D_OK = 0.12                # m: xa hơn mức này là đủ, không cần xa thêm
D_ON = 0.08                # m: đứng yên / đi tiếp mà dự đoán còn gần hơn mức này thì mới né
D_KEEP = 0.012             # m: mẫu khác phải tốt hơn mẫu đang chạy chừng này mới đổi, tránh lắc qua lại
D_HURRY = 0.05             # m: chạy êm mà dự đoán còn gần hơn mức này thì dùng hết gia tốc
W_DV = 0.03                # m trên rad/s: phạt đổi vận tốc khớp
W_V = 0.02                 # m trên rad/s: phạt tốc độ, để vật chậm thì né chậm
SCALES = (0.2, 0.4, 0.7)   # các mức chậm hơn được thử cho N_SLOW hướng tốt nhất
N_SLOW = 8
REFINE_N = 12              # số mẫu đầu bảng được tính thêm các điểm giữa hai mốc trong một lượt
SOON_S = 1.4               # s: sẽ tới sát (< D_HURRY) trong ngần này giây thì phải gấp
CLEAR_N = 40               # số lần chọn liên tiếp (30 ms) thấy đường trống mới thôi né: tránh chạy - dừng - chạy. Tới 31/12/2026 là 10 (0.3 s = 3 khung
#                            ảnh): dự đoán xa 2.6 s rung theo nhiễu vận tốc camera nên vừa thôi né lại né. 40 (1.2 s): số lần chạy lại 3.5 / 2.8 / 2.5 ->
#                            3.2 / 2.5 / 2.0 mỗi lượt ở 0.1 / 0.2 / 0.3 m/s, khoảng cách không đổi, lượt chạy dài thêm 0.1-0.8 s (40 ca mỗi tốc độ)
D_TOUCH = 0.02             # m: gần hơn mức này coi như bị chạm, khi tính giờ bị chạm
W_LATE = 0.10              # m trên s: thưởng mỗi giây chưa bị chạm. Mẫu nào không bị chạm trong cả tầm nhìn đều được như nhau, nên còn né được thì không đổi gì.
#                            Vật lao vào vai / khuỷu thì đường đi thẳng dự đoán của nó xuyên qua đế, mẫu nào cũng "bị chạm": trước 31/12/2026 chúng chỉ hơn kém
#                            nhau tiền phạt quãng đi, "đứng yên" thắng và robot đứng nhìn vật tới gần 0.6 s. Đo trên 175 ca loop_suite: hơn > 5 mm ở 46 ca,
#                            kém ở 15 ca, số ca chạm 7 -> 5, số ca gần hơn 40 mm 39 -> 26
W_MOVE = 0.010             # m trên rad: phạt quãng khớp phải đi
W_GOAL = 0.015             # m trên rad: phạt rời xa đích, để còn đường quay lại
LIM_RAD, W_LIM = 0.35, 0.10     # còn cách giới hạn khớp dưới LIM_RAD thì phạt W_LIM (m trên rad): chạy vào góc cùng là hết đường né
W_CBF = 0.5                # m trên m/s: phạt mẫu đi ngược ràng buộc CBF đang có. Không có phần này thì mẫu kéo một đằng, QP kéo một nẻo, tay lùi chậm hẳn
N_STATIC = 16              # số mẫu đầu bảng được kiểm thêm vật tĩnh và tự va chạm (mesh)
STAND, GO = 0, 1           # chỉ số hai mẫu đầu: đứng yên; chạy nhanh về đích


def _between(times):
    """(mốc trước, tỉ lệ) của các điểm xét thêm GIỮA hai mốc, và điểm đầu tiên của mỗi mốc (điểm giữa mốc j-1 và j thuộc mốc j)."""
    a, w, first = [], [], [0]
    for j in range(1, len(times)):
        first.append(len(a))
        n = max(int(math.ceil((times[j] - times[j - 1]) / SUB_S)), 1)
        for i in range(1, n):
            a.append(j - 1), w.append(i / n)
    return np.array(a), np.array(w), first + [len(a)]


_MID_A, _MID_W, _MID_FIRST = _between(HORIZON)


def primitives():
    """(tên, hướng khớp chuẩn hoá theo trần vận tốc). Hàng 0: đứng yên; hàng 1: chạy về đích, tính lại mỗi lần."""
    names, U = ["đứng yên", "vượt lên trước"], [np.zeros(kin.N), np.zeros(kin.N)]
    for c in itertools.product((0.0, 1.0, -1.0), repeat=4):
        if any(c):
            names.append(" ".join(f"J{j + 1}{'+' if s > 0 else '-'}" for j, s in enumerate(c) if s))
            U.append(np.r_[c, 0.0, 0.0, 0.0])
    return names, np.array(U)


def rollout(q, qd, V, a_max, times):
    """Góc khớp (n mẫu, mốc, 7) khi vận tốc đi từ qd tới từng hàng của V với gia tốc a_max từng khớp rồi giữ đều."""
    V = np.atleast_2d(np.asarray(V, float))[:, None, :]
    t = np.asarray(times, float)[None, :, None]
    ta = np.minimum(t, np.abs(V - qd) / a_max)
    return np.clip(q + qd * ta + 0.5 * np.sign(V - qd) * a_max * ta ** 2 + V * (t - ta), kin.Q_MIN, kin.Q_MAX)


def _chain():
    """Tâm mặt cầu = (1-u) x gốc hệ a + u x gốc hệ b. Bỏ khâu 1: chỉ xoay tại chỗ quanh trục đế, không né được."""
    a, b, u, r = [], [], [], []
    for (fa, fb, rad, k), n in zip(SPHERE_CHAIN, _n_spheres(SPHERE_CHAIN, 0.04)):
        if k >= 2:
            for w in np.linspace(0.0, 1.0, n + 1):
                a.append(fa), b.append(fb), u.append(w), r.append(rad)
    return np.array(a), np.array(b), np.array(u)[:, None], np.array(r)


def batch_spheres(Q, chain):
    """Tâm các mặt cầu (..., m, 3) cho cả mảng góc khớp Q (..., 7), hệ base."""
    Q = np.asarray(Q, float)
    th = Q + kin._OFF
    ct, st = np.cos(th), np.sin(th)
    O = np.zeros(Q.shape[:-1] + (9, 3))                       # gốc hệ 0..7 và đầu công cụ
    x, y, z = (np.broadcast_to(e, Q.shape[:-1] + (3,)) for e in np.eye(3))            # ba cột của ma trận xoay
    p = np.zeros(Q.shape[:-1] + (3,))
    for i in range(kin.N):
        ca, sa, c, s = kin._CA[i], kin._SA[i], ct[..., i, None], st[..., i, None]
        p = p + kin._A[i] * x + kin._D[i] * (ca * z - sa * y)
        w = ca * y + sa * z
        x, y, z = c * x + s * w, c * w - s * x, ca * z - sa * y
        O[..., i + 1, :] = p
    O[..., 8, :] = p + kin.D_TOOL * z
    a, b, u, _ = chain
    return (1.0 - u) * O[..., a, :] + u * O[..., b, :]


class Smoother:
    """Đưa vận tốc khớp tới vận tốc đích với gia tốc <= a và độ giật <= j, không vọt lố: gia tốc cho phép giảm dần theo căn của phần vận tốc
    còn thiếu nên về 0 đúng lúc tới đích (chữ S). Mỗi khớp một trạng thái (gia tốc đang có)."""

    def __init__(self, j_max, dt):
        self.j, self.dt = np.asarray(j_max, float), float(dt)
        self.a = np.zeros(kin.N)

    def step(self, v, v_goal, a_max, together=False):
        """together: mọi khớp cùng tỉ lệ (hướng chuyển động giữ nguyên), dùng khi phải đi đúng một đường thẳng."""
        if together:
            dv = v_goal - v
            m, j = float(np.max(np.abs(dv))), float(np.min(self.j))
            if m > 1e-12:
                jd = j * self.dt
                a = dv / m * min(float(np.min(a_max)), math.sqrt(jd * jd / 4.0 + 2.0 * j * m) - jd / 2.0)
                da = a - self.a
                return v + (self.a + da * min(1.0, jd / max(float(np.max(np.abs(da))), 1e-12))) * self.dt
        dv, jd = v_goal - v, self.j * self.dt
        # sqrt(2 j |dv|) có bù rời rạc nửa chu kỳ
        a = np.sign(dv) * np.minimum(a_max, np.sqrt(jd * jd / 4.0 + 2.0 * self.j * np.abs(dv)) - jd / 2.0)
        a = np.clip(a, self.a - jd, self.a + jd)
        return v + a * self.dt

    def accept(self, a):
        """Gia tốc thật sự đã ra lệnh (QP có thể đã sửa)."""
        self.a = np.asarray(a, float)


class EscapePlanner:
    """step() trả về (tên mẫu, vận tốc khớp tham chiếu, gia tốc cho phép) khi cần né, None khi đi tiếp hoặc đứng yên đều ổn.

    boxes(times) -> [(tâm (mốc, 3), nửa cạnh (mốc, 3), R)] các vật cản động dự đoán, hệ base."""

    def __init__(self, v_max, a_max, d_static=0.012, a_soft=None, t_jerk=0.0):
        self.v_max, self.a_max, self.d_static = np.asarray(v_max, float), np.asarray(a_max, float), d_static
        self.set_pace(self.a_max if a_soft is None else a_soft, t_jerk)
        self.names, self.U = primitives()
        self.chain = _chain()
        self._r32 = self.chain[3].astype(np.float32)
        self.cur = None                    # chỉ số mẫu đang chạy
        self.n_clear = 0

    def set_pace(self, a_soft, t_jerk):
        self.a_soft = np.minimum(a_soft, self.a_max)
        self.times = np.maximum(HORIZON - 0.5 * t_jerk, 0.0)      # độ giật có hạn làm robot chậm hơn mô hình gia tốc bậc thang nửa t_jerk

    def reset(self):
        self.cur, self.n_clear = None, 0

    def _spheres(self, Q):
        """Tâm mặt cầu xếp theo toạ độ trước: (3, n, mốc, m), số thực đơn (sai số < 0.1 µm)."""
        return np.moveaxis(batch_spheres(Q, self.chain), -1, 0).astype(np.float32)

    def _at(self, C, c, half, R):
        """Khoảng cách nhỏ nhất từ các mặt cầu C (3, n, k, m) tới một vật có tâm c (k, 3) ở k thời điểm -> (n, k)."""
        X = [C[i] - c[None, :, None, i].astype(np.float32) for i in range(3)]
        P = []
        for j in range(3):                                    # toạ độ trong hệ của hộp; bỏ các số 0 (hộp chỉ xoay quanh trục đứng)
            v = sum(X[i] * np.float32(R[i, j]) for i in range(3) if abs(R[i, j]) > 1e-9)
            P.append(np.abs(v) - half[None, :, None, j].astype(np.float32))
        out = [np.maximum(v, 0.0) for v in P]
        d = np.sqrt(out[0] ** 2 + out[1] ** 2 + out[2] ** 2) + np.minimum(np.maximum(np.maximum(P[0], P[1]), P[2]), 0.0) - self._r32
        return d.min(axis=2)

    def _marks(self, C, boxes):
        """Khoảng cách ở đúng các mốc: (n, mốc)."""
        return np.minimum.reduce([np.full(C.shape[1:3], math.inf)] + [self._at(C, c, h, R) for c, h, R in boxes])

    def _mids(self, C, boxes):
        """Khoảng cách nhỏ nhất ở các điểm xét thêm trước mỗi mốc: (n, mốc), vô cùng ở mốc không có điểm nào."""
        n = C.shape[2]
        out, k = np.full(C.shape[1:3], math.inf), _MID_FIRST[min(n, len(HORIZON))]
        if k == 0:
            return out
        a, w = _MID_A[:k], _MID_W[:k]
        C0 = C[:, :, a]
        Cm = C0 + (C[:, :, a + 1] - C0) * w[None, None, :, None].astype(np.float32)
        D = np.minimum.reduce([self._at(Cm, c[a] + (c[a + 1] - c[a]) * w[:, None], h[a] + (h[a + 1] - h[a]) * w[:, None], R) for c, h, R in boxes])
        for j in range(1, n):
            if _MID_FIRST[j + 1] > _MID_FIRST[j]:
                out[:, j] = D[:, _MID_FIRST[j]:_MID_FIRST[j + 1]].min(axis=1)
        return out

    def distances(self, Q, boxes):
        """Khoảng cách nhỏ nhất của từng mẫu trong khoảng từ mốc trước tới mỗi mốc. Q (n, mốc, 7) -> (n, mốc). Giữa hai mốc nội suy thẳng tâm mặt cầu và
        vật (cung tay quét trong 0.6 s lệch dây cung vài mm), không tính lại động học."""
        C = self._spheres(Q)
        return np.minimum(self._marks(C, boxes), self._mids(C, boxes)) if boxes else np.full(Q.shape[:2], math.inf)

    def distance(self, Q, boxes):
        """Khoảng cách nhỏ nhất theo thời gian của từng mẫu. Q (n, mốc, 7) -> (n,)."""
        return self.distances(Q, boxes).min(axis=1)

    @staticmethod
    def late(D):
        """Giờ bị chạm (s) của từng mẫu, D (n, mốc) từ distances(); không chạm trong cả tầm nhìn: mốc cuối."""
        hit, i = D < D_TOUCH, np.arange(len(D))
        k = np.where(hit.any(axis=1), hit.argmax(axis=1), D.shape[1] - 1)
        j = np.maximum(k - 1, 0)
        a, b = D[i, j], D[i, k]                               # chạm giữa hai mốc: nội suy
        u = np.where(hit[i, k] & (a > b), np.clip((a - D_TOUCH) / np.maximum(a - b, 1e-9), 0.0, 1.0), 1.0)
        return HORIZON[j] + u * (HORIZON[k] - HORIZON[j])

    def idle_distance(self, q, qd, v_path, boxes):
        """Khoảng cách nhỏ nhất dự đoán nếu đứng yên, hoặc cứ đi theo v_path: lấy cái nhỏ hơn. Trả về (trên cả tầm nhìn, trong SOON_S giây tới)."""
        V = np.vstack([np.zeros(kin.N), v_path])
        Q, k = rollout(q, qd, V, self.a_soft, self.times), int(np.sum(HORIZON <= SOON_S))
        return float(np.min(self.distance(Q, boxes))), float(np.min(self.distance(Q[:, :k], [(c[:k], h[:k], R) for c, h, R in boxes])))

    def step(self, q, qd, boxes, static=None, v_path=None, goal=None, rows=None):
        """static(q) -> khoảng cách tĩnh / tự va chạm (m). v_path: vận tốc khớp nếu đi tiếp theo đường (None: đang bị giữ, không được đi tiếp).
        rows = (A, b): các hàng CBF vật cản động của chu kỳ trước, A q̇ >= b."""
        q, qd = np.asarray(q, float), np.asarray(qd, float)
        U = self.U.copy()
        if goal is not None:
            u = (goal - q) / self.v_max
            U[GO] = u / max(float(np.max(np.abs(u))), 1.0)
        V = U * self.v_max
        idle = np.zeros(kin.N) if v_path is None else np.asarray(v_path, float)      # nếu không né thì làm gì: đi tiếp hoặc đứng yên
        d_idle = self.distance(rollout(q, qd, idle, self.a_soft, self.times), boxes)[0]
        if d_idle >= (D_ON if self.cur is None else D_OK):
            self.n_clear += 1
            if self.cur is None or self.n_clear >= CLEAR_N:
                self.reset()
                return None
        else:
            self.n_clear = 0
        for acc in (self.a_soft, self.a_max):
            pick, v, d = self._best(q, qd, V, acc, boxes, static, goal, rows, 1.0 if acc is self.a_soft else 0.3)
            if d >= D_HURRY:
                break
        self.cur = pick
        return self.names[pick], v, acc

    def _best(self, q, qd, V, acc, boxes, static, goal, rows, calm):
        """(chỉ số hướng, vận tốc, khoảng cách dự đoán) tốt nhất khi chạy với gia tốc acc.
        Các điểm xét thêm giữa hai mốc chỉ làm điểm số giảm, nên chỉ cần tính chúng cho mẫu đang đứng đầu tới khi mẫu đứng đầu đã được tính đủ: kết quả
        đúng như tính đủ cho mọi mẫu, tốn thêm khoảng 1/3 thời gian thay vì gấp đôi."""
        def rate(V, idx):
            Q = rollout(q, qd, V, acc, self.times)
            C = self._spheres(Q)
            D = self._marks(C, boxes)
            keep = D_KEEP * (idx == self.cur) if self.cur is not None else np.zeros(len(V))
            return [V, idx, Q, C, D, self._score(q, qd, V, Q, D, goal, rows, calm) + keep, np.ones(len(V), bool), keep]

        def leader(t):
            """Mẫu điểm cao nhất, đã tính đủ. t: bảng của rate()."""
            V, _idx, Q, C, D, s, todo, keep = t
            while True:
                k = int(np.argmax(np.where(np.isnan(s), -np.inf, s)))
                if not todo[k] or not np.isfinite(s[k]):            # điểm số hỏng (NaN): thôi, không lặp mãi
                    return k
                m = np.argsort(-np.where(todo, s, -np.inf))[:REFINE_N]
                m = m[todo[m]]
                D[m] = np.minimum(D[m], self._mids(C[:, m], boxes))
                s[m] = np.where(np.isfinite(s[m]), self._score(q, qd, V[m], Q[m], D[m], goal, rows, calm) + keep[m], s[m])
                todo[m] = False
        t = rate(V, np.arange(len(V)))
        leader(t)
        top = np.array([k for k in np.argsort(-t[5])[:N_SLOW] if k != STAND], int)
        if len(top):                                                # các mức chậm hơn của những hướng tốt nhất
            t = [np.concatenate(x, axis=1 if i == 3 else 0) for i, x in enumerate(zip(t, rate((V[top][:, None, :] * np.asarray(SCALES)[None, :, None]).reshape(-1, kin.N), np.repeat(top, len(SCALES)))))]
        pick = k = leader(t)
        idx, Q, s = t[1], t[2], t[5]
        if static is not None:                                # đi hướng đó mà vướng vật tĩnh / tự va chạm thì QP sẽ chặn: lấy mẫu kế tiếp
            for _ in range(N_STATIC):
                if k == STAND or static(Q[k, 2]) >= self.d_static:
                    pick = k
                    break
                s[k] = -np.inf
                k = leader(t)
        return int(idx[pick]), t[0][pick], float(t[4][pick].min())

    def _score(self, q, qd, V, Q, D, goal, rows, calm):
        end = Q[:, -1]
        s = np.minimum(D.min(axis=1), D_OK) + W_LATE * self.late(D) - W_MOVE * np.linalg.norm(end - q, axis=1) \
            - calm * (W_DV * np.linalg.norm(V - qd, axis=1) + W_V * np.linalg.norm(V, axis=1))
        if goal is not None:
            s = s - W_GOAL * np.linalg.norm(end - goal, axis=1)
        s = s - W_LIM * np.sum(np.maximum(LIM_RAD - np.minimum(end - kin.Q_MIN, kin.Q_MAX - end)[:, :4], 0.0), axis=1)
        if rows is not None and len(rows[1]):
            s = s - W_CBF * np.max(np.maximum(rows[1][None] - V @ rows[0].T, 0.0), axis=1)
        return s
