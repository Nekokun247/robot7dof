"""Chọn hướng né vật cản động: thử trước 80 cách chuyển động khớp và lấy cách giữ tay xa vật nhất (numpy thuần, không phụ thuộc ROS).

Vì sao cần: ràng buộc CBF chỉ nhìn chu kỳ hiện tại. Vật đi vào giữa khuỷu và đầu công cụ thì lùi khỏi khâu này là tiến về khâu kia; hai hàng ràng
buộc cãi nhau, biến chùng tăng, robot gần như đứng yên cho tới lúc bị chạm (test/dyn_bench.py, 26/12/2026: vật chỉ 0.1 m/s vẫn chạm 8/30 ca).
Muốn thoát phải chọn SỚM một hướng đi hẳn ra ngoài, ví dụ nhấc cả tay lên. Cách làm như cửa sổ động (DWA) của robot tự hành, nhưng trong không gian khớp:

    với mỗi mẫu u (đứng yên, chạy nhanh về đích, mọi tổ hợp -1 / 0 / +1 của J1..J4):
        cho robot chạy theo u với đúng trần vận tốc và gia tốc trong HORIZON giây, vật cản đi thẳng đều
        điểm(u) = min(khoảng cách nhỏ nhất trên cả đoạn, D_OK) - phạt quãng đi - phạt xa đích - phạt sát giới hạn khớp
Mẫu tốt nhất cho vận tốc tham chiếu của QP. QP vẫn giữ mọi ràng buộc CBF, SSM, tự va chạm và giới hạn khớp: chọn sai mẫu chỉ làm né kém đi.

Khoảng cách ở đây dùng chuỗi mặt cầu của safety.py (bao ngoài mesh, thiên về an toàn), tính cả 82 mẫu x 5 mốc trong một lần: ~2 ms."""
from __future__ import annotations

import itertools
import math

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.safety import SPHERE_CHAIN, _n_spheres

HORIZON = np.array([0.15, 0.35, 0.6, 0.9, 1.3])     # s: các mốc kiểm khoảng cách của mỗi mẫu
D_OK = 0.12                # m: xa hơn mức này là đủ, không cần xa thêm
D_ON = 0.08                # m: đứng yên / đi tiếp mà dự đoán còn gần hơn mức này thì mới né
D_KEEP = 0.012             # m: mẫu khác phải tốt hơn mẫu đang chạy chừng này mới đổi, tránh lắc qua lại
W_MOVE = 0.010             # m trên rad: phạt quãng khớp phải đi
W_GOAL = 0.015             # m trên rad: phạt rời xa đích, để còn đường quay lại
LIM_RAD, W_LIM = 0.35, 0.10     # còn cách giới hạn khớp dưới LIM_RAD thì phạt W_LIM (m trên rad): chạy vào góc cùng là hết đường né
W_CBF = 0.5                # m trên m/s: phạt mẫu đi ngược ràng buộc CBF đang có. Không có phần này thì mẫu kéo một đằng, QP kéo một nẻo, tay lùi chậm hẳn
N_STATIC = 16              # số mẫu đầu bảng được kiểm thêm vật tĩnh và tự va chạm (mesh)
STAND, GO = 0, 1           # chỉ số hai mẫu đầu: đứng yên; chạy nhanh về đích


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
    R, p = np.broadcast_to(np.eye(3), Q.shape[:-1] + (3, 3)), np.zeros(Q.shape[:-1] + (3,))
    for i in range(kin.N):
        ca, sa = kin._CA[i], kin._SA[i]
        p = p + np.einsum("...ij,j->...i", R, np.array([kin._A[i], -sa * kin._D[i], ca * kin._D[i]]))
        L = np.zeros(Q.shape[:-1] + (3, 3))
        c, s = ct[..., i], st[..., i]
        L[..., 0, 0], L[..., 0, 1] = c, -s
        L[..., 1, 0], L[..., 1, 1], L[..., 1, 2] = s * ca, c * ca, -sa
        L[..., 2, 0], L[..., 2, 1], L[..., 2, 2] = s * sa, c * sa, ca
        R = R @ L
        O[..., i + 1, :] = p
    O[..., 8, :] = p + kin.D_TOOL * R[..., :, 2]
    a, b, u, _ = chain
    return (1.0 - u) * O[..., a, :] + u * O[..., b, :]


class EscapePlanner:
    """step() trả về (tên mẫu, vận tốc khớp tham chiếu) khi cần né, None khi đi tiếp hoặc đứng yên đều ổn.

    boxes(times) -> [(tâm (mốc, 3), nửa cạnh (mốc, 3), R)] các vật cản động dự đoán, hệ base."""

    def __init__(self, v_max, a_max, d_static=0.012):
        self.v_max, self.a_max, self.d_static = np.asarray(v_max, float), np.asarray(a_max, float), d_static
        self.names, self.U = primitives()
        self.chain = _chain()
        self.cur = None                    # chỉ số mẫu đang chạy

    def reset(self):
        self.cur = None

    def distance(self, Q, boxes):
        """Khoảng cách nhỏ nhất theo thời gian của từng mẫu. Q (n, mốc, 7) -> (n,)."""
        C, r = batch_spheres(Q, self.chain), self.chain[3]
        best = np.full(len(Q), math.inf)
        for c, half, R in boxes:
            P = np.abs((C - c[None, :, None, :]) @ R) - half[None, :, None, :]
            d = np.linalg.norm(np.maximum(P, 0.0), axis=-1) + np.minimum(P.max(axis=-1), 0.0) - r
            best = np.minimum(best, d.min(axis=(1, 2)))
        return best

    def step(self, q, qd, boxes, static=None, v_path=None, goal=None, rows=None):
        """static(q) -> khoảng cách tĩnh / tự va chạm (m). v_path: vận tốc khớp nếu đi tiếp theo đường (None: đang bị giữ, không được đi tiếp).
        rows = (A, b): các hàng CBF vật cản động của chu kỳ trước, A q̇ >= b."""
        q, qd = np.asarray(q, float), np.asarray(qd, float)
        U = self.U.copy()
        if goal is not None:
            u = (goal - q) / self.v_max
            U[GO] = u / max(float(np.max(np.abs(u))), 1.0)
        V = U * self.v_max
        if v_path is not None:
            V = np.vstack([V, v_path])
        Q = rollout(q, qd, V, self.a_max, HORIZON)
        d = self.distance(Q, boxes)
        limit = D_ON if self.cur is None else D_OK
        if (d[-1] if v_path is not None else d[STAND]) >= limit:
            self.reset()
            return None
        d, Q = d[:len(U)], Q[:len(U)]
        end = Q[:, -1]
        s = np.minimum(d, D_OK) - W_MOVE * np.linalg.norm(end - q, axis=1)
        if goal is not None:
            s = s - W_GOAL * np.linalg.norm(end - goal, axis=1)
        s = s - W_LIM * np.sum(np.maximum(LIM_RAD - np.minimum(end - kin.Q_MIN, kin.Q_MAX - end)[:, :4], 0.0), axis=1)
        if rows is not None and len(rows[1]):
            s = s - W_CBF * np.max(np.maximum(rows[1][None] - V[:len(U)] @ rows[0].T, 0.0), axis=1)
        if self.cur is not None:
            s[self.cur] += D_KEEP
        order = np.argsort(-s)
        pick = order[0]
        if static is not None:                                # đi hướng đó mà vướng vật tĩnh / tự va chạm thì QP sẽ chặn: lấy mẫu kế tiếp
            pick = next((k for k in order[:N_STATIC] if k == STAND or static(Q[k, 2]) >= self.d_static), order[0])
        self.cur = int(pick)
        return self.names[pick], V[pick]
