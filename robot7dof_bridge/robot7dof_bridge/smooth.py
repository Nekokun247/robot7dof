"""Làm mượt đường đi xa (giai đoạn 2, 12/12/2026) — chạy SAU bộ lọc CBF-QP, trên đường khớp đã an toàn.

Vì sao: đường OMPL + CBF-QP có nhiều chỗ gấp khúc (OMPL nối các điểm ngẫu nhiên; ràng buộc CBF bật / tắt làm hướng
vận tốc đổi đột ngột). Bridge lập lại luật thời gian theo độ cong của đường (bậc 5 / chữ S, giới hạn bằng đỉnh vận tốc
và gia tốc) nên chỗ gấp kéo cả đoạn chậm hẳn: đường 4.1 s theo MovePose có thể thành 8–11 s khi chạy.

Hai bước, mỗi bước đều KIỂM TRA LẠI khoảng cách trên đường mới (lấy mẫu ≤ step_deg mỗi khớp), không đạt thì giữ đường cũ:
  1) cắt tắt (shortcut) tham lam: từ điểm i nối thẳng (trong không gian khớp) tới điểm j xa nhất còn hợp lệ;
  2) bo góc Chaikin: mỗi lần cắt mọi góc ở 1/4 và 3/4 cạnh (hội tụ về B-spline bậc 2, liên tục C1), tối đa n lần.
"Hợp lệ" = không va chạm, khoảng cách tới vật cản ≥ d_world và giữa các khâu ≥ d_self — hai ngưỡng do lớp gọi đặt
bằng min(d_s, khoảng cách nhỏ nhất của chính đường cũ) nên làm mượt không bao giờ làm giảm biên an toàn so với đường cũ.
Module không phụ thuộc ROS: ok(q) do lớp gọi cung cấp (trong hệ thống: geom.SceneGeom.clear_of)."""
from __future__ import annotations

import math

import numpy as np

STEP = math.radians(0.5)


def densify(qs, step=STEP):
    """Chèn điểm để mỗi khớp đổi không quá `step` rad giữa hai điểm liên tiếp."""
    qs = np.asarray(qs, float)
    out = [qs[0]]
    for a, b in zip(qs[:-1], qs[1:]):
        n = max(1, int(math.ceil(np.max(np.abs(b - a)) / step)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * (k / n))
    return np.array(out)


def segment_ok(a, b, ok, step=STEP):
    n = max(1, int(math.ceil(np.max(np.abs(b - a)) / step)))
    # kiểm từ giữa ra hai đầu: đoạn hỏng thường hỏng ở giữa -> thoát sớm
    order = sorted(range(1, n), key=lambda k: abs(k - n / 2))
    return all(ok(a + (b - a) * (k / n)) for k in order)


def path_ok(qs, ok, step=STEP):
    """Mọi đỉnh VÀ mọi điểm giữa hai đỉnh. Tới 24/12/2026 chỉ xét điểm giữa (segment_ok bỏ hai đầu) nên cung bo góc, vốn dày
    hơn `step`, gần như không được kiểm: đường đã lọc cách tường ≥ 10 mm còn 7 mm (có lượt 1 mm) sau khi làm mượt."""
    qs = np.asarray(qs, float)
    return all(ok(q) for q in qs) and all(segment_ok(a, b, ok, step) for a, b in zip(qs[:-1], qs[1:]))


def path_ok_ends(qs, ok, d_need, d0, d1, clear_fn, step=STEP, w=0.15):
    """Như path_ok, nhưng khi tư thế đầu / đích vốn đã gần vật hơn d_need (d0, d1) thì trong w đầu (cuối) chiều dài chỉ đòi mức tăng dần từ
    d0 (d1) lên d_need, theo 4 bậc. clear_fn(d) -> ok(q) với ngưỡng d. Phần giữa vẫn kiểm bằng ok."""
    qs = densify(qs, step)
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))]
    s /= max(s[-1], 1e-9)
    todo = np.ones(len(qs), bool)
    for u, d in ((s, d0), (1.0 - s, d1)):
        if d >= d_need:
            continue
        for k in range(4):
            m = todo & (u >= w * k / 4) & (u < w * (k + 1) / 4)
            f = clear_fn(d - 1e-3 + (d_need - d) * k / 4)
            if not all(f(q) for q in qs[m]):
                return False
            todo &= ~m
    return all(ok(q) for q in qs[todo])


def shortcut(qs, ok, step=STEP):
    """Cắt tắt tham lam: các đỉnh của đường gấp khúc mới (luôn giữ điểm đầu, điểm cuối)."""
    qs = np.asarray(qs, float)
    n = len(qs)
    keep = [0]
    i = 0
    while i < n - 1:
        lo, hi, best = i + 1, n - 1, i + 1
        if segment_ok(qs[i], qs[hi], ok, step):
            best = hi
        else:                                   # tìm nhị phân điểm xa nhất nối thẳng được (không bảo đảm xa nhất)
            while lo <= hi:
                mid = (lo + hi) // 2
                if segment_ok(qs[i], qs[mid], ok, step):
                    best, lo = mid, mid + 1
                else:
                    hi = mid - 1
        keep.append(best)
        i = best
    return qs[keep]


def chaikin(poly, n_iter):
    P = np.asarray(poly, float)
    for _ in range(n_iter):
        if len(P) < 3:
            break
        Q = [P[0]]
        for a, b in zip(P[:-1], P[1:]):
            Q.append(0.75 * a + 0.25 * b)
            Q.append(0.25 * a + 0.75 * b)
        Q.append(P[-1])
        P = np.array(Q)
    return P


def turn_deg(qs):
    """Tổng góc đổi hướng (độ) dọc đường gấp khúc trong không gian khớp — thước đo "gấp khúc"."""
    d = np.diff(np.asarray(qs, float), axis=0)
    d = d[np.linalg.norm(d, axis=1) > 1e-9]
    if len(d) < 2:
        return 0.0
    u = d / np.linalg.norm(d, axis=1)[:, None]
    c = np.clip(np.sum(u[:-1] * u[1:], axis=1), -1.0, 1.0)
    return float(np.degrees(np.sum(np.arccos(c))))


def max_turn_deg(qs):
    """Góc đổi hướng lớn nhất tại một điểm (độ) — góc nhọn nhất mà bộ lập thời gian phải đi qua."""
    d = np.diff(np.asarray(qs, float), axis=0)
    d = d[np.linalg.norm(d, axis=1) > 1e-9]
    if len(d) < 2:
        return 0.0
    u = d / np.linalg.norm(d, axis=1)[:, None]
    return float(np.degrees(np.max(np.arccos(np.clip(np.sum(u[:-1] * u[1:], axis=1), -1.0, 1.0)))))


def path_len(qs):
    return float(np.sum(np.linalg.norm(np.diff(np.asarray(qs, float), axis=0), axis=1)))


def blend_corners(poly, ok, step=STEP, frac=0.4, frac_min=0.03, max_rad=math.radians(20.0), n_samp=None):
    """Bo từng góc bằng cung Bézier bậc 2: thay đỉnh v (giữa a, b) bằng đường cong từ v + c(a − v) tới v + c(b − v),
    điểm điều khiển v (tiếp tuyến liên tục, C1). c bắt đầu ở frac (≤ max_rad theo chiều dài cạnh), không hợp lệ thì
    giảm một nửa tới frac_min; vẫn không được thì giữ góc nhọn. Trả về (đường mới, số góc đã bo)."""
    P = np.asarray(poly, float)
    if len(P) < 3:
        return P, 0
    out = [P[0]]
    n_ok = 0
    for i in range(1, len(P) - 1):
        a, v, b = out[-1], P[i], P[i + 1]
        la, lb = np.linalg.norm(a - v), np.linalg.norm(b - v)
        c = min(frac, max_rad / max(la, 1e-9), max_rad / max(lb, 1e-9), 0.5)
        done = False
        while c >= frac_min:
            pa, pb = v + c * (a - v), v + c * (b - v)
            m = n_samp or max(4, int(math.ceil(np.max(np.abs(pb - pa)) / step)) + 2)
            s_ = np.linspace(0.0, 1.0, m)[:, None]
            curve = (1 - s_) ** 2 * pa + 2 * s_ * (1 - s_) * v + s_ ** 2 * pb
            if path_ok(curve, ok, step):
                out.extend(curve)
                n_ok += 1
                done = True
                break
            c *= 0.5
        if not done:
            out.append(v)
    out.append(P[-1])
    return np.array(out), n_ok


def smooth_path(qs, ok, n_chaikin=4, step=STEP, ok_strict=None):
    """Trả về (đường mới dày điểm, thông tin). Đường mới luôn hợp lệ theo ok(); không làm được thì trả đường cũ.
    Bo góc: Chaikin toàn đường nếu hợp lệ (đường thoáng), không thì bo từng góc (Bézier, cỡ cung tự giảm).
    Lưu ý: shortcut giữ cạnh i -> i+1 của đường cũ mà không kiểm (đường cũ đã hợp lệ theo ok)."""
    qs = np.asarray(qs, float)
    info = {"len_in": path_len(qs), "turn_in": turn_deg(qs), "kink_in": max_turn_deg(qs), "n_vertex": len(qs), "chaikin": 0, "blend": 0,
            "used": False}
    if len(qs) < 3:
        return qs, info
    # cắt tắt với ngưỡng chặt hơn (ok_strict, vd. + 3 mm): đỉnh mới còn khoảng trống để bo góc vào phía trong;
    # chỗ đường cũ vốn sát biên thì giữ nguyên điểm của đường cũ (cạnh i -> i+1 của đường cũ luôn được giữ)
    poly = shortcut(qs, ok_strict or ok, step)
    info["n_vertex"] = len(poly)
    best = None
    for k in range(1, n_chaikin + 1):          # bo góc dần; dừng ở lần cuối còn hợp lệ
        cand = chaikin(poly, k)
        if not path_ok(cand, ok, step):
            break
        best, info["chaikin"] = cand, k
    if best is None:
        best, info["blend"] = blend_corners(poly, ok, step)
    out = densify(best, step)
    info.update(len_out=path_len(out), turn_out=turn_deg(out), kink_out=max_turn_deg(out), used=True)
    return out, info
