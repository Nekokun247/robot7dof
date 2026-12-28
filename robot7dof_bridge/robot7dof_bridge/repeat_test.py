"""Đo độ lặp lại của robot qua các lần homing, không cần marker và không dùng số đo của camera.

    ros2 run robot7dof_bridge repeat_test --xy 364 54              # đo một lần
    ros2 run robot7dof_bridge repeat_test --xy 364 54 --homing     # đo, và ghi rằng robot VỪA homing lại trước lần này
    ros2 run robot7dof_bridge repeat_test --xy 364 54 --yaw-x 90   # ép hướng kẹp ở lượt đo dọc x (90 hoặc -90); --yaw-y 0 hoặc 180
    ros2 run robot7dof_bridge repeat_test --show                   # chỉ xem bảng
    ros2 run robot7dof_bridge repeat_test --new                    # cất bảng cũ, bắt đầu đợt mới

Hộp luôn đặt đúng một chỗ theo vạch kẻ trên ván. Robot tới tọa độ --xy hai lần vuông góc, hạ kẹp MỞ quanh hộp rồi đứng yên (không kẹp); người
dùng đo khe hai bên. dx, dy = vị trí hộp theo robot − tọa độ gửi (mm); số âm = kẹp thật vượt quá hộp về phía dương.
--xy không cần đúng tuyệt đối (sai bao nhiêu thì mọi lần cộng thêm bấy nhiêu), nhưng phải GIỮ NGUYÊN ở mọi lần: chỉ so các lần với nhau."""
import argparse
import csv
import datetime
import math
import os

import numpy as np

from . import calib_approach, kin

PATH = os.path.expanduser("~/.ros/robot7dof_bridge/repeat_test.csv")
HEAD = ["time", "homing", "x", "y", "dx", "dy"] + [f"q{i}" for i in range(1, 8)] + ["yaw_x", "yaw_y"]      # yaw tay (°) lúc đo dọc x / y
SAME_MM = 1.0        # hai lần cách nhau không quá mức này: trong sai số đọc khe
DIFF_MM = 2.0        # cách nhau từ mức này: khác thật
FIT_MM = 0.8         # một khớp giải thích được độ dời nếu phần dư không quá mức này


def load(path=PATH):
    if not os.path.isfile(path):
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return [{"time": r["time"], **{k: float(r.get(k) or "nan") for k in HEAD[1:]}} for r in csv.DictReader(f)]


def append(row, path=PATH):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.isfile(path)
    if not new:
        with open(path, newline="", encoding="utf-8") as f:
            r = csv.DictReader(f)
            old = list(r) if r.fieldnames != HEAD else None
        if old is not None:                                # file của bản cũ, thiếu cột: ghi lại cho đủ
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, HEAD, restval="")
                w.writeheader()
                w.writerows(old)
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, HEAD)
        if new:
            w.writeheader()
        w.writerow(row)


def groups(rows):
    """Chia các lần đo theo lần homing: nhóm mới bắt đầu ở mỗi dòng homing = 1."""
    out = []
    for r in rows:
        if r["homing"] or not out:
            out.append([])
        out[-1].append(r)
    return out


def spread(pts):
    """Khoảng cách xa nhất giữa hai điểm (mm)."""
    P = np.asarray(pts, float).reshape(-1, 2)
    return max((float(np.linalg.norm(a - b)) for a in P for b in P), default=0.0)


def joint_fits(shift, q_deg):
    """Khớp nào lệch riêng nó thì hộp dời đúng `shift` (mm)? Trả về [(phần dư mm, khớp, góc °)] tăng dần. Đế robot song song trục world."""
    q, s = np.radians(q_deg), np.asarray(shift, float)
    p0, out = kin.fk(q)[:2, 3] * 1000.0, []
    for j in range(6):
        d = q.copy()
        d[j] += math.radians(0.5)
        g = -(kin.fk(d)[:2, 3] * 1000.0 - p0) / 0.5        # robot thật lệch +1° thì hộp (theo robot) dời ngược lại
        if np.linalg.norm(g) < 0.5:
            continue
        a = float(g @ s / (g @ g))
        out.append((float(np.linalg.norm(s - a * g)), j + 1, a))
    return sorted(out)


def report(rows):
    """Các dòng chữ của bảng và kết luận."""
    if not rows:
        return ["chưa có lần đo nào"]
    G, L = groups(rows), ["  lần  giờ       nhóm homing    dx      dy    yaw kẹp x / y"]
    yw = lambda v: f"{v:+.0f}°" if math.isfinite(v) else "?"  # noqa: E731
    n = 0
    for i, g in enumerate(G):
        for r in g:
            n += 1
            L.append(f"  {n:3d}  {r['time'][11:19]}  {i + 1:6d}      {r['dx']:+6.1f}  {r['dy']:+6.1f}    {yw(r.get('yaw_x', math.nan))} / {yw(r.get('yaw_y', math.nan))}")
    pts = [[(r["dx"], r["dy"]) for r in g] for g in G]
    inside = max(spread(p) for p in pts)
    mean = [np.mean(p, axis=0) for p in pts]
    between = spread(mean)
    has_rep = any(len(p) > 1 for p in pts)
    L.append(f"  trong cùng một lần homing: chênh nhiều nhất {inside:.1f} mm" if has_rep else
             "  chưa có hai lần đo trong cùng một lần homing: chưa biết phép đo lặp lại tốt tới đâu")
    if len(G) < 2:
        L.append("  mới có một nhóm: homing lại rồi đo thêm với --homing")
        return L
    L.append(f"  giữa các lần homing: chênh nhiều nhất {between:.1f} mm")
    if not has_rep:
        return L
    if inside >= DIFF_MM:
        L.append("  => CHƯA KẾT LUẬN: không homing mà đã chênh từ 2 mm. Kiểm cách đặt hộp, cách đo khe, rơ cơ khí.")
    elif between >= DIFF_MM and between > 2.0 * max(inside, SAME_MM / 2):
        L.append("  => HOMING KHÔNG LẶP LẠI: gốc robot đổi sau mỗi lần homing. Số bù cố định sẽ sai ở lần homing sau.")
        i, j = max(((i, j) for i in range(len(mean)) for j in range(i)), key=lambda t: float(np.linalg.norm(mean[t[0]] - mean[t[1]])))
        i, j = max(i, j), min(i, j)
        ok = [f for f in joint_fits(mean[i] - mean[j], [G[i][0][f"q{k}"] for k in range(1, 8)]) if f[0] <= FIT_MM]
        L.append(f"     nhóm {j + 1} -> {i + 1}: " + ("; ".join(f"J{k} lệch {a:+.2f}° (dư {e:.1f} mm)" for e, k, a in ok) if ok else
                 "không một khớp riêng lẻ nào giải thích được, có thể nhiều khớp cùng lệch"))
    elif between < DIFF_MM:
        L.append("  => HOMING LẶP LẠI trong 2 mm. Độ lệch còn lại là cố định, bù được một lần.")
    else:
        L.append("  => CHƯA RÕ: đo thêm mỗi nhóm một lần nữa.")
    return L


def main(args=None):
    ap = argparse.ArgumentParser(prog="repeat_test", description="độ lặp lại của robot qua các lần homing")
    ap.add_argument("--xy", type=float, nargs=2, metavar=("X", "Y"), help="tâm hộp trên ván (mm, hệ world); giữ nguyên ở mọi lần")
    ap.add_argument("--size", type=float, nargs=2, default=[28.0, 92.0], metavar=("RỘNG", "CAO"), help="hộp vuông (mm)")
    ap.add_argument("--homing", action="store_true", help="robot vừa homing lại trước lần đo này")
    ap.add_argument("--yaw-x", type=float, choices=(90.0, -90.0), help="hướng kẹp ở lượt đo dọc x (mặc định: tự chọn)")
    ap.add_argument("--yaw-y", type=float, choices=(0.0, 180.0), help="hướng kẹp ở lượt đo dọc y")
    ap.add_argument("--show", action="store_true", help="chỉ in bảng")
    ap.add_argument("--new", action="store_true", help="cất bảng cũ, bắt đầu đợt mới")
    a = ap.parse_args(args)
    if a.new and os.path.isfile(PATH):
        old = PATH.replace(".csv", f"_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
        os.replace(PATH, old)
        print(f"đã cất bảng cũ: {old}")
    rows = load()
    if a.show or (a.new and a.xy is None):
        print("\n".join(report(rows)))
        return 0
    if a.xy is None or not all(math.isfinite(v) for v in a.xy):
        print("cần --xy X Y (mm)")
        return 2
    if rows and max(abs(rows[0]["x"] - a.xy[0]), abs(rows[0]["y"] - a.xy[1])) > 0.05:
        print(f"đợt này đang đo ở ({rows[0]['x']:g}, {rows[0]['y']:g}); --xy phải giữ nguyên. Đổi chỗ thì chạy --new trước.")
        return 2

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # Ctrl+C: phải còn gửi được lệnh dừng robot
    try:
        s = calib_approach.ApproachSession(yaws={k: v for k, v in (("x", a.yaw_x), ("y", a.yaw_y)) if v is not None})
        q, yaw = [], {}

        def ask(prompt):
            if "Đo khe" in prompt:
                q.append(np.degrees(s.mp.arm_q()))
                T = kin.fk(np.radians(q[-1]))
                yaw["x" if "trục x" in prompt else "y"] = round(math.degrees(math.atan2(T[1, 0], T[0, 0])), 1)
            return input(prompt)
        try:
            got = calib_approach.run({0: tuple(a.xy)}, session=s, ask=ask, fixed=(a.size[1], a.size[0]))
        finally:
            s.close()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    if not got or not np.all(np.isfinite(got[0].err)) or not q:
        print("\nthiếu số đo ở một trục: KHÔNG ghi lần này, chạy lại")
        return 1
    append(dict(zip(HEAD, [datetime.datetime.now().isoformat(timespec="seconds"), int(a.homing), *a.xy,
                           *(round(float(v), 2) for v in got[0].err), *(round(float(v), 3) for v in q[-1]), yaw.get("x", ""), yaw.get("y", "")])))
    print(f"\nĐã ghi vào {PATH}")
    print("\n".join(report(load())))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
