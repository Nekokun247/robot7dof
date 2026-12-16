"""Độ mượt của điểm đặt trực tuyến (và của chuyển động thật nếu có file /joint_states).

    ROBOT7DOF_ONLINE_QLOG=/tmp/qcmd.csv ros2 run robot7dof_bridge pick_place --scene D01_ban_tinh --online
    python3 test/record_traj.py /tmp/qreal.csv /tmp/stop_rec      # (tuỳ chọn, chạy song song, touch /tmp/stop_rec để dừng)
    python3 test/check_smooth.py /tmp/qcmd.csv [/tmp/qreal.csv]

In cho từng khớp: vận tốc lớn nhất (°/s), gia tốc lớn nhất (°/s²), số lần gia tốc đổi dấu mạnh mỗi giây
(|a| > 20 °/s² ở cả hai phía = một lần "tăng rồi hãm"). Điểm đặt mượt mà robot thật vẫn tăng/hãm liên tục
-> nguyên nhân ở driver (trần tốc độ F1, chu kỳ FC), không ở bộ điều khiển.
"""
import sys

import numpy as np


def load(p):
    with open(p, encoding="utf-8") as f:
        rows = [ln.strip().split(",") for ln in f if ln.strip() and not ln.startswith("t")]
    A = np.array([[float(x) for x in r[:8]] for r in rows])
    return A[np.argsort(A[:, 0])]


def report(name, A, smooth_s=0.03):
    t, q = A[:, 0], np.degrees(A[:, 1:8])
    keep = np.concatenate([[True], np.diff(t) > 1e-4])
    t, q = t[keep], q[keep]
    tt = np.arange(t[0], t[-1], 0.005)
    qi = np.array([np.interp(tt, t, q[:, j]) for j in range(7)]).T
    k = max(1, int(smooth_s / 0.005))
    ker = np.ones(k) / k
    v = np.gradient(qi, 0.005, axis=0)
    a = np.gradient(np.array([np.convolve(v[:, j], ker, "same") for j in range(7)]).T, 0.005, axis=0)
    dur = tt[-1] - tt[0]
    print(f"== {name}: {dur:.1f} s, {len(t)} mẫu")
    print("khớp  v_max(°/s)  a_max(°/s²)  tăng/hãm mỗi giây")
    for j in range(7):
        s = np.sign(np.where(np.abs(a[:, j]) > 20.0, a[:, j], 0.0))
        nz = s[s != 0]
        flips = int(np.sum(nz[1:] != nz[:-1])) if len(nz) > 1 else 0
        print(f"J{j + 1}   {np.max(np.abs(v[:, j])):9.1f}  {np.max(np.abs(a[:, j])):11.1f}  {flips / max(dur, 1e-6):10.1f}")


if __name__ == "__main__":
    report("điểm đặt (bộ điều khiển)", load(sys.argv[1]))
    if len(sys.argv) > 2:
        report("chuyển động thật (/joint_states)", load(sys.argv[2]))
