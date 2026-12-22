"""Đo trễ τ và sai số bám e_bám của cơ cấu chấp hành, để chọn α ≤ 1/(e·τ) và d_s = d₀ + e_bám cho CBF-QP.

Cách dùng: chạy lệnh này, rồi trong T giây cho robot chạy vài chuyển động (move_pose go …, pick_place …).
  ros2 run robot7dof_bridge measure_tau --seconds 30

Nguồn số liệu (do bridge phát):
  /robot_bridge/desired_joint_states  điểm quỹ đạo MCU đang phát  (lệnh)
  /joint_states                       vị trí khớp đọc về từ driver (thực)
Firmware >= v0.30: hai topic mang thời điểm đo / gửi thật (sai số vài ms thay cho tới 50 ms), và MCU tự báo τ cùng sai số bám sau MỖI
quỹ đạo: xem `track_report`. Công cụ này còn dùng để đối chiếu độc lập.
τ_cơ cấu = độ trễ làm tương quan chéo giữa vận tốc lệnh và vận tốc thực lớn nhất (từng khớp).
Trễ tổng ở chế độ trực tuyến = τ_cơ cấu + thời gian bộ đệm PC→MCU (số điểm đặt trước × 20 ms, xem firmware).
"""
import argparse
import math
import time

import numpy as np

from robot7dof_bridge import kin

JOINTS = [f"joint{i}" for i in range(1, 8)]
FS = 200.0                       # Hz: lấy mẫu lại cả hai tín hiệu lên lưới thời gian đều


def record(seconds):
    """Ghi (thời điểm, q[7]) của lệnh và thực trong `seconds` giây. rclpy nạp tại đây để phần phân tích chạy được
    ngoài ROS (kiểm thử)."""
    import rclpy
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node("measure_tau")
    data = {"des": [], "act": []}

    def cb(key, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(j in idx for j in JOINTS):
            return
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        data[key].append((t if t > 0.0 else time.time(), [m.position[idx[j]] for j in JOINTS]))

    node.create_subscription(JointState, "/robot_bridge/desired_joint_states", lambda m: cb("des", m), 50)
    node.create_subscription(JointState, "/joint_states", lambda m: cb("act", m), 50)
    t_end = time.time() + seconds
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    return data["des"], data["act"]


def resample(rows, t):
    ts = np.array([r[0] for r in rows])
    qs = np.array([r[1] for r in rows])
    o = np.argsort(ts)
    ts, qs = ts[o], qs[o]
    return np.stack([np.interp(t, ts, qs[:, j]) for j in range(qs.shape[1])], axis=1)


def lag_xcorr(a, b, max_lag):
    """Độ trễ (số mẫu, ≥ 0) để b(t) ≈ a(t − lag), bằng tương quan chéo chuẩn hoá trên vận tốc."""
    a = a - a.mean()
    b = b - b.mean()
    best, arg = -np.inf, 0
    for k in range(max_lag + 1):
        x, y = a[: len(a) - k], b[k:]
        den = np.linalg.norm(x) * np.linalg.norm(y)
        c = float(x @ y / den) if den > 0 else -np.inf
        if c > best:
            best, arg = c, k
    return arg, best


def analyse(des, act, max_lag_s=0.5):
    t0 = max(des[0][0], act[0][0])
    t1 = min(des[-1][0], act[-1][0])
    if t1 - t0 < 2.0:
        raise RuntimeError("quá ít dữ liệu chung giữa lệnh và thực (< 2 s)")
    t = np.arange(t0, t1, 1.0 / FS)
    qd, qa = resample(des, t), resample(act, t)
    vd, va = np.gradient(qd, axis=0) * FS, np.gradient(qa, axis=0) * FS
    out = []
    for j in range(7):
        if np.ptp(qd[:, j]) < math.radians(2.0):           # khớp gần như đứng yên: không đủ kích thích
            out.append((j, None, None, float(np.degrees(np.abs(qd[:, j] - qa[:, j]).max()))))
            continue
        k, c = lag_xcorr(vd[:, j], va[:, j], int(max_lag_s * FS))
        out.append((j, k / FS, c, float(np.degrees(np.abs(qd[:, j] - qa[:, j]).max()))))
    e_tool = max(float(np.linalg.norm(kin.fk(qd[i])[:3, 3] - kin.fk(qa[i])[:3, 3]))
                 for i in range(0, len(t), 4))
    # sai số bám SAU KHI bù trễ: so q_thực(t) với q_lệnh(t − τ). Phần do trễ thuần đã được điều kiện α ≤ 1/(e·τ) xử lý;
    # nếu không bù, vị trí đọc về khi đang stream có thể cũ tới ~200 ms (firmware giảm tần số đọc, readme mục polling)
    # làm e_bám bị thổi lên vài cm và d_s quá lớn.
    taus = [r[1] for r in out if r[1] is not None and r[2] is not None and r[2] >= 0.8]
    lag = round(max(taus) * FS) if taus else 0
    if lag > 0 and lag < len(t) - 1:
        e_comp = max(float(np.linalg.norm(kin.fk(qd[i - lag])[:3, 3] - kin.fk(qa[i])[:3, 3]))
                     for i in range(lag, len(t), 4))
    else:
        e_comp = e_tool
    return out, e_tool, e_comp


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--alpha", type=float, default=2.0, help="α đang dùng trong CBFParams (1/s)")
    a = ap.parse_args()
    print(f"đang ghi {a.seconds:.0f} s: hãy cho robot chạy vài chuyển động …")
    des, act = record(a.seconds)
    print(f"số mẫu: lệnh {len(des)}, thực {len(act)}")
    if len(des) < 20 or len(act) < 20:
        print("lỗi: thiếu dữ liệu (bridge có chạy và robot có chuyển động không?)")
        return
    rows, e_tool, e_comp = analyse(des, act)
    taus = []
    print(" khớp | τ (ms) | tương quan | lệch lớn nhất (°)")
    for j, tau, c, e in rows:
        if tau is None:
            print(f"  J{j + 1}  |   –    |     –      | {e:6.2f}  (khớp ít chuyển động)")
        else:
            ok = c >= 0.8                                   # tương quan thấp: ước lượng không tin được, bỏ qua
            if ok:
                taus.append(tau)
            print(f"  J{j + 1}  | {tau * 1000:6.0f} |   {c:5.2f}    | {e:6.2f}" + ("" if ok else "  (tương quan thấp, bỏ qua)"))
    if not taus:
        print("không khớp nào chuyển động đủ (≥ 2°, tương quan ≥ 0.8): chạy lại với chuyển động lớn hơn")
        return
    tau = max(taus)
    a_max = 1.0 / (math.e * tau) if tau > 0 else math.inf
    print(f"\nτ_cơ cấu (lớn nhất) = {tau * 1000:.0f} ms  →  α ≤ 1/(e·τ) = {a_max:.2f} /s "
          f"(đang dùng α = {a.alpha:.2f}: {'đạt' if a.alpha <= a_max else 'CẦN GIẢM'})")
    print(f"lệch đầu công cụ lớn nhất giữa lệnh và thực: {e_tool * 1000:.1f} mm (chưa bù trễ), "
          f"{e_comp * 1000:.1f} mm (đã bù trễ τ)")
    print(f"→ e_bám ≈ {e_comp * 1000:.1f} mm: đặt --e-track {math.ceil(e_comp * 1000):.0f} (mm), d_s = d₀ + e_bám")
    print("nhớ cộng thêm thời gian bộ đệm PC→MCU vào τ nếu chạy chế độ trực tuyến.")


if __name__ == "__main__":
    main()
