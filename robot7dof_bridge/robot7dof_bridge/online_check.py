#!/usr/bin/env python3
"""Thử chế độ trực tuyến 10 ms bằng một chuyển động nhỏ, KHÔNG cần ROS / MoveIt (tắt bridge trước khi chạy).

  python3 online_check.py /dev/ttyACM0                       # J4, J5, J6 cùng đi 5° rồi quay về, trong 4 s
  python3 online_check.py /dev/ttyACM0 --joints 1,2,3,4,5,6  # cả 6 khớp
  python3 online_check.py --sim                              # robot ảo

Trình tự: đo hỏi - đáp (chậm thì dừng, robot chưa chạy) -> kiểm robot sẵn sàng -> chạy -> in số lần hụt điểm và sai số bám.
  python3 online_check.py /dev/ttyACM0 --joints 7 --deg 10   # riêng servo J7 (không có trong số đo bám: nhìn và nghe)

Mỗi khớp đi về phía xa giới hạn hơn. Ctrl+C: dừng robot."""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np  # noqa: E402

import kin  # noqa: E402
import pc_tool  # noqa: E402
import traj_runner  # noqa: E402
from robot_bridge import RobotBridge  # noqa: E402

DT_MS, PREFILL, LEAD = 10, 2, 8          # như bridge.yaml (online_dt_ms, online_prefill) và online_exec.LEAD_TARGET


def path_point(q0, step, t, T):
    return q0 + step * math.sin(math.pi * min(max(t / T, 0.0), 1.0)) ** 2


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default="/dev/ttyACM0")
    ap.add_argument("--joints", default="4,5,6", help="các khớp cùng chạy, trong J1..J7")
    ap.add_argument("--deg", type=float, default=5.0, help="biên độ mỗi khớp (°), tối đa 10")
    ap.add_argument("--time", type=float, default=4.0, help="thời gian đi và về (s), tối thiểu 3")
    ap.add_argument("--acc", type=float, default=3.0, help="hệ số gia tốc F1 (online_f1_acc_factor)")
    ap.add_argument("--lead", type=int, default=0, help="v0.31: gửi đích trước, %% quãng hãm (100 = bật)")
    ap.add_argument("--acc-dps2", type=float, default=0.0, help="v0.31: gia tốc F1 chung °/s², thay cho --acc")
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()
    js = sorted({int(x) for x in a.joints.split(",")})
    if not js or min(js) < 1 or max(js) > 7 or not 0 < a.deg <= 10 or a.time < 3 or not 0.5 <= a.acc <= 3:
        ap.error("--joints trong 1..7, --deg 0..10, --time >= 3, --acc 0.5..3")

    if not 0 <= a.lead <= 120 or (a.acc_dps2 and not 60 <= a.acc_dps2 <= 540):
        ap.error("--lead 0..120, --acc-dps2 60..540")
    traj_runner.DRIVER_LEAD_PCT, traj_runner.DRIVER_SMOOTH = a.lead, 4 if a.lead else 0
    br = RobotBridge(sim=True) if a.sim else RobotBridge(a.port)
    br.on_log = lambda m, bad=False: print(m)
    br.save_logs = not a.sim
    try:
        if not a.sim:
            v = sorted(pc_tool.measure_rtt(br.link, 200))
            p95 = v[int(0.95 * (len(v) - 1))]
            print(f"hỏi - đáp: trung vị {v[len(v) // 2]:.1f} ms, 95 % dưới {p95:.1f} ms")
            if p95 > pc_tool.RTT_OK_MS:
                print("CHẬM: bộ đệm sẽ cạn, robot sẽ giật -> không chạy")
                return 1
            br.link.telemetry(20)
        time.sleep(0.5)
        bad = br.ready_problem()
        if bad:
            print(f"chưa chạy được: {bad}")
            return 1
        q0 = np.array(br.state().position_deg, float)
        lo, hi = np.degrees(kin.Q_MIN), np.degrees(kin.Q_MAX)
        step = np.zeros(7)
        for j in js:
            s = 1.0 if hi[j - 1] - q0[j - 1] >= q0[j - 1] - lo[j - 1] else -1.0
            step[j - 1] = s * a.deg
        print("góc hiện tại: " + "  ".join(f"J{i + 1} {x:.1f}" for i, x in enumerate(q0)))
        print("sẽ đi:        " + "  ".join(f"J{j} {step[j - 1]:+.0f}°" for j in js) + f"  rồi quay về, {a.time:.0f} s")
        n, k, t = int(round(a.time * 1000 / DT_MS)) + 1, 0, time.perf_counter()
        t_lim = t + a.time * 3 + 3
        st = {}
        while k < n:
            st = br.servo_status()
            for _ in range(min(6, max(0, LEAD - st.get("lead", 0) - st.get("queued", 0)))):
                if k < n:
                    ok, why = br.servo_push(path_point(q0, step, k * DT_MS / 1000.0, a.time), DT_MS, PREFILL, 0.25, 100.0,
                                            f1_acc_factor=a.acc, f1_acc_dps2=a.acc_dps2)
                    if not ok:
                        print(f"DỪNG: {why}")
                        return 1
                    k += 1
            if time.perf_counter() > t_lim:
                br.cancel()
                print("DỪNG: quá thời gian (bộ đệm không được phát kịp)")
                return 1
            t += DT_MS / 1000.0
            time.sleep(max(0.0, t - time.perf_counter()))
        t_end = time.time() + 4
        while br.online_active() and time.time() < t_end:
            time.sleep(0.05)
        under = br.servo_status().get("underruns", 0)
        time.sleep(1.5)                                      # báo cáo bám về sau ~0.6 s
        # hết điểm cuối, trước khi phiên đóng, MCU luôn đếm 1 lần hụt: bình thường
        print(f"xong: {n} điểm, hụt điểm {max(0, under - 1)} lần giữa đường -> {'ĐẠT' if under <= 1 else 'CHƯA ĐẠT'}")
        return 0 if under <= 1 else 1
    except KeyboardInterrupt:
        br.cancel()
        print("đã dừng")
        return 130
    finally:
        br.close()


if __name__ == "__main__":
    raise SystemExit(main())
