#!/usr/bin/env python3
"""
servo_stress.py - tìm điều kiện làm bus servo (J7 + gripper) bị treo. Cần firmware >= v0.28.1.

  python3 servo_stress.py /dev/ttyACM0 [--cycles 40] [--j7-deg 15] [--phases idle,grip,j7,both]

CHỈ J7 và gripper chạy, J1-J6 đứng yên. J7 quay quanh vị trí hiện tại ±(--j7-deg): bảo đảm quanh bàn kẹp không vướng gì,
không để tay trong gripper. Tắt node ROS / GUI trước (một cổng chỉ một chương trình mở được).

Các pha, theo tải tăng dần:
  idle  : 20 s chỉ đọc vị trí          -> treo ở đây: lỗi bus / servo, không liên quan tải
  grip  : gripper mở / đóng            -> treo ở đây: tải gripper (nguồn)
  j7    : J7 quay qua lại              -> treo ở đây: tải J7
  both  : hai servo khởi động cùng lúc -> chỉ treo ở đây: tổng dòng / sụt áp
Dừng ngay khi có servo chết, in pha, số chu kỳ và điện áp servo tự đo (PRTE) trước đó.
Mã thoát: 0 = không treo, 1 = có treo, 2 = không chạy được.
"""
from __future__ import annotations

import argparse
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
import pc_tool as pc  # noqa: E402

GRIP_OPEN, GRIP_CLOSE, US_PER_DEG = 1500, 2100, 1 / 0.135


def health(link):
    _, d = link.link_diag(6)
    return d


def read_volt(link, sid: int, rx: list) -> float | None:
    """#iiiPRTE! -> '#iiiT1927-08.1!' (nhiệt độ thô - điện áp V). Lệnh này KHÔNG có trong manual bản 250508 của robot;
    hai servo trên robot không trả lời (22/12/2026). None = servo không hỗ trợ."""
    rx.clear()
    link.servo_raw(f"#{sid:03d}PRTE!")
    t_end = time.time() + 0.3
    while time.time() < t_end:
        for s in list(rx):
            m = re.match(rf"{sid:03d}T\d+-(\d+(?:\.\d+)?)", s)
            if m:
                return float(m.group(1))
        time.sleep(0.01)
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=pc.DEFAULT_BAUD)
    ap.add_argument("--cycles", type=int, default=40)
    ap.add_argument("--j7-deg", type=float, default=15.0)
    ap.add_argument("--ms", type=int, default=400, help="thời gian mỗi lần chạy")
    ap.add_argument("--phases", default="idle,grip,j7,both")
    ap.add_argument("--grip-open", type=int, default=GRIP_OPEN, help="xung mở (gắp thả thật: 1952)")
    ap.add_argument("--grip-close", type=int, default=GRIP_CLOSE, help="xung đóng (gắp thả thật: 2148)")
    ap.add_argument("--dwell", type=float, default=0.6, help="đứng yên sau mỗi lần chạy (s)")
    a = ap.parse_args()
    if not 0 < a.j7_deg <= 45 or a.ms < 200:
        print("--j7-deg trong (0, 45], --ms >= 200")
        return 2
    if not 1500 <= a.grip_open < a.grip_close <= 2300 or a.dwell < 0.6:
        print("cần 1500 <= --grip-open < --grip-close <= 2300 và --dwell >= 0.6")
        return 2
    try:
        link = pc.RobotLink(a.port, a.baud)
    except Exception as e:                                           # noqa: BLE001
        print(f"Không kết nối được: {e}")
        return 2
    rx: list = []
    link.on_event = lambda c, p: rx.append(p.decode("ascii", "replace")) if c == pc.EVT_SERVO_RESP else None
    try:
        return run(link, a, rx)
    finally:
        link.on_event = None
        try:
            link.forward(0)
        finally:
            link.close()


def run(link, a, rx) -> int:
    d = health(link)
    if d is None:
        print("Cần firmware >= v0.28.1 (LINK_DIAG trang 6)")
        return 2
    lvl, txt = pc.servo_verdict(d)
    if lvl == "bad":
        print("Servo đã chết sẵn:", txt)
        return 1
    link.link_diag(6, clear=True)
    link.forward(0x02)
    _, s = link.state()
    c7 = s["pwm"][0]
    d7 = int(round(a.j7_deg * US_PER_DEG))
    print(f"J7 đang ở {c7} µs, sẽ quay ±{a.j7_deg:.0f}° (±{d7} µs). Gripper {a.grip_open} <-> {a.grip_close} µs.")

    volt_ok = [True]

    def volts(tag):
        if not volt_ok[0]:
            return
        v = [read_volt(link, i, rx) for i in (0, 1)]
        if tag == "lúc đầu" and v == [None, None]:
            volt_ok[0] = False
            print("    (hai servo không hỗ trợ lệnh đọc điện áp PRTE: bỏ qua)")
            return
        print(f"    điện áp servo tự đo ({tag}): " + ", ".join(f"{n} {'không hỗ trợ / không trả lời' if x is None else f'{x:.1f} V'}"
                                                              for n, x in zip(pc.SERVO_NAMES, v)))

    def dead():
        h = health(link)
        return h if h and pc.servo_verdict(h)[0] == "bad" else None

    volts("lúc đầu")
    prev = [dict(x) for x in health(link)["servos"]]
    for ph in a.phases.split(","):
        n = 40 if ph == "idle" else a.cycles
        print(f"Pha {ph}: {n} chu kỳ ...", flush=True)
        for k in range(n):
            up = k % 2 == 0
            res = []
            if ph in ("grip", "both"):
                res.append(link.servo_move(1, a.grip_close if up else a.grip_open, a.ms)[0])
            if ph in ("j7", "both"):
                res.append(link.servo_move(0, c7 + (d7 if up else -d7), a.ms)[0])
            if any(r != "OK" for r in res):
                print(f"  MCU từ chối lệnh: {res}")
                return 2
            time.sleep(0.5 if ph == "idle" else a.ms / 1000.0 + a.dwell)
            h = dead()
            if h:
                print(f"\n*** SERVO CHẾT ở pha '{ph}', chu kỳ {k + 1}, lúc gripper {'ĐÓNG' if up else 'MỞ'} ***\n    {pc.servo_verdict(h)[1]}")
                volts("sau khi chết")
                print("    ĐỪNG tắt nguồn: đo điện áp tại chân servo, chạy linkdiag và servo-log. "
                      "Lay nhẹ dây servo ở cổ tay rồi xem servo-log có dòng TRẢ LỜI LẠI không.")
                return 1
        volts(f"sau pha {ph}")
        h = health(link)
        for nme, x, o in zip(pc.SERVO_NAMES, h["servos"], prev):      # số RIÊNG của pha này
            dn = {k: x[k] - o[k] for k in ("reads_ok", "reads_miss", "moving_miss", "lost_n", "resend")}
            miss = dn["reads_miss"] + dn["moving_miss"]
            print(f"    {nme:<8}: hụt {miss}/{miss + dn['reads_ok']} lần đọc (đứng yên {dn['reads_miss']}, đang chạy "
                  f"{dn['moving_miss']}), mất liên lạc {dn['lost_n']}, gửi lại {dn['resend']}")
        prev = [dict(x) for x in h["servos"]]
    link.servo_move(0, c7, 800)
    link.servo_move(1, a.grip_open, 500)
    lvl, txt = pc.servo_verdict(health(link))
    print("KẾT LUẬN:", "không treo; " + txt)
    return 0 if lvl == "ok" else 1


if __name__ == "__main__":
    sys.exit(main())
