#!/usr/bin/env python3
"""pause_test - làm tiến trình bridge đứng hình một lúc khi robot đang chạy, để thử bộ đệm quỹ đạo trên MCU.

  ros2 run robot7dof_bridge pause_test              # đợi robot chạy đều 0.5 s rồi cho bridge đứng 600 ms
  ros2 run robot7dof_bridge pause_test --ms 800 --times 3

Mở trước, rồi chạy pick_place ở terminal khác. Trong lúc bridge đứng hình, /robot/stop KHÔNG tới được robot: để tay ở công tắc
nguồn. Chỉ có nghĩa với quỹ đạo nạp trước (không --online): bộ đệm MCU ~1.1 s, trực tuyến chỉ ~80 ms.
Kết quả: bridge in ở dòng "arm: xong": MÁY TÍNH KHỰNG 1 lần (lâu nhất ... ms, bộ đệm MCU lúc đó còn ... ms).
"""
import argparse
import os
import signal
import sys
import time
from pathlib import Path

MAX_MS = 900                 # bộ đệm ~1.1 s: lâu hơn là robot chắc chắn hụt điểm


def bridge_pids(proc: str = "/proc") -> list:
    """Tiến trình python đang chạy .../lib/robot7dof_bridge/bridge (đúng đường dẫn chương trình, không phải shell có chữ đó)."""
    out = []
    for d in Path(proc).iterdir():
        if d.name.isdigit():
            try:
                args = (d / "cmdline").read_bytes().split(b"\0")
            except OSError:
                continue
            if any(a.endswith(b"/robot7dof_bridge/bridge") for a in args[:3]):
                out.append(int(d.name))
    return out


def pause(pid: int, ms: int) -> float:
    """Cho tiến trình đứng ms mili-giây, luôn cho chạy lại kể cả khi bị Ctrl+C. Trả về thời gian đứng thật (ms)."""
    t0 = time.perf_counter()
    os.kill(pid, signal.SIGSTOP)
    try:
        time.sleep(ms / 1000.0)
    finally:
        os.kill(pid, signal.SIGCONT)
    return (time.perf_counter() - t0) * 1000.0


def main():
    ap = argparse.ArgumentParser(prog="pause_test", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ms", type=int, default=600)
    ap.add_argument("--times", type=int, default=1)
    import rclpy
    from sensor_msgs.msg import JointState
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not 50 <= a.ms <= MAX_MS or a.times < 1:
        ap.error(f"--ms 50..{MAX_MS}, --times >= 1")
    pids = bridge_pids()
    if len(pids) != 1:
        print(f"cần đúng 1 tiến trình bridge đang chạy, thấy {len(pids)}: {pids}")
        return 1
    rclpy.init()
    node = rclpy.create_node("pause_test")
    mv = {"since": None}

    def cb(m):
        fast = max((abs(v) for v in list(m.velocity)[:6]), default=0.0) > 0.05         # rad/s ~ 3 °/s
        mv["since"] = (mv["since"] or time.perf_counter()) if fast else None
    node.create_subscription(JointState, "/joint_states", cb, 10)
    print(f"bridge: pid {pids[0]}. Đợi robot chạy (mở pick_place ở terminal khác) ...")
    try:
        for k in range(a.times):
            while not (mv["since"] and time.perf_counter() - mv["since"] > 0.5):
                rclpy.spin_once(node, timeout_sec=0.05)
            print(f"{time.strftime('%H:%M:%S')} lần {k + 1}: bridge đứng hình {pause(pids[0], a.ms):.0f} ms, đã chạy lại", flush=True)
            mv["since"] = None
            t = time.time() + 5.0
            while time.time() < t:                         # đợi sang đoạn khác
                rclpy.spin_once(node, timeout_sec=0.05)
                mv["since"] = None
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print("xem dòng 'MÁY TÍNH KHỰNG' ở cửa sổ launch")
    return 0


if __name__ == "__main__":
    sys.exit(main())
