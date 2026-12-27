"""Chạm file kích hoạt sau DELAY giây kể từ lúc khớp THẬT SỰ bắt đầu chạy trong bước STEP của pick_place. Mọi phương pháp lập đường đều được tính
từ cùng một mốc: tính từ dòng "[7]" thì phương pháp lập đường lâu bị vật cản tới lúc tay còn đứng yên.
    python3 test/trigger_on_motion.py <log của pick_place> "[7]" 0.6 /tmp/go_dyn"""
import sys
import time

import numpy as np
import rclpy
from sensor_msgs.msg import JointState

log, step, delay, trig = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
rclpy.init()
node = rclpy.create_node("trigger_on_motion")
last = [None]
node.create_subscription(JointState, "/joint_states", lambda m: last.__setitem__(0, dict(zip(m.name, m.position))), 10)


def q():
    rclpy.spin_once(node, timeout_sec=0.01)
    return None if last[0] is None else np.array([last[0][f"joint{i}"] for i in range(1, 7)])     # J7: số đọc nhiễu


t_end = time.time() + 120.0
seen = False
while time.time() < t_end and not seen:
    q()
    try:
        with open(log, encoding="utf-8", errors="replace") as f:
            seen = any(s.startswith(step) for s in f)
    except OSError:
        pass
q0 = q()
while time.time() < t_end and len(sys.argv) < 6:                # tham số thứ 5 "now": tính từ lúc in dòng STEP
    x = q()
    if q0 is None:
        q0 = x
    elif x is not None and np.max(np.abs(x - q0)) > np.radians(0.3):
        break
time.sleep(delay)
open(trig, "w").close()
print(f"kích hoạt {time.time():.3f}")
rclpy.shutdown()
