"""Hằng số dùng chung của các lớp điều khiển tay (move_pose, motion_exec, far_move). Không phụ thuộc ROS."""
import os

import numpy as np

from robot7dof_bridge.trajectory import DEFAULT_VMAX

GROUP = "arm"
TIP = "tool_link"
# m, world -> base_link: phải trùng BASE_X/Y/Z (properties.xacro) và base_xyz_m (bridge.yaml); test_base_offset.py kiểm.
# z = -2 mm: robot thật đứng thấp hơn lệnh 2 mm (đo 27/12, firmware 1.0.2).
BASE_XYZ_M = (0.07, 0.25, -0.002)
ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]
VMAX = np.radians(DEFAULT_VMAX)          # rad/s: giới hạn vận tốc khớp (= URDF = firmware)
AMAX = np.full(7, 1.0)                   # rad/s²: giới hạn gia tốc (joint_limits.yaml của MoveIt)

# Sau khi quỹ đạo báo xong, góc đọc về của robot thật còn cũ một lúc (J7 không được đọc trong lúc chạy quỹ đạo, J1–J6 cũ tới ~200 ms).
# Chờ tới khi góc đọc về khớp đích (trong mức này) rồi mới làm bước tiếp theo.
REACH_TOL = np.radians([1.5] * 6 + [3.0])
REACH_TIMEOUT_S = 3.0
# Đứng yên bao lâu thì coi là đã tới (J7 servo còn tự chỉnh sau khi tới): 0.2 s = 10 mẫu telemetry liên tiếp không đổi > 0.1°.
# Đặt ROBOT7DOF_REACH_QUIET=0.4 nếu robot thật còn rung sau khi dừng.
REACH_QUIET_S = float(os.environ.get("ROBOT7DOF_REACH_QUIET", "0.2"))

SMOOTH_SLACK = 0.003                     # m: đỉnh sau khi cắt tắt phải cách vật cản thêm ngần này để còn chỗ bo góc
PREP_TOL = np.radians([0.5] * 6 + [1.0])  # đoạn đi xa lập trước dùng được nếu tư thế đầu thật lệch tư thế giả định không quá mức này
