"""Tốc độ mặc định (24/12/2026): đo và mô phỏng xong mới đổi, đừng nâng mà không chạy lại firmware/TEST_v1.0_speed.md."""
import glob
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from robot7dof_bridge.online_cbf import OnlineParams  # noqa: E402

CFG = os.path.join(HERE, "..", "config")
SCENES = [os.path.join(CFG, "scene.yaml")] + sorted(glob.glob(os.path.join(CFG, "scenes", "*.yaml")))


def test_online_default_speed():
    assert OnlineParams().v_path <= 0.4           # 0.5: CBF kéo J2 lại một nhịp 115 °/s² ở đoạn hạ xuống vật


@pytest.mark.parametrize("f", SCENES, ids=os.path.basename)
def test_scene_speed_leaves_driver_headroom(f):
    p = yaml.safe_load(open(f, encoding="utf-8"))["pick"]
    k = yaml.safe_load(open(os.path.join(CFG, "bridge.yaml"), encoding="utf-8"))["robot_bridge"]["ros__parameters"]["driver_vel_factor"]
    assert p["speed"] * k <= 1.0                  # trần F1 = 1.3 x đỉnh vận tốc phải nằm trong vmax của khớp
    assert p["speed_slow"] <= 0.4 < p["speed"]
