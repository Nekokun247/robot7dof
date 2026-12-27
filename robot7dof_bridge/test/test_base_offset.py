"""Vị trí đế robot trong world khai ở 3 nơi (URDF, bridge.yaml, arm_const): lệch nhau thì MoveIt và phần dừng bảo vệ hiểu robot ở hai chỗ."""
import os
import re

import pytest
import yaml

from robot7dof_bridge.arm_const import BASE_XYZ_M

HERE = os.path.dirname(os.path.abspath(__file__))
XACRO = os.path.join(HERE, "..", "..", "robot7dof_description", "urdf", "properties.xacro")
BRIDGE = os.path.join(HERE, "..", "config", "bridge.yaml")


def find(node, key):
    if isinstance(node, dict):
        for k, v in node.items():
            r = v if k == key else find(v, key)
            if r is not None:
                return r
    return None


def test_bridge_yaml_matches_constant():
    with open(BRIDGE, encoding="utf-8") as f:
        assert find(yaml.safe_load(f), "base_xyz_m") == pytest.approx(list(BASE_XYZ_M))


@pytest.mark.skipif(not os.path.isfile(XACRO), reason="không có robot7dof_description cạnh gói này")
def test_urdf_matches_constant():
    with open(XACRO, encoding="utf-8") as f:
        s = f.read()
    got = [float(re.search(rf'name="BASE_{a}" value="([-\d.]+)"', s).group(1)) for a in "XYZ"]
    assert got == pytest.approx(list(BASE_XYZ_M))
