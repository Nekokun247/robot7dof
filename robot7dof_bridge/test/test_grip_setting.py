"""Vật thật rộng 28 mm phải đóng ở đúng 2020 µs (người dùng đo 27/12/2026: đã kẹp chặt), và nhả ra đủ xa."""
from pathlib import Path

import numpy as np
import pytest

yaml = pytest.importorskip("yaml")
CFG = Path(__file__).resolve().parents[1] / "config"


def find(d, key):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key:
                return v
            r = find(v, key)
            if r is not None:
                return r
    return None


@pytest.mark.parametrize("scene", ["scene.yaml", *sorted(f"scenes/{p.name}" for p in (CFG / "scenes").glob("*.yaml"))])
def test_real_object_closes_at_2020(scene):
    b = yaml.safe_load((CFG / "bridge.yaml").read_text())
    us, mm = find(b, "gripper_map_us"), find(b, "gripper_map_mm")
    assert len(us) == len(mm) and np.all(np.diff(us) > 0) and np.all(np.diff(mm) < 0)
    to_us = lambda m: float(np.interp(m, mm[::-1], us[::-1]))                  # noqa: E731
    pick = yaml.safe_load((CFG / scene).read_text())["pick"]
    assert round(to_us(28 / 2 - pick["squeeze"])) == 2020
    assert to_us(28 / 2 + 4.0) < 2020 - 60                                     # RELEASE_MM = 4: lệnh nhả phải mở rõ ràng
