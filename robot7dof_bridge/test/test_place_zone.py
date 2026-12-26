"""Mọi kịch bản thả ở giữa vùng cố định x 150..200, y 0..50 mm (hệ world, người dùng chốt 27/12/2026)."""
from pathlib import Path

import pytest

yaml = pytest.importorskip("yaml")
CFG = Path(__file__).resolve().parents[1] / "config"


@pytest.mark.parametrize("f", [CFG / "scene.yaml", *sorted((CFG / "scenes").glob("*.yaml"))], ids=lambda p: p.stem)
def test_place_is_the_centre_of_the_fixed_zone(f):
    d = yaml.safe_load(f.read_text())
    assert list(d["places"].values()) == [[175, 25, 0]]
    for o in d["obstacles"]:                                    # vật cản khai báo không được lấn vào vùng thả (đường tròn bao, chừa 10 mm)
        r = o["size"][1] if o["type"] == "cylinder" else 0.5 * (o["size"][0] ** 2 + o["size"][1] ** 2) ** 0.5
        dx = max(150 - o["position"][0], 0, o["position"][0] - 200)
        dy = max(0 - o["position"][1], 0, o["position"][1] - 50)
        assert (dx * dx + dy * dy) ** 0.5 > r + 10, o["id"]
