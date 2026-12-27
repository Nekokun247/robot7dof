"""repeat_test: chia nhóm theo homing, kết luận, chỉ ra khớp lệch."""
import numpy as np

from robot7dof_bridge import kin, repeat_test as rt

Q = [-22.4, 26.2, -16.4, 7.6, 8.5, -32.6, 48.3]


def row(dx, dy, homing=0):
    return {"time": "2026-12-27T23:00:00", "homing": homing, "x": 364.0, "y": 54.0, "dx": dx, "dy": dy, **{f"q{i + 1}": v for i, v in enumerate(Q)}}


def test_homing_not_repeatable_names_joint():
    d = np.radians(Q)
    e = d.copy()
    e[0] += np.radians(1.2)
    sh = -(kin.fk(e)[:2, 3] - kin.fk(d)[:2, 3]) * 1000
    t = "\n".join(rt.report([row(-1, -1), row(-1, -1.5), row(-1 + sh[0], -1.2 + sh[1], 1)]))
    assert "HOMING KHÔNG LẶP LẠI" in t and "nhóm 1 -> 2: J1 lệch +1.19°" in t


def test_repeatable():
    assert "HOMING LẶP LẠI" in "\n".join(rt.report([row(-5, -1), row(-5, -1.5), row(-4.5, -1, 1), row(-5, -2, 1)]))


def test_bad_measurement_is_not_blamed_on_homing():
    assert "CHƯA KẾT LUẬN" in "\n".join(rt.report([row(-5, -1), row(-1, -1), row(3, 4, 1)]))


def test_needs_repeat_and_second_group():
    assert "homing lại rồi đo thêm" in "\n".join(rt.report([row(-5, -1), row(-5, -1)]))
    t = "\n".join(rt.report([row(-5, -1), row(0, 0, 1)]))
    assert "=>" not in t and "chưa có hai lần đo" in t


def test_file_round_trip(tmp_path):
    p = str(tmp_path / "a" / "b.csv")
    rt.append(row(-5, 1, 1), p)
    rt.append(row(-4, 2), p)
    r = rt.load(p)
    assert len(r) == 2 and r[0]["homing"] == 1 and r[1]["dy"] == 2 and len(rt.groups(r)) == 1
