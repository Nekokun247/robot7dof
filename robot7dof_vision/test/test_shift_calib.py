"""Dời hiệu chuẩn camera theo robot: dấu, giữ nguyên góc, sao lưu, hoàn tác."""
import numpy as np
import yaml

from robot7dof_vision import shift_calib as sc

CFG = {"camera_world": {"parent": "world", "child": "camera_link", "xyz_m": [0.382716, 0.22796, 0.705937],
                        "quat_xyzw": [0.70710678, 0.70710678, 0.0, 0.0]}, "stats": {"date": "2026-12-14T01:27:08"}}


def make(tmp_path):
    p = tmp_path / "camera_world.yaml"
    p.write_text(yaml.safe_dump(CFG), encoding="utf-8")
    return p


def test_sign_moves_reported_marker_onto_robot(tmp_path):
    """verify_calib in robot − camera = (-2.0, -1.9): sau khi dời, camera phải báo tâm marker nhỏ đi đúng chừng đó."""
    p = make(tmp_path)
    assert sc.main(["-2.0", "-1.9", "--file", str(p)]) == 0
    new = yaml.safe_load(p.read_text(encoding="utf-8"))
    d = (np.array(new["camera_world"]["xyz_m"]) - CFG["camera_world"]["xyz_m"]) * 1000
    assert np.allclose(d, [-2.0, -1.9, 0.0], atol=1e-3)
    assert new["camera_world"]["quat_xyzw"] == CFG["camera_world"]["quat_xyzw"] and new["stats"] == CFG["stats"]


def test_undo_twice(tmp_path):
    p = make(tmp_path)
    f = ["--file", str(p)]
    sc.main(["-2.0", "-1.9", *f])
    sc.main(["0.5", "0", *f])
    assert len(yaml.safe_load(p.read_text(encoding="utf-8"))["robot_align"]) == 2
    assert sc.main(["--undo", *f]) == 0
    assert len(yaml.safe_load(p.read_text(encoding="utf-8"))["robot_align"]) == 1
    assert sc.main(["--undo", *f]) == 0
    assert yaml.safe_load(p.read_text(encoding="utf-8")) == CFG
    assert sc.main(["--undo", *f]) == 1


def test_refuses_bad_input_without_touching_file(tmp_path):
    p = make(tmp_path)
    before = p.read_bytes()
    for a in (["-2.0"], ["12", "0"], ["nan", "0"], []):
        assert sc.main([*a, "--file", str(p)]) == 1
    assert p.read_bytes() == before and len(list(tmp_path.iterdir())) == 1
    assert sc.main(["-2", "0", "--file", str(tmp_path / "khong_co.yaml")]) == 1
