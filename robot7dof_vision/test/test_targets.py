import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from test_obstacles import D, K, add_box, add_cyl, board_depth, frames  # noqa: E402
from robot7dof_vision.obstacles import ObstacleDetector, background_from_frames, pixel_rays  # noqa: E402
from robot7dof_vision.targets import (  # noqa: E402
    Target,
    TargetMeasurer,
    TargetParams,
    TargetSmoother,
    exclusion_mask,
    read_yolo_seg,
    simplify_poly,
    write_yolo_seg,
)
from robot7dof_vision import dataset_tools as dt  # noqa: E402


def mask_poly(z_before, z_after):
    """Viền vùng đổi độ sâu (giả lập mặt nạ YOLO, nở 1 px như viền người gán)."""
    m = ((z_before - z_after) > 1).astype(np.uint8)
    m = cv2.dilate(m, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return max(cs, key=cv2.contourArea).reshape(-1, 2).astype(np.float32)


@pytest.fixture(scope="module")
def scene():
    rng = np.random.default_rng(3)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 10, rng), K, D)
    zb = add_box(z0, x, y, -60, 30, 40, 25, 50, 30)
    zc = add_cyl(zb, x, y, 90, -20, 30, 60)
    return dict(z0=z0, zb=zb, zc=zc, bg=bg, depth=frames(zc, 1, rng)[0],
                pb=mask_poly(z0, zb), pc=mask_poly(zb, zc), rays=pixel_rays(z0.shape, K, D))


@pytest.mark.parametrize("use_bg", [True, False])
def test_measure_box_and_cylinder(scene, use_bg):
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane if use_bg else None)
    tb = m.measure(1, "hop_vuong", 0.9, scene["pb"], scene["depth"])
    assert tb.ok, tb.reason
    L, W, h = tb.size_mm
    assert abs(L - 40) < 3 and abs(W - 25) < 3 and abs(h - 50) < 2.5, tb.size_mm
    assert abs(np.degrees(tb.yaw_rad) + 30) < 4
    assert tb.graspable and not tb.round
    assert abs(tb.top_center_cam[0] * 1000 + 60) < 3 and abs(tb.top_center_cam[1] * 1000 - 30) < 3
    tc = m.measure(0, "tru_tron", 0.8, scene["pc"], scene["depth"])
    assert tc.ok and tc.round and abs(tc.size_mm[0] - 30) < 3 and abs(tc.size_mm[2] - 60) < 2.5, tc.size_mm
    d = tb.to_dict()
    assert d["graspable"] and len(d["poly_px"]) >= 4 and d["size_mm"][2] > 45


def test_too_wide_not_graspable(scene):
    rng = np.random.default_rng(4)
    zb = add_box(scene["z0"], *board_depth()[1:], 0, 0, 90, 70, 40, 0)
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane)
    t = m.measure(1, "x", 0.9, mask_poly(scene["z0"], zb), frames(zb, 1, rng)[0])
    assert t.ok and not t.graspable and "rộng" in t.reason


def test_missing_depth(scene):
    d = scene["depth"].copy()
    d[:] = 0
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane)
    t = m.measure(1, "x", 0.9, scene["pb"], d)
    assert not t.ok and "độ sâu" in t.reason
    assert "top_center_cam_m" not in t.to_dict()


def test_obstacle_detector_skips_targets(scene):
    det = ObstacleDetector(scene["bg"])
    assert len(det.detect(scene["depth"])) == 2
    ex = exclusion_mask([scene["pb"]], scene["depth"].shape)
    obs = det.detect(scene["depth"], ex)
    assert len(obs) == 1 and obs[0].size_mm[0] < 40


def test_yolo_seg_roundtrip(tmp_path):
    poly = np.array([[100, 50], [140, 52], [138, 90], [101, 88]], float)
    p = tmp_path / "a.txt"
    write_yolo_seg(p, [(2, poly)], 1280, 720)
    (c, q), = read_yolo_seg(p, 1280, 720)
    assert c == 2 and np.allclose(q, poly, atol=0.01)
    circ = np.array([[200 + 20 * np.cos(a), 300 + 20 * np.sin(a)] for a in np.linspace(0, 6.28, 200)])
    s = simplify_poly(circ, 1.0)
    assert 8 <= len(s) < 60


def _make_raw(root, sessions, n=3):
    rng = np.random.default_rng(0)
    for s in sessions:
        d = os.path.join(root, "raw", s)
        os.makedirs(d)
        for i in range(n):
            img = os.path.join(d, f"{s}_{i:04d}.png")
            cv2.imwrite(img, rng.integers(0, 255, (72, 128, 3), np.uint8))
            if i == n - 1:
                continue
            poly = np.array([[10, 10], [40, 10], [40, 30], [10, 30]], float)
            write_yolo_seg(img[:-4] + ".txt", [(i % 2, poly)] if i else [], 128, 72)


def test_check_and_split(tmp_path):
    root = str(tmp_path)
    _make_raw(root, ["s01", "s02", "s03"])
    rep = dt.check_dataset(os.path.join(root, "raw"), ["a", "b"], preview_dir=os.path.join(root, "raw", "_preview"))
    assert len(rep["unlabeled"]) == 3 and len(rep["background"]) == 3 and not rep["problems"]
    assert rep["counts"]["s01"][1] == 1
    assert os.path.isfile(os.path.join(root, "raw", "_preview", "s01", "s01_0001.jpg"))
    txt = dt.format_report(rep, ["a", "b"])
    assert "chưa gán nhãn: 3" in txt
    n = dt.split_dataset(root, ["s02"], ["s03"], ["a", "b"])
    assert (n["train"], n["val"], n["test"], n["skipped"]) == (2, 2, 2, 3)
    assert len(os.listdir(os.path.join(root, "images", "val"))) == 2
    assert dt.read_names(os.path.join(root, "data.yaml")) == ["a", "b"]
    dt.split_dataset(root, ["s02"], ["s03"], ["a", "b"])
    with pytest.raises(ValueError):
        dt.split_dataset(root, ["s02"], ["s02"], ["a", "b"])
    with pytest.raises(ValueError):
        dt.split_dataset(root, ["s09"], [], ["a", "b"])


def test_check_flags_bad_class(tmp_path):
    root = str(tmp_path)
    _make_raw(root, ["s01"])
    with open(os.path.join(root, "raw", "s01", "s01_0001.txt"), "a") as f:
        f.write("7 0.1 0.1 0.2 0.1 0.2 0.2\nabc\n")
    rep = dt.check_dataset(os.path.join(root, "raw"), ["a", "b"])
    msgs = " ".join(m for _, m in rep["problems"])
    assert "ngoài phạm vi" in msgs and "lỗi" in msgs


def test_target_smoother_rejects_spike_and_holds(scene):
    from robot7dof_vision.obstacles import plane_basis
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane)
    tb = m.measure(1, "hop_vuong", 0.9, scene["pb"], scene["depth"])
    sm = TargetSmoother(confirm_stable=3, hold=2, median_win=3)
    sm.set_basis(plane_basis(scene["bg"].plane))

    o1 = sm.update([tb])
    assert len(o1) == 1 and not o1[0].stable
    tb_spike = m.measure(1, "hop_vuong", 0.9, scene["pb"], scene["depth"])
    tb_spike.size_mm = (tb.size_mm[0], tb.size_mm[1], tb.size_mm[2] + 20.0)
    sm.update([tb_spike])
    o3 = sm.update([tb])
    assert len(o3) == 1 and o3[0].stable and abs(o3[0].size_mm[2] - tb.size_mm[2]) < 3.0
    assert len(sm.update([])) == 1
    assert len(sm.update([])) == 1
    assert len(sm.update([])) == 0


def test_target_in_world_transform(scene):
    from robot7dof_vision.geometry import make_T, rot_x
    from robot7dof_vision.yolo_detector import target_in_world
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane)
    tb = m.measure(1, "hop_vuong", 0.9, scene["pb"], scene["depth"])
    T_wo = make_T(rot_x(np.pi), [0.35, 0.25, 0.71])
    w = target_in_world(tb, T_wo)
    assert abs(w["top_center_world_mm"][2] - 50.0) < 4.0
    assert -90.0 <= w["yaw_world_deg"] < 90.0
    assert len(w["quat_world_xyzw"]) == 4


def test_square_box_keeps_yaw_when_round_disabled(scene):
    rng = np.random.default_rng(7)
    z0, x, y = board_depth()
    zb = add_box(z0, x, y, 0, 0, 28, 28, 92, 35)
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane, params=TargetParams(round_circ=1.0))
    t = m.measure(0, "hop_colorkey", 0.95, mask_poly(z0, zb), frames(zb, 1, rng)[0])
    assert t.ok and t.graspable and not t.round
    err = abs((np.degrees(t.yaw_rad) + 35.0 + 45.0) % 90.0 - 45.0)
    assert err < 5.0, (np.degrees(t.yaw_rad), t.size_mm)


def test_smoother_no_duplicate_on_single_depth_drop(scene):
    from robot7dof_vision.obstacles import plane_basis
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane)
    tb = m.measure(1, "hop_vuong", 0.9, scene["pb"], scene["depth"])
    sm = TargetSmoother(confirm_stable=2, hold=2, median_win=3)
    sm.set_basis(plane_basis(scene["bg"].plane))
    sm.update([tb])
    sm.update([tb])
    bad = Target(1, "hop_vuong", 0.9, False, "thiếu độ sâu", poly_px=tb.poly_px)
    out = sm.update([bad])
    assert len(out) == 1 and out[0].ok


def test_erode_falls_back_when_core_has_depth_holes(scene):
    d = scene["depth"].copy()
    poly = scene["pb"]
    cx, cy = int(poly[:, 0].mean()), int(poly[:, 1].mean())
    d[cy - 4:cy + 5, cx - 4:cx + 5] = 0
    m = TargetMeasurer(K, D, scene["rays"], scene["bg"].plane, params=TargetParams(erode_px=3, min_points=130))
    t = m.measure(1, "hop_vuong", 0.9, poly, d)
    assert t.ok, t.reason