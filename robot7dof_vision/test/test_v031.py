"""v0.3.1: tự bù trôi độ sâu, ảnh nền tự theo camera, vá / gộp vùng mù, bỏ khối bao kẹt, thời gian giữ theo giây, đo vật gắp khi
viền YOLO hụt, chỉ bỏ qua vật gắp đã có trong Planning Scene. Mỗi bài dựng lại đúng tình huống lỗi tìm thấy ngày 24/12."""
import json
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from robot7dof_vision.board_ref import (BoardRef, OffsetEstimator, board_reference, offset_to_mm, shift_depth,  # noqa: E402
                                        shift_plane)
from robot7dof_vision.obstacles import (ObstacleDetector, Tracker, background_from_frames, fit_plane,  # noqa: E402
                                        merge_backgrounds, pixel_rays)
from robot7dof_vision.preprocess import DepthRegistrarFast, depth_lut  # noqa: E402
from robot7dof_vision.targets import TargetMeasurer, TargetParams  # noqa: E402
from test_obstacles import D, H, K, W, _run, _tracker_scene, add_box, board_depth, frames  # noqa: E402

# camera nhìn thẳng xuống, cao 704.5 mm trên ván, x ảnh = +x world, y ảnh = -y world, tâm nhìn (300, 250)
T_WO = np.array([[1.0, 0, 0, 0.300], [0, -1.0, 0, 0.250], [0, 0, -1.0, 0.7045], [0, 0, 0, 1]])


def drift(z, o):
    """Camera trôi: 1/z_đo = 1/z_đúng + o."""
    return 1000.0 / (1000.0 / z + o)


def world_scene(boxes=(), floor=True):
    """Ảnh độ sâu (mm, float) của ván 600x500 z = 0 trong world, sàn thấp hơn 18 mm, và các hộp (cx, cy, dx, dy, cao)."""
    rx, ry = pixel_rays((H, W), K, D)
    z = np.full((H, W), 704.5 + (18.0 if floor else 0.0))
    for cx, cy, dx, dy, h in [(300, 250, 600, 500, 0.0)] + list(boxes):
        zz = 704.5 - h
        X, Y = 300 + rx * zz, 250 - ry * zz
        m = (np.abs(X - cx) <= dx / 2) & (np.abs(Y - cy) <= dy / 2) & (zz < z)
        z[m] = zz
    return z


# ------------------------------------------------------------------ bù trôi
@pytest.mark.parametrize("o", [0.0, 0.006, -0.012, 0.017, -0.017, 0.035])
def test_drift_measured_against_world_board(o):
    rng = np.random.default_rng(1)
    ref = board_reference((H, W), K, D, T_WO)
    clean = OffsetEstimator(ref).measure(frames(drift(world_scene(), o), 1, rng)[0])
    assert clean == pytest.approx(o, abs=3e-4)                            # 3e-4 1/m = 0.15 mm ở 0.7 m
    # robot + vật + tay che hơn nửa ván, 20 % điểm mất độ sâu
    busy = world_scene([(180, 250, 260, 300, 200), (430, 330, 150, 200, 90), (470, 120, 120, 120, 30)])
    f = frames(drift(busy, o), 1, rng, holes=0.2)[0]
    assert OffsetEstimator(ref).measure(f) == pytest.approx(o, abs=5e-4)


def test_drift_not_measured_when_unreliable():
    rng = np.random.default_rng(2)
    ref = board_reference((H, W), K, D, T_WO)
    est = OffsetEstimator(ref)
    assert est.measure(np.zeros((H, W), np.uint16)) is None               # mất hẳn độ sâu
    noise = rng.integers(350, 700, (H, W)).astype(np.uint16)
    assert est.measure(noise) is None                                     # không có mặt phẳng nào trội
    assert est.measure(frames(drift(world_scene(), 0.08), 1, rng)[0]) is None      # lệch ~40 mm: sai hiệu chuẩn, không tự "sửa"
    assert est.update(np.zeros((H, W), np.uint16)) is None and est.n_bad == 1


def test_drift_value_is_smooth_and_absolute():
    """value là TỔNG phần cần bù, không phụ thuộc phần đã áp vào ảnh; đổi chậm khi cảnh nhảy."""
    rng = np.random.default_rng(3)
    ref = board_reference((H, W), K, D, T_WO)
    est = OffsetEstimator(ref)
    raw = drift(world_scene(), 0.090)                                     # thô, chưa bù gì: 1/z lệch 0.090
    for applied in (0.077, 0.089, 0.090):
        img = 1000.0 / (1000.0 / raw - applied)
        est.update(frames(img, 1, rng)[0], applied)
        assert est.last == pytest.approx(0.090, abs=3e-4)
    v = est.value
    est.update(frames(1000.0 / (1000.0 / drift(world_scene(), 0.100) - 0.090), 1, rng)[0], 0.090)
    assert 0 < est.value - v <= 0.002 + 1e-9


def test_board_reference_uses_only_the_board():
    ref = board_reference((H, W), K, D, T_WO)
    z = world_scene()[ref.vs, ref.us]
    assert np.all(np.abs(z - 704.5) < 1e-6) and ref.n > 3000              # không dính sàn
    rx, ry = pixel_rays((H, W), K, D)
    X, Y = 300 + rx[ref.vs, ref.us] * 704.5, 250 - ry[ref.vs, ref.us] * 704.5
    assert np.min(np.hypot(X - 70, Y - 250)) > 119                        # bỏ đế robot
    far = T_WO.copy()
    far[0, 3] = 5.0
    assert board_reference((H, W), K, D, far) is None


def test_shift_plane_matches_shift_depth():
    z0, _, _ = board_depth()
    d = np.rint(z0).astype(np.uint16)
    pl = fit_plane(d, K, D)
    for o in (0.02, -0.015):
        a, b = shift_plane(pl, o), fit_plane(shift_depth(d, o), K, D)
        assert np.allclose(a[:3], b[:3], atol=2e-3) and a[3] == pytest.approx(b[3], abs=5e-4)
    assert offset_to_mm(0.012, 712.0) == pytest.approx(6.0, abs=0.1)
    assert np.array_equal(shift_depth(d, 0.0), d) and shift_depth(np.zeros((2, 2), np.uint16), 0.02).max() == 0


def test_offset_inside_registration_is_exact_and_removes_sideways_shift():
    """Bù inv_offset trong phép chiếu: cùng độ sâu như bù sau, nhưng điểm rơi đúng cột ảnh màu (trước đây lệch t_x·fx·o)."""
    Kd = np.array([[957.0, 0, 641.3], [0, 957.0, 394.0], [0, 0, 1]])
    t = [-10.0, -0.1, -0.7]
    o = 0.077
    _, uu = np.mgrid[0:800, 0:1280].astype(np.float64)
    x = (uu - Kd[0, 2]) / 957
    true = np.full((800, 1280), 712.0)
    edge = x * 612.0 > -60.0                                              # nửa phải cao 100 mm: mép thẳng đứng ở X = -60 mm
    true[edge] = 612.0
    raw = np.rint(drift(true, o)).astype(np.uint16)
    mk = lambda: DepthRegistrarFast(Kd, np.zeros(5), (1280, 800), K, np.zeros(5), (1280, 720), np.eye(3), t, bands=2)  # noqa: E731
    old, new = mk(), mk()
    a = depth_lut(o, 0.3, 1.2)[old.apply(raw)]
    new.set_offset(o)
    b = new.apply(raw)
    u_true = K[0, 0] * (-60.0 - 10.0) / (612.0 - 0.7) + K[0, 2]           # cột ảnh màu của mép
    col = lambda img: np.median([np.argmax(r[300:900] < 660) + 300 for r in img[200:500]])  # noqa: E731
    assert abs(col(b) - u_true) <= 1.0 and abs(col(b) - u_true) <= abs(col(a) - u_true)
    both = (a > 0) & (b > 0) & (np.abs(a.astype(int) - b.astype(int)) < 20)
    assert np.mean(np.abs(a[both].astype(int) - b[both].astype(int))) < 0.7
    new.set_offset(0.0)
    assert np.array_equal(new.apply(raw), old.apply(raw))                 # tắt bù: y hệt bản cũ
    assert new.apply(np.zeros((800, 1280), np.uint16)).max() == 0


# ------------------------------------------------------------------ ảnh nền tự theo camera
def _det(seed=4, ws=None, z=None):
    rng = np.random.default_rng(seed)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0 if z is None else z, 12, rng), K, D)
    return rng, z0, x, y, ObstacleDetector(bg, None, ws)


@pytest.mark.parametrize("o", [0.017, -0.017])
def test_background_follows_depth_step_without_false_obstacles(o):
    """Độ sâu nhảy ~8.5 mm (depth_filter vừa bù trôi lần đầu): không được phát cả ván thành vật cản, vật thật vẫn đúng cỡ."""
    rng, z0, x, y, det = _det()
    scene = add_box(z0, x, y, 40, 20, 80, 50, 100, 0)
    tr = Tracker()
    tr.set_camera(K, D, (det.e1, det.e2, det.n))
    t = 0.0
    seen = []
    for i in range(24):
        t += 0.033
        f = frames(scene if i < 8 else drift(scene, o), 1, rng)[0]
        if det.track_background(f, t):
            tr.set_camera(K, D, (det.e1, det.e2, det.n))
        pub = tr.update(det.detect(f), stamp=t)
        seen.append(max((q.size_mm[0] for _, q in pub), default=0))
    assert max(seen) < 100, seen                                          # không có khối to bằng cả ván
    # chiều cao mà chính camera (đã trôi) thấy: căn nền chỉ sửa phần tương đối, tỉ lệ tuyệt đối là việc của depth_filter
    h = drift(710.0, o) - drift(610.0, o)
    assert len(pub) == 1 and np.allclose(pub[0][1].size_mm, (80, 50, h), atol=3), (h, pub[0][1].size_mm)


def test_without_tracking_the_same_step_breaks_detection():
    """Kiểm tra ngược: tắt theo dõi nền thì đúng là cả ván thành vật cản."""
    rng, z0, x, y, det = _det()
    obs = det.detect(frames(drift(z0, 0.017), 1, rng)[0])
    assert len(obs) > 10                                                  # vỡ thành hàng chục vật cản giả
    assert any(o.size_mm[0] > 500 for o in det.detect(frames(drift(z0, 0.022), 1, rng)[0]))


def test_small_drift_is_followed():
    rng, z0, x, y, det = _det()
    o = 0.009
    f = lambda: frames(drift(add_box(z0, x, y, 40, 20, 80, 50, 100, 0), o), 1, rng)[0]  # noqa: E731
    h = drift(710.0, o) - drift(610.0, o)
    assert det.detect(f())[0].size_mm[2] - h > 3.0                        # trước: cao dư ~4 mm so với cái camera thấy
    for k in range(3):
        det.track_background(f(), float(k))
    assert det.detect(f())[0].size_mm[2] == pytest.approx(h, abs=1.2)


def _blind_scene(depth_on_robot):
    rng = np.random.default_rng(5)
    z0, x, y = board_depth()
    arm = z0
    for k in range(6):                                                    # tay robot: bậc thang nhiều độ cao, không mặt nào >= 12 % ảnh
        arm = np.minimum(arm, add_box(z0, x, y, -60, -190 + 43 * k, 120, 46, 180 + 25 * k, 0))
    px = (z0 - arm) > 1
    fr = frames(arm, 12, rng) if depth_on_robot else [np.where(px, 0, f).astype(np.uint16) for f in frames(z0, 12, rng)]
    return rng, z0, x, y, px, background_from_frames(fr, K, D)


@pytest.mark.parametrize("depth_on_robot", [True, False])
def test_blind_zone_heals_after_robot_leaves(depth_on_robot):
    """Chỗ robot đỗ lúc chụp nền: robot rời đi, thấy ván trống ~3 s -> vật đặt vào đó sau này phải được phát hiện."""
    rng, z0, x, y, px, bg = _blind_scene(depth_on_robot)
    box = add_box(z0, x, y, -60, -60, 60, 40, 80, 20)
    det = ObstacleDetector(bg, None, np.ones((H, W), bool))
    assert det.detect(frames(box, 1, rng)[0]) == []                       # lỗi cũ: mù hoàn toàn
    b0 = det.blind_pct()
    for k in range(14):
        det.track_background(frames(z0, 1, rng)[0], 0.34 * k)
    top = 100.0 * 10 / H                                                  # 10 hàng đầu của ảnh giả không bao giờ có độ sâu
    assert b0 - top > 5 and det.blind_pct() - top < 0.1 * (b0 - top), (b0, det.blind_pct())
    o = det.detect(frames(box, 1, rng)[0])
    assert len(o) == 1 and np.allclose(o[0].size_mm, (60, 40, 80), atol=3)


def test_blind_zone_does_not_heal_over_an_object_or_under_the_robot():
    rng, z0, x, y, px, bg = _blind_scene(False)
    box = add_box(z0, x, y, -60, -60, 60, 40, 80, 20)
    bx = (z0 - box) > 1
    det = ObstacleDetector(bg, None, np.ones((H, W), bool))
    for k in range(14):
        det.track_background(frames(box, 1, rng)[0], 0.34 * k)
    assert np.all(det.bg.depth[cv2.erode(bx.astype(np.uint8), np.ones((9, 9))) > 0] == 0)       # chỗ có vật: chưa coi là ván
    det2 = ObstacleDetector(bg, None, np.ones((H, W), bool))
    for k in range(14):
        det2.track_background(frames(z0, 1, rng)[0], 0.34 * k, exclude=px)                       # robot còn ở đó
    assert det2.n_healed == 0


def test_merge_two_backgrounds_removes_blind_zone_and_drift():
    rng = np.random.default_rng(6)
    z0, x, y = board_depth()

    def cap(cx, o):
        a = add_box(z0, x, y, cx, -80, 120, 260, 300, 0)
        return background_from_frames([np.where((z0 - a) > 1, 0, f).astype(np.uint16) for f in frames(drift(z0, o), 12, rng)], K, D)

    m = merge_backgrounds(cap(-60, 0.0), cap(200, 0.010))
    assert m.meta["merged"] == 2 and m.meta["merge_shift"] == pytest.approx(0.010, abs=5e-4)
    f = frames(drift(add_box(z0, x, y, -60, -60, 60, 40, 80, 20), 0.010), 1, rng)[0]
    o = ObstacleDetector(m).detect(f)
    assert len(o) == 1 and np.allclose(o[0].size_mm, (60, 40, 80), atol=3), [q.size_mm for q in o]
    with pytest.raises(ValueError):
        small = background_from_frames([q[::2, ::2] for q in frames(z0, 12, rng)], K / 2, D)
        merge_backgrounds(m, small)


# ------------------------------------------------------------------ khối bao kẹt, vật lõm, thời gian theo giây
def _hand_case(empty):
    rng = np.random.default_rng(5)
    z0, x, y = board_depth()
    det = ObstacleDetector(background_from_frames(frames(z0, 12, rng), K, D))
    tr = Tracker()
    tr.set_camera(K, D, (det.e1, det.e2, det.n))
    box = add_box(z0, x, y, -150, 0, 170, 43, 210, 90)
    hand = np.minimum(box, add_box(z0, x, y, -150, 130, 120, 75, 235, 90))
    none = np.zeros((H, W), bool)
    _, t = _run(tr, det, rng, lambda: frames(box, 1, rng)[0], none, 0.0, 6, empty)
    pub, t = _run(tr, det, rng, lambda: frames(hand, 1, rng)[0], none, t, 15, empty)
    assert pub[0][1].size_mm[0] > 250                                     # tay cầm hộp: khối bao cả hai
    vv, uu = np.nonzero((z0 - hand) > 1)
    rob = np.zeros((H, W), bool)
    rob[vv.max() - 40:vv.max() + 60, uu.min() - 60:uu.max() + 60] = True   # robot chạm phần "tay" cũ, cách hộp thật xa
    pub, t = _run(tr, det, rng, lambda: np.where(rob, 0, frames(box, 1, rng)[0]).astype(np.uint16), rob, t, 15, empty)
    return pub


def test_box_inflated_by_hand_recovers_next_to_robot():
    pub = _hand_case(True)
    assert len(pub) == 1 and np.allclose(pub[0][1].size_mm, (170, 43, 210), atol=6), pub[0][1].size_mm


def test_box_inflated_by_hand_stuck_without_evidence():
    assert _hand_case(False)[0][1].size_mm[0] > 250                       # kiểm tra ngược: đúng là lỗi cũ


@pytest.mark.parametrize("side", ["dày", "mảnh"])
def test_concave_object_is_still_held_under_robot(side):
    """Vật chữ L: khối bao vốn có 60 % chỗ trống. Robot che một phần thì vẫn phải giữ, không được coi là vật đã bị lấy đi."""
    rng = np.random.default_rng(7)
    z0, x, y = board_depth()
    det = ObstacleDetector(background_from_frames(frames(z0, 12, rng), K, D))
    tr = Tracker()
    tr.set_camera(K, D, (det.e1, det.e2, det.n))
    L = np.minimum(add_box(z0, x, y, 0, 0, 200, 40, 100, 0), add_box(z0, x, y, -80, 90, 40, 140, 100, 0))
    none = np.zeros((H, W), bool)
    pub, t = _run(tr, det, rng, lambda: frames(L, 1, rng)[0], none, 0.0, 6)
    size0 = np.asarray(pub[0][1].size_mm)
    px = (z0 - L) > 1
    rob = np.zeros((H, W), bool)
    vv, uu = np.nonzero(px)
    if side == "dày":
        rob[vv.min() - 30:vv.min() + 90, uu.min() - 30:uu.max() + 30] = True     # che trọn thanh ngang
    else:
        rob[vv.min() + 60:vv.max() + 30, uu.min() - 30:uu.min() + 100] = True    # che thanh dọc
    pub, t = _run(tr, det, rng, lambda: np.where(rob, 0, frames(L, 1, rng)[0]).astype(np.uint16), rob, t, 20)
    assert len(pub) == 1 and np.all(np.asarray(pub[0][1].size_mm) >= size0 - 2), (size0, [o.size_mm for _, o in pub])


def test_object_taken_away_while_mostly_covered_is_dropped_once_visible():
    rng, z0, scene, box_px, det, tr = _tracker_scene(size=(140, 60, 80), pos=(0, 0), seed=12)
    pub, t = _run(tr, det, rng, lambda: frames(scene, 1, rng)[0], np.zeros_like(box_px), 0.0, 6)
    vv, uu = np.nonzero(box_px)
    occ = np.zeros_like(box_px)
    occ[:, uu.min() - 20: int(uu.min() + 0.7 * (uu.max() - uu.min()))] = True      # robot che ~70 % khối
    gone = lambda: np.where(occ, 0, frames(z0, 1, rng)[0]).astype(np.uint16)       # noqa: E731
    pub, t = _run(tr, det, rng, gone, occ, t, 8)
    assert pub == []                                                      # trước đây (che >= 50 %) phải chờ robot rời đi


@pytest.mark.parametrize("fps", [10, 30])
def test_hold_time_does_not_depend_on_frame_rate(fps):
    rng, z0, scene, box_px, det, tr = _tracker_scene()
    t, n = 0.0, 0
    obs = det.detect(frames(scene, 1, rng)[0])
    for _ in range(6):
        t += 1.0 / fps
        assert tr.update(obs, stamp=t) or _ < 2
    while tr.update([], stamp=t + (n + 1) / fps):
        n += 1
    lost = (n + 1) / fps
    assert 0.28 <= lost <= 0.65, lost                                     # trước: 0.6 s ở 10 fps nhưng 0.2 s ở 30 fps


def test_free_verification_needs_time_not_only_frames():
    rng, z0, scene, box_px, det, tr = _tracker_scene()
    clear = np.zeros_like(box_px)
    obs, t = det.detect(frames(scene, 1, rng)[0], clear), 0.0
    for _ in range(5):                                                    # 5 khung nhưng mới 0.13 s
        t += 0.033
        tr.update(obs, stamp=t, occlusion=clear)
    assert not tr._verified(tr.tracks[0])
    for _ in range(5):
        t += 0.033
        tr.update(obs, stamp=t, occlusion=clear)
    assert tr._verified(tr.tracks[0])


# ------------------------------------------------------------------ vật gắp
def _poly(z0, sc, g=0):
    q = ((z0 - sc) > 1).astype(np.uint8)
    if g:
        q = (cv2.erode if g < 0 else cv2.dilate)(q, np.ones((2 * abs(g) + 1,) * 2, np.uint8))
    return max(cv2.findContours(q, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=len).reshape(-1, 2)


@pytest.mark.parametrize("g", [-4, -2, 0, 3])
def test_target_size_tolerates_yolo_outline_error(g):
    rng = np.random.default_rng(8)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    m = TargetMeasurer(K, D, pixel_rays((H, W), K, D), bg.plane, TargetParams(), bg.depth)
    for cx, cy, yaw in ((-180, -90, 0), (0, 0, 30), (180, 90, 60)):
        s = add_box(z0, x, y, cx, cy, 45, 30, 60, yaw)
        t = m.measure(0, "v", 0.9, _poly(z0, s, g), frames(s, 1, rng)[0])
        assert t.ok and np.allclose(t.size_mm, (45, 30, 60), atol=1.6), (g, t.size_mm)
        assert np.linalg.norm(t.top_center_cam[:2] * 1000 - [cx, cy]) < 1.0


def test_target_next_to_same_height_target_not_widened():
    rng = np.random.default_rng(9)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    m = TargetMeasurer(K, D, pixel_rays((H, W), K, D), bg.plane, TargetParams(), bg.depth)
    a, b = add_box(z0, x, y, 0, 0, 45, 30, 60, 0), add_box(z0, x, y, 47, 0, 45, 30, 60, 0)     # cách nhau 2 mm
    others = ((z0 - b) > 1)
    t = m.measure(0, "v", 0.9, _poly(z0, a, -1), frames(np.minimum(a, b), 1, rng)[0], others)
    assert np.allclose(t.size_mm, (45, 30, 60), atol=2.0), t.size_mm


def test_target_height_follows_drift_and_blind_background():
    rng, z0, x, y, px, bg = _blind_scene(True)                            # nền chụp lúc robot (có độ sâu) đứng đúng chỗ vật
    m = TargetMeasurer(K, D, pixel_rays((H, W), K, D), bg.plane, TargetParams(), bg.depth)
    s = add_box(z0, x, y, -60, -60, 45, 30, 60, 0)
    f = frames(drift(s, 0.012), 1, rng)[0]
    assert m.track_background(f)
    t = m.measure(0, "v", 0.9, _poly(z0, s), f)
    assert t.ok and np.allclose(t.size_mm, (45, 30, 60), atol=2.0), (t.reason, t.size_mm)


# ------------------------------------------------------------------ phần node (cần rclpy)
def _node_mod():
    pytest.importorskip("rclpy")
    pytest.importorskip("visualization_msgs.msg")
    from robot7dof_vision import obstacle_detector
    return obstacle_detector


def test_only_known_or_held_targets_are_excluded():
    pe = _node_mod().pick_excluded
    sq = [[0, 0], [10, 0], [10, 10]]
    mk = lambda x, y, top, ok=True: dict(ok=ok, poly_px=sq, center_world_mm=[x, y, top / 2],  # noqa: E731
                                         top_center_world_mm=[x, y, top])
    a, b, bad = mk(400, 200, 50), mk(300, 100, 50), mk(400, 200, 50, ok=False)
    near = lambda poly: True  # noqa: E731
    assert pe([a, b], [], None, near) == []                               # chưa gắp gì: mọi vật đều là vật cản
    assert len(pe([a, b], [[405, 195, 30, 30, 50]], None, near)) == 1      # chỉ vật đang gắp
    assert pe([bad], [[405, 195, 30, 30, 50]], None, near) == []          # chưa đo được thì không bỏ qua
    held = [30, 30, 50]
    assert pe([mk(250, 250, 50)], [], held, near) == []                   # nằm trên ván: không phải vật đang cầm
    assert len(pe([mk(250, 250, 150)], [], held, near)) == 1
    assert pe([mk(250, 250, 150)], [], held, lambda p: False) == []       # cao nhưng không ở tay robot


def test_short_tf_gap_keeps_verified_obstacles():
    mod = _node_mod()
    calls = []
    log = SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None)
    n = SimpleNamespace(tracker=SimpleNamespace(reset_free=lambda: calls.append(1)), _robot_complete=False, _t_incomplete=None,
                        _ever_complete=False, robot_tf_grace_s=1.0, get_logger=lambda: log)
    f = lambda c, t: mod.ObstacleDetectorNode._set_complete(n, c, t)      # noqa: E731
    f(False, 0.0)
    f(True, 0.1)
    assert len(calls) == 1                                                # lần đầu đủ khâu: hủy xác nhận lúc khởi động
    f(False, 5.0)
    f(True, 5.03)
    assert len(calls) == 1                                                # hụt 1 khung: giữ nguyên
    f(False, 6.0)
    f(False, 7.5)
    f(True, 8.0)
    assert len(calls) == 2                                                # thiếu 2 s: hủy


def test_offset_estimator_not_stuck_on_mm_steps():
    """Độ sâu làm tròn 1 mm: ước lượng phải chính xác dưới 0.35 mm ở mọi phần lẻ (bản đầu dùng trung vị + cắt cứng sai tới 0.8 mm)."""
    rng = np.random.default_rng(0)
    vv, uu = np.mgrid[2:360:4, 2:640:4]
    ref = BoardRef(np.full(vv.size, 1000.0 / 706.6), vv.ravel(), uu.ravel(), (360, 640))
    for frac in np.arange(0.0, 1.0, 0.1):
        z = np.rint(708.0 + frac + rng.normal(0, 1.0, (360, 640))).astype(np.uint16)
        o = OffsetEstimator(ref).measure(z)
        assert abs(1000.0 / (1000.0 / 706.6 + o) - (708.0 + frac)) < 0.35, frac


def test_known_target_mask_survives_yolo_gap():
    """Vật gắp đã có trong Planning Scene: /targets/json hụt một nhịp không được làm nó thành vật cản lạ ngay chỗ sắp kẹp."""
    mod = _node_mod()
    t = lambda x, y, u=0: dict(ok=True, poly_px=[[u, 0], [u + 10, 0], [u + 10, 10]], center_world_mm=[x, y, 25])      # noqa: E731
    k = mod.KnownMasks(1.0)
    k.update([t(400, 200)], 10.0)
    known = [[402, 199, 30, 30, 50]]
    assert len(k.polys(known, 10.3)) == 1 and len(k.polys(known, 10.95)) == 1
    assert k.polys([], 10.3) == [] and k.polys([[100, 100, 30, 30, 50]], 10.3) == []     # chưa có trong Planning Scene: vẫn là vật cản
    assert k.polys(known, 11.1) == []                                                     # quá hạn
    k.update([t(400, 200, 0)], 20.0)
    k.update([t(401, 201, 50)], 20.2)                                                     # chỉ giữ viền mới nhất của mỗi vật
    assert [p[0][0] for p in k.polys(known, 20.3)] == [50]
    k.update([dict(ok=False, poly_px=[[0, 0]] * 3, center_world_mm=[300, 300, 25]), dict(ok=True, poly_px=[], center_world_mm=[300, 300, 25])], 20.3)
    assert k.polys([[300, 300, 30, 30, 50]], 20.3) == []


def test_exclude_mask_uses_known_mask_when_targets_are_stale(monkeypatch):
    np = pytest.importorskip("numpy")
    mod = _node_mod()
    clock, mono = [100.0], [50.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: mono[0])
    cls = mod.ObstacleDetectorNode
    n = SimpleNamespace(targets=[], t_targets=0.0, targets_max_age_s=0.5, known_max_age_s=1.5, t_known=0.0, known=[], held=None, k=1,
                        exclude_all=False, exclude_dilate_px=2, known_masks=mod.KnownMasks(1.0), _target_capture_stamp=None,
                        _target_last_stamp=None, perf=SimpleNamespace(count=lambda *a: None),
                        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(clock[0] * 1e9))))
    msg = lambda **d: SimpleNamespace(data=json.dumps(d))                 # noqa: E731
    sq = [[20, 20], [40, 20], [40, 40], [20, 40]]
    cls.on_targets(n, msg(stamp=99.9, targets=[dict(ok=True, observed=True, poly_px=sq, center_world_mm=[400, 200, 25])]))
    assert cls.exclude_targets_mask(n, (60, 60), None) is None            # pick_place chưa nói gì
    cls.on_task(n, msg(known=[[400, 200, 30, 30, 50]], held=None))
    m = cls.exclude_targets_mask(n, (60, 60), None)
    assert m is not None and np.asarray(m)[30, 30]
    clock[0], mono[0] = 100.75, 50.75                                     # YOLO ngắt 0.75 s: quá targets_max_age_s
    m = cls.exclude_targets_mask(n, (60, 60), None)
    assert m is not None and np.asarray(m)[30, 30] and not np.asarray(m)[5, 5]
    clock[0], mono[0] = 101.2, 51.2
    assert cls.exclude_targets_mask(n, (60, 60), None) is None            # hết hạn giữ viền
