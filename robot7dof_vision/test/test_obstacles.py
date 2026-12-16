import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robot7dof_vision.obstacles import ObstacleDetector, Tracker, background_from_frames  # noqa: E402

K = np.array([[907.9, 0, 645.8], [0, 907.9, 366.4], [0, 0, 1]])
D = np.array([0.0497, -0.0662, 0.0003, 0.0007, 0.0])
H, W = 720, 1280


def board_depth():
    """Mặt ván nghiêng nhẹ ở ~0.71 m (độ sâu theo trục z, mm)."""
    vv, uu = np.mgrid[0:H, 0:W].astype(np.float32)
    n = cv2.undistortPoints(np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2), K, D).reshape(H, W, 2)
    x, y = n[..., 0], n[..., 1]
    z = 0.710 / (1 - 0.01 * x - 0.005 * y)
    return z * 1000, x, y


def add_box(z, x, y, cx, cy, L, Wd, h, yaw_deg):
    """Hộp đứng trên mặt ván: mặt trên ở độ cao h (mm). Pixel thuộc mặt trên khi điểm 3D của nó ở độ sâu z − h
    rơi vào trong hộp (phối cảnh: mặt trên gần camera hơn nên trông to hơn đáy)."""
    X, Y = x * (z - h), y * (z - h)
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    a = (X - cx) * c + (Y - cy) * s
    b = -(X - cx) * s + (Y - cy) * c
    inside = (np.abs(a) <= L / 2) & (np.abs(b) <= Wd / 2)
    z2 = z.copy()
    z2[inside] = z[inside] - h
    return z2


def add_cyl(z, x, y, cx, cy, dia, h):
    X, Y = x * (z - h), y * (z - h)
    inside = (X - cx) ** 2 + (Y - cy) ** 2 <= (dia / 2) ** 2
    z2 = z.copy()
    z2[inside] = z[inside] - h
    return z2


def frames(zmm, n, rng, holes=0.01):
    out = []
    for _ in range(n):
        f = np.rint(zmm + rng.normal(0, 0.6, zmm.shape)).astype(np.uint16)
        f[rng.random(f.shape) < holes] = 0
        f[:10] = 0
        out.append(f)
    return out


def test_detect_box_and_cylinder():
    rng = np.random.default_rng(0)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 15, rng), K, D)
    assert bg.plane is not None and bg.meta["valid_pct"] > 95
    scene = add_box(z0, x, y, -80, 20, 120, 70, 50, 30)
    scene = add_cyl(scene, x, y, 120, -40, 60, 90)
    det = ObstacleDetector(bg)
    obs = det.detect(frames(scene, 1, rng)[0])
    assert len(obs) == 2, [o.size_mm for o in obs]
    box = next(o for o in obs if o.size_mm[0] > 100)
    cyl = next(o for o in obs if o.size_mm[0] < 100)
    L, Wd, h = box.size_mm
    assert abs(L - 120) < 6 and abs(Wd - 70) < 6 and abs(h - 50) < 3
    # hệ (e1, e2, n) thuận tay phải với n hướng lên camera: e2 ngược trục y ảnh, nên góc 30° đo theo
    # trục y ảnh (hướng xuống) thành −30°
    assert abs(np.degrees(box.yaw_rad) + 30) < 4
    # trụ Ø60: khối bao vuông ~60 x 60
    assert abs(cyl.size_mm[0] - 60) < 6 and abs(cyl.size_mm[1] - 60) < 6 and abs(cyl.size_mm[2] - 90) < 3
    assert len(box.poly_px) == 4 and len(cyl.poly_px) == 4


def test_ignores_noise_and_low_things():
    rng = np.random.default_rng(1)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 15, rng), K, D)
    scene = add_box(z0, x, y, 0, 0, 40, 40, 4, 0)          # vật quá thấp (4 mm)
    scene = add_box(scene, x, y, 150, 100, 6, 6, 40, 0)    # quá nhỏ (6 x 6 mm)
    f = frames(scene, 1, rng)[0]
    f[300:302, 600:602] = 400                              # vài điểm nhiễu lẻ
    assert ObstacleDetector(bg).detect(f) == []


def test_tracker_confirms_and_holds():
    rng = np.random.default_rng(2)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 10, rng), K, D)
    det = ObstacleDetector(bg)
    scene = add_box(z0, x, y, 0, 0, 80, 80, 60, 0)
    tr = Tracker(confirm=3, hold=2)
    pub = [len(tr.update(det.detect(frames(scene, 1, rng)[0]))) for _ in range(4)]
    assert pub == [0, 0, 1, 1]
    pub = [len(tr.update([])) for _ in range(4)]            # mất vật: giữ 2 khung rồi bỏ
    assert pub == [1, 1, 0, 0]


def board_on_floor(thick_mm=8.0, board_u=(350, 1000)):
    """Ván (cột giữa ảnh, u trong board_u) dày thick_mm đặt trên sàn; sàn chiếm nhiều điểm hơn ván."""
    z, x, y = board_depth()
    floor = z + thick_mm
    uu = np.arange(W)[None, :].repeat(H, 0)
    on_board = (uu >= board_u[0]) & (uu < board_u[1])
    return np.where(on_board, z, floor), x, y, on_board


def test_plane_is_board_not_floor():
    from robot7dof_vision.obstacles import fit_plane, plane_layers
    z, x, y, on_board = board_on_floor()
    assert on_board.mean() < 0.55                      # sàn nhiều điểm hơn ván
    pl = fit_plane(np.rint(z).astype(np.uint16), K, D)
    # khoảng cách tới camera theo pháp tuyến ≈ 0.710 m (ván), không phải 0.718 (sàn)
    assert abs(abs(pl[3]) - 0.710) < 0.0015, pl
    _, layers, _ = plane_layers(np.rint(z).astype(np.uint16), K, D)
    assert len(layers) == 2 and abs((layers[1][0] - layers[0][0]) * 1000 - 8) < 1.5


def test_tall_narrow_box_with_noisy_side():
    """Hộp 103x30 đứng cao 103 mm, gần mép phải ảnh; thành bên tối cho vài điểm nhiễu cao bằng mặt trên."""
    rng = np.random.default_rng(5)
    z0, x, y, _ = board_on_floor()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    scene = add_box(z0, x, y, 150, 40, 103, 30, 103, 20)
    f = frames(scene, 1, rng)[0].astype(np.int32)
    # điểm nhiễu: vài chục điểm lẻ cạnh hộp (trong vùng thành bên), độ sâu bằng mặt trên
    top_z = int(np.median(f[(z0 - scene) > 50]))
    vv, uu = np.nonzero((z0 - scene) > 50)
    for _ in range(40):
        i = rng.integers(len(vv))
        f[vv[i] + rng.integers(-30, 30), uu[i] - rng.integers(15, 45)] = top_z + rng.integers(-3, 3)
    obs = ObstacleDetector(bg).detect(f.astype(np.uint16))
    assert len(obs) == 1, [o.size_mm for o in obs]
    o = obs[0]
    L, Wd, h = o.size_mm
    assert abs(L - 103) < 4 and abs(Wd - 30) < 3 and abs(h - 103) < 2.5, o.size_mm


def test_height_local_on_warped_board_and_small_hole():
    """Ván cong (giữa lõm 5 mm) làm mặt phẳng toàn cục lệch vài mm dưới hộp: chiều cao vẫn đúng nhờ đo so với
    ván ngay dưới vật. Một chấm mất độ sâu cạnh hộp không làm hộp bị đánh dấu "chạm mép"."""
    rng = np.random.default_rng(7)
    z0, x, y = board_depth()
    z0 = z0 + 5.0 * np.clip(1 - (x ** 2 + y ** 2) / 0.25, 0, 1)        # lõm giữa 5 mm
    bgf = frames(z0, 12, rng)
    for f in bgf:
        f[330:345, 700:715] = 0                                        # chấm nhỏ không có độ sâu
    bg = background_from_frames(bgf, K, D)
    scene = add_box(z0, x, y, 10, 0, 103, 30, 103, 20)
    f = frames(scene, 1, rng)[0]
    f[330:345, 700:715] = 0
    o, = ObstacleDetector(bg).detect(f)
    assert abs(o.size_mm[2] - 103) < 1.5, o.size_mm
    assert not o.touches_edge


def test_mixed_edge_pixels_near_image_edge():
    """Hộp gần mép ảnh; viền 3 px quanh mặt trên có độ sâu lẫn giữa mặt trên và ván (như camera thật)."""
    rng = np.random.default_rng(8)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    scene = add_box(z0, x, y, 230, -120, 103, 30, 103, -60)
    top = ((z0 - scene) > 50).astype(np.uint8)
    ring = (cv2.dilate(top, np.ones((7, 7), np.uint8)) > 0) & (top == 0)
    f = frames(scene, 1, rng)[0].astype(np.float32)
    mix = rng.uniform(0.0, 1.0, ring.sum())
    f[ring] = scene[ring] - 103 * mix                                  # độ sâu nằm giữa ván và mặt trên
    o, = ObstacleDetector(bg).detect(np.rint(f).astype(np.uint16))
    L, Wd, h = o.size_mm
    # điểm lẫn bị bỏ cùng 1–2 px mép mặt trên kề nó: hụt tối đa ~4 mm (planner vốn cộng khoảng đệm an toàn)
    assert -5 < L - 103 < 3 and -5 < Wd - 30 < 2.5 and abs(h - 103) < 1.5, o.size_mm


def test_slanted_arm_whole_footprint():
    """Cánh tay đưa vào từ mép dưới ảnh, nghiêng: cao 30 mm ở bàn tay, 280 mm ở mép ảnh. Khối bao phải phủ cả
    cánh tay (không chỉ phần cao nhất) và cao bằng phần cao nhất."""
    rng = np.random.default_rng(9)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    # dải rộng 70 mm dọc trục Y (tới mép dưới ảnh), độ cao tăng tuyến tính theo Y
    zs = z0.copy()
    for _ in range(3):                       # lặp để độ sâu nhất quán với độ cao tại điểm đó
        hgt = np.clip(30 + (y * zs - 0.0) * 0.9, 30, 280)           # mm, Y (mm) = y * z
        X, Y = x * (zs), y * (zs)
        inside = (np.abs(X - 50) < 35) & (Y > 0)
        zs = np.where(inside, z0 - hgt, z0)
    true_h = float((z0 - zs).max())
    obs = ObstacleDetector(bg).detect(frames(zs, 1, rng)[0])
    assert len(obs) == 1, [o.size_mm for o in obs]
    L, Wd, h = obs[0].size_mm
    Yv = (y * zs)[(z0 - zs) > 5]
    assert h > true_h - 20 and abs(Wd - 70) < 6 and L > 0.9 * (Yv.max() - Yv.min()), (obs[0].size_mm, true_h)
    assert obs[0].touches_edge


def _tracker_scene():
    from robot7dof_vision.obstacles import Tracker
    rng = np.random.default_rng(11)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    det = ObstacleDetector(bg)
    tr = Tracker(confirm=3, hold=5)
    tr.set_camera(bg.K, bg.D, (det.e1, det.e2, det.n))
    scene = add_box(z0, x, y, 40, 20, 80, 50, 100, 0)
    box_px = (z0 - scene) > 1
    return rng, z0, scene, box_px, det, tr


def test_occluded_obstacle_is_kept_then_dropped_when_gone():
    """Thân robot che kín vật cản: track được giữ (occluded) lâu hơn hold; hết che mà vật không còn -> xóa."""
    rng, z0, scene, box_px, det, tr = _tracker_scene()
    t = 0.0
    for _ in range(5):                                     # nhìn thấy rõ: xác nhận track
        t += 0.1
        pub = tr.update(det.detect(frames(scene, 1, rng)[0]), stamp=t)
    assert len(pub) == 1 and not pub[0][1].occluded
    oid, size0 = pub[0][0], pub[0][1].size_mm
    occ = cv2.dilate(box_px.astype(np.uint8), np.ones((61, 61), np.uint8)) > 0   # robot che cả vùng quanh vật
    for _ in range(20):                                    # 2 s bị che, độ sâu vùng che = nền (vật "biến mất")
        t += 0.1
        f = frames(scene, 1, rng)[0]
        f[occ] = frames(z0, 1, rng)[0][occ]
        pub = tr.update(det.detect(f, occ), stamp=t, occlusion=occ)
    assert len(pub) == 1 and pub[0][0] == oid and pub[0][1].occluded
    assert np.allclose(pub[0][1].size_mm, size0, atol=0.5)
    for _ in range(8):                                     # hết che, vật đã bị lấy đi -> xóa sau hold
        t += 0.1
        pub = tr.update(det.detect(frames(z0, 1, rng)[0]), stamp=t, occlusion=np.zeros_like(occ))
    assert pub == []


def test_partially_occluded_obstacle_does_not_shrink():
    """Thân robot che nửa vật: phát hiện dở dang nhỏ hơn, nhưng track giữ nguyên kích thước đã thấy rõ."""
    rng, z0, scene, box_px, det, tr = _tracker_scene()
    t = 0.0
    for _ in range(5):
        t += 0.1
        pub = tr.update(det.detect(frames(scene, 1, rng)[0]), stamp=t)
    size0 = np.asarray(pub[0][1].size_mm)
    vv, uu = np.nonzero(box_px)
    occ = np.zeros_like(box_px)
    occ[:, : int(np.median(uu))] = True                    # che nửa trái ảnh (một nửa vật)
    for _ in range(10):
        t += 0.1
        f = frames(scene, 1, rng)[0]
        f[occ] = frames(z0, 1, rng)[0][occ]
        pub = tr.update(det.detect(f, occ), stamp=t, occlusion=occ)
    assert len(pub) == 1 and pub[0][1].occluded
    assert np.all(np.asarray(pub[0][1].size_mm) >= size0 - 1.0), (pub[0][1].size_mm, size0)


def test_no_occlusion_mask_keeps_old_behaviour():
    """Không truyền mặt nạ robot: vật biến mất -> xóa sau hold như trước."""
    rng, z0, scene, box_px, det, tr = _tracker_scene()
    t = 0.0
    for _ in range(5):
        t += 0.1
        tr.update(det.detect(frames(scene, 1, rng)[0]), stamp=t)
    for _ in range(7):
        t += 0.1
        pub = tr.update(det.detect(frames(z0, 1, rng)[0]), stamp=t)
    assert pub == []


def _robot_in_front(f, occ, top_depth_mm, gap_mm=150):
    """Vùng occ: camera thấy bề mặt robot nằm trước (gần camera hơn) mặt trên vật gap_mm."""
    f = f.copy()
    f[occ] = int(top_depth_mm - gap_mm)
    return f


def test_real_occlusion_with_depth_is_held():
    rng, z0, scene, box_px, det, tr = _tracker_scene()
    t = 0.0
    for _ in range(5):
        t += 0.1
        pub = tr.update(det.detect(frames(scene, 1, rng)[0]), stamp=t)
    top_mm = float(pub[0][1].top_center_cam[2]) * 1000.0
    occ = cv2.dilate(box_px.astype(np.uint8), np.ones((61, 61), np.uint8)) > 0
    for _ in range(20):
        t += 0.1
        f = _robot_in_front(frames(scene, 1, rng)[0], occ, top_mm)
        pub = tr.update(det.detect(f, occ), stamp=t, occlusion=occ, depth16=f)
    assert len(pub) == 1 and pub[0][1].occluded


def test_robot_ghost_is_not_held():
    """Camera chạy trước MoveIt: thân robot thành 'vật cản'. Khi mặt nạ robot xuất hiện (độ sâu không đổi vì
    vẫn chính là robot) thì bóng ma phải hết hạn, không được giữ như vật bị che."""
    rng, z0, scene, box_px, det, tr = _tracker_scene()          # 'scene' đóng vai thân robot
    t = 0.0
    for _ in range(5):                                         # chưa có mặt nạ: robot bị nhận là vật cản
        t += 0.1
        pub = tr.update(det.detect(frames(scene, 1, rng)[0]), stamp=t)
    assert len(pub) == 1
    occ = cv2.dilate(box_px.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
    for _ in range(8):                                         # mặt nạ có, robot vẫn ở đó
        t += 0.1
        f = frames(scene, 1, rng)[0]
        pub = tr.update(det.detect(f, occ), stamp=t, occlusion=occ, depth16=f)
    assert pub == []


def test_split_fragment_of_occluded_obstacle_absorbed():
    """Robot che một dải ngang giữa vật: phần còn thấy tách làm hai mảnh, không được sinh thêm vật cản."""
    from robot7dof_vision.obstacles import Tracker
    rng = np.random.default_rng(12)
    z0, x, y = board_depth()
    bg = background_from_frames(frames(z0, 12, rng), K, D)
    det = ObstacleDetector(bg)
    tr = Tracker(confirm=3, hold=5)
    tr.set_camera(bg.K, bg.D, (det.e1, det.e2, det.n))
    scene = add_box(z0, x, y, 0, 0, 140, 60, 80, 0)
    box_px = (z0 - scene) > 1
    t = 0.0
    for _ in range(5):
        t += 0.1
        pub = tr.update(det.detect(frames(scene, 1, rng)[0]), stamp=t)
    assert len(pub) == 1
    size0 = np.asarray(pub[0][1].size_mm)
    top_mm = float(pub[0][1].top_center_cam[2]) * 1000.0
    vv, uu = np.nonzero(box_px)
    um = int(np.median(uu))
    occ = np.zeros_like(box_px)
    occ[:, um - 30: um + 30] = True                            # dải che dọc ở giữa -> 2 mảnh trái, phải
    for _ in range(10):
        t += 0.1
        f = _robot_in_front(frames(scene, 1, rng)[0], occ, top_mm)
        pub = tr.update(det.detect(f, occ), stamp=t, occlusion=occ, depth16=f)
    assert len(pub) == 1 and pub[0][1].occluded, [(i, o.size_mm) for i, o in pub]
    assert np.all(np.asarray(pub[0][1].size_mm) >= size0 - 1.0)
