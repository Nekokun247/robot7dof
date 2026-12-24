"""v0.3.2: khối bao phình theo tay rồi kẹt cạnh robot. Dựng lại đúng hình học lần thử máy 25/12 (hộp 116x42x108 cách mép robot ~20 px,
khối kẹt 175x85x150 đúng 60 s): tay kéo hộp về sát robot, dừng, rồi rút ra; quanh vật có viền mất độ sâu."""
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from robot7dof_vision.obstacles import DetectParams, ObstacleDetector, Tracker, background_from_frames  # noqa: E402
from test_obstacles import add_box  # noqa: E402

W, H = 640, 360
K, D = np.array([[454.0, 0, 322.9], [0, 454.0, 183.2], [0, 0, 1]]), np.zeros(5)
SIZE, FINAL = (116, 42, 108), np.array([-42.0, 93.0])
ROBOT = np.array([(240, 0), (273, 19), (285, 120), (273, 142), (278, 161), (300, 199), (340, 206), (390, 191), (409, 157), (409, 124),
                  (420, 60), (415, 0)], np.int32)


@pytest.fixture(scope="module")
def scene():
    rng = np.random.default_rng(0)
    y, x = np.mgrid[0:H, 0:W].astype(np.float32)
    x, y = (x - K[0, 2]) / K[0, 0], (y - K[1, 2]) / K[1, 1]
    z0 = np.full((H, W), 705.0, np.float32)
    noise = [(rng.normal(0, 0.6, (H, W)), rng.random((H, W)) < 0.01) for _ in range(6)]

    def frame(z, i, ring=0, hide=None):
        f = np.rint(z + noise[i % 6][0]).astype(np.uint16)
        f[noise[i % 6][1]] = 0
        if ring:
            m = ((z0 - z) > 8).astype(np.uint8)
            f[(cv2.dilate(m, np.ones((2 * ring + 1,) * 2, np.uint8)) - cv2.erode(m, np.ones((7, 7), np.uint8))) > 0] = 0
        if hide is not None:
            f[hide] = 0
        return f
    ws = np.zeros((H, W), bool)
    ws[38:324, 173:498] = True
    det = ObstacleDetector(background_from_frames([frame(z0, i) for i in range(6)], K, D), DetectParams(), ws)
    rob = np.zeros((H, W), np.uint8)
    cv2.fillPoly(rob, [ROBOT], 1)
    return x, y, z0, frame, det, rob > 0


def _tracker(det):
    tr = Tracker(resid_px=12)
    tr.set_camera(K, D, (det.e1, det.e2, det.n))
    return tr


def _hand_sequence(sd, x, y, z0):
    r = np.random.default_rng(sd)
    yaw, ang = r.uniform(100, 130), r.uniform(60, 200)
    a = np.radians(ang)
    hl, hw, hh = r.uniform(120, 220), r.uniform(60, 95), r.uniform(110, 170)
    st = FINAL + r.uniform(-1, 1, 2) * [30, 20] + [0, r.uniform(20, 60)]
    fin = FINAL + r.uniform(-1, 1, 2) * [12, 8]

    def box(p, back=None):
        z = add_box(z0, x, y, *p, *SIZE, yaw)
        if back is None:
            return z
        c = p + np.array([np.cos(a), np.sin(a)]) * (hl / 2 + back)
        return np.minimum(z, add_box(z0, x, y, c[0], c[1], hl, hw, hh, ang))
    seq = [box(st)] * 8 + [box(st, b) for b in (160, 90, 30, 0)]
    n = int(r.integers(3, 9))
    seq += [box(st + (fin - st) * k / n, 0) for k in range(1, n + 1)]
    seq += [box(fin, 0)] * int(r.integers(1, 12) if sd % 2 else r.integers(12, 40))
    return seq + [box(fin, b) for b in (r.uniform(30, 80), r.uniform(100, 200))] + [box(fin)] * 20


@pytest.mark.parametrize("sd", [11, 18, 20, 25, 33, 101, 128, 1064])
def test_box_next_to_robot_recovers_after_hand_leaves(scene, sd):
    x, y, z0, frame, det, rob = scene
    tr = _tracker(det)
    grown = 0.0
    for i, z in enumerate(_hand_sequence(sd, x, y, z0)):
        f = frame(z, i, [4, 6, 8][sd % 3], rob)
        out = tr.update(det.detect(f, rob, project=False), stamp=(i + 1) * 0.11, occlusion=rob,
                        empty_fn=lambda sl: det.empty_patch(f, sl))
        grown = max([grown] + [o.size_mm[0] for _, o in out])
    assert grown > 145                                                    # lúc có tay, khối có phình thật
    assert len(out) == 1, [o.size_mm for _, o in out]
    s = out[0][1].size_mm
    assert 95 < s[0] < 132 and 24 < s[1] < 58 and abs(s[2] - 108) < 6, s


@pytest.mark.parametrize("cover", [0.3, 0.6, 1.0])
def test_real_box_partly_or_fully_covered_is_not_shrunk(scene, cover):
    """Robot che thật (kèm dải mất độ sâu cạnh robot): khối phải giữ nguyên cỡ, luật mới không được hiểu nhầm là khối phình."""
    x, y, z0, frame, det, _ = scene
    z = add_box(z0, x, y, 0, 40, 180, 45, 110, 25)
    uu = np.nonzero((z0 - z) > 8)[1]
    lim = np.quantile(uu, 1 - cover) if cover < 1 else uu.min() - 20
    tr, s0 = _tracker(det), None
    for i in range(45):
        left = 1e9 if i < 12 else max(lim, uu.max() + 40 - 30 * (i - 11))
        rob = np.arange(W)[None, :].repeat(H, 0) > left
        f = frame(z, i, 5, np.arange(W)[None, :].repeat(H, 0) > left - 12)
        out = tr.update(det.detect(f, rob, project=False), stamp=(i + 1) * 0.11, occlusion=rob,
                        empty_fn=lambda sl: det.empty_patch(f, sl))
        assert i < 3 or len(out) == 1, i
        s0 = np.array(out[0][1].size_mm) if i == 11 else s0
    assert np.all(np.asarray(out[0][1].size_mm) > s0 - 4), (s0, out[0][1].size_mm)
