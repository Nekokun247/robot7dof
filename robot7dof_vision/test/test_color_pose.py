"""Tâm + góc theo cạnh trên ảnh màu: mặt trên trong ảnh độ sâu bị bo góc, mẻ cạnh (như ảnh thật 27/12/2026) thì độ sâu sai, ảnh màu vẫn đúng."""
import copy
import math
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robot7dof_vision.color_pose import TopFaceFitter, nominal_faces  # noqa: E402
from robot7dof_vision.obstacles import pixel_rays  # noqa: E402
from robot7dof_vision.targets import TargetMeasurer, TargetParams, TargetSmoother, refine_by_color  # noqa: E402

K, D = np.array([[907.6, 0, 645.8], [0, 907.6, 366.4], [0, 0, 1]]), np.zeros(5)
W, H, Z, BOX = 1280, 720, 705.0, (28.0, 28.0, 92.0)


def _px(P):
    return cv2.projectPoints(np.asarray(P, float), np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)


def scene(x, y, yaw_deg, lw=(28.0, 28.0), h=92.0, seed=0, bad_depth=True):
    """Ảnh màu có hộp trắng nắp đỏ, độ sâu bị bo góc + mẻ, viền mặt nạ. Tọa độ trong hệ camera, mm."""
    rng = np.random.default_rng(seed)
    a = math.radians(yaw_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])

    def quad(l_, w, z, off=0.0):
        q = np.array([(-l_ / 2, -w / 2), (l_ / 2 - off, -w / 2), (l_ / 2 - off, w / 2), (-l_ / 2, w / 2)]) @ R.T + [x, y]
        return _px(np.column_stack([q, np.full(4, z)]))
    top, bot = quad(*lw, Z - h), quad(*lw, Z)
    f4 = lambda q: [np.round(q * 16).astype(np.int32)]  # noqa: E731
    img = np.full((H, W, 3), (120, 160, 190), np.uint8)
    hull = cv2.convexHull(np.vstack([top, bot]).astype(np.float32)).reshape(-1, 2)
    cv2.fillPoly(img, f4(hull), (90, 95, 95), cv2.LINE_AA, 4)
    cv2.fillPoly(img, f4(top), (225, 225, 220), cv2.LINE_AA, 4)
    cv2.fillPoly(img, f4(quad(lw[0], lw[1] - 6, Z - h, 6)), (60, 50, 190), cv2.LINE_AA, 4)
    img = np.clip(cv2.GaussianBlur(img, (0, 0), 0.8) + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    m = np.zeros((H, W), np.uint8)
    cv2.fillPoly(m, f4(top), 1, 8, 4)
    dep = np.full((H, W), int(Z), np.uint16)
    dep[cv2.fillPoly(np.zeros((H, W), np.uint8), f4(hull), 1, 8, 4) > 0] = 0
    if bad_depth:                                                     # ăn mòn 2 px, bo góc, mẻ thêm một phía
        m = cv2.morphologyEx(cv2.erode(m, np.ones((5, 5), np.uint8)), cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31)))
        c = top.mean(0)
        m[:, :int(c[0]) - 13] = 0
    dep[m > 0] = int(Z - h)
    return img, dep, hull + rng.normal(0, 0.6, hull.shape)


def measurer():
    return TargetMeasurer(K, D, pixel_rays((H, W), K, D), np.array([0, 0, -1.0, Z / 1000.0]), TargetParams())


def err(t, x, y, yaw, sym=90.0):
    c = t.top_center_cam * 1000
    d = math.degrees(math.atan2(t.R_cam[1, 0], t.R_cam[0, 0])) - yaw
    return math.hypot(c[0] - x, c[1] - y), abs((d + sym / 2) % sym - sym / 2)


@pytest.mark.parametrize("yaw", [-40, -12, 0, 7, 33])
@pytest.mark.parametrize("xy", [(-90, 63), (187, 42), (10, -120)])
def test_color_fixes_center_and_yaw(xy, yaw):
    img, dep, poly = scene(*xy, yaw)
    t = measurer().measure(0, "hop", 0.9, poly, dep)
    assert t.ok, t.reason
    raw = err(t, *xy, yaw)
    assert raw[0] > 1.0                                              # độ sâu giả lập phải thật sự lệch, nếu không phép thử vô nghĩa
    assert refine_by_color(t, TopFaceFitter(K, D), img, BOX)
    e = err(t, *xy, yaw)
    assert e[0] < 0.8 and e[1] < 1.5, (raw, e)
    assert t.pose_src == "color" and t.graspable and not t.round and t.to_dict()["pose_src"] == "color"
    assert np.allclose(t.R_cam.T @ t.R_cam, np.eye(3), atol=1e-6)
    assert np.allclose(np.cross(t.R_cam[:, 2], t.R_cam[:, 0]), t.R_cam[:, 1], atol=1e-6)
    d = math.degrees(math.atan2(t.R_cam[1, 0], t.R_cam[0, 0]))
    from robot7dof_vision.obstacles import plane_basis
    e1, e2, _ = plane_basis(np.array([0, 0, -1.0, Z / 1000.0]))
    v = math.cos(t.yaw_rad) * e1 + math.sin(t.yaw_rad) * e2         # yaw_rad và R_cam phải cùng chỉ một hướng
    assert abs((math.degrees(math.atan2(v[1], v[0])) - d + 90) % 180 - 90) < 0.01


def test_lying_box():
    img, dep, poly = scene(-60, 40, 20, lw=(92.0, 28.0), h=28.0, bad_depth=False)
    t = measurer().measure(0, "hop", 0.9, poly, dep)
    assert refine_by_color(t, TopFaceFitter(K, D), img, BOX)
    e = err(t, -60, 40, 20, 180.0)
    assert e[0] < 1.0 and e[1] < 1.0 and t.size_mm[:2] == (92.0, 28.0)


def test_falls_back_when_not_clear():
    img, dep, poly = scene(-90, 63, 12)
    f = TopFaceFitter(K, D)
    t0 = measurer().measure(0, "hop", 0.9, poly, dep)
    for bad in (np.full_like(img, 90), np.clip(np.random.default_rng(1).normal(90, 5, img.shape), 0, 255).astype(np.uint8)):   # phẳng; phẳng + nhiễu cảm biến
        t = copy.deepcopy(t0)
        assert not refine_by_color(t, f, bad, BOX)
        assert t.pose_src == "depth" and np.array_equal(t.top_center_cam, t0.top_center_cam) and t.yaw_rad == t0.yaw_rad
    assert not refine_by_color(copy.deepcopy(t0), f, img, (60.0, 40.0, 30.0))          # vật cỡ khác
    assert f.fit(img, [-0.45, -0.25, 0.61], t0.R_cam, (28, 28), 92, poly) is None      # sát mép ảnh


def test_nominal_faces():
    assert nominal_faces((28, 23, 94), BOX) == (28.0, 28.0)
    assert nominal_faces((90, 27, 29), BOX) == (92.0, 28.0)
    assert nominal_faces((44, 40, 92), BOX) is None and nominal_faces((28, 28, 60), BOX) is None


def test_smoother_keeps_color_pose_through_depth_only_frames():
    img, dep, poly = scene(-90, 63, 12)
    m, f, s = measurer(), TopFaceFitter(K, D), TargetSmoother()
    depth_only = m.measure(0, "hop", 0.9, poly, dep)
    color = copy.deepcopy(depth_only)
    assert refine_by_color(color, f, img, BOX)
    for _ in range(4):
        out = s.update([copy.deepcopy(depth_only)])[0]
    assert out.pose_src == "depth"
    out = s.update([copy.deepcopy(color)])[0]                        # có ảnh màu: nhận ngay, không trộn dần
    e = err(out, -90, 63, 12)
    assert out.pose_src == "color" and e[0] < 0.8 and e[1] < 1.5
    for _ in range(s.color_hold):
        out = s.update([copy.deepcopy(depth_only)])[0]
        assert out.pose_src == "color" and err(out, -90, 63, 12)[0] < 0.8
    assert s.update([copy.deepcopy(depth_only)])[0].pose_src == "depth"   # quá lâu không khớp được: báo thật là độ sâu
    far = copy.deepcopy(depth_only)                                  # vật bị dời thì không giữ số cũ
    s.update([copy.deepcopy(color)])
    far.top_center_cam = far.top_center_cam + [0.02, 0, 0]
    assert s.update([far])[0].pose_src == "depth"


@pytest.mark.parametrize("yaw", [-40, -12, 7, 33])
def test_batch_polish_matches_single_peak_opencv(yaw):
    """Real OpenCV remap/gradient equivalence, not just synthetic score."""
    from robot7dof_vision.fit_search import polish_peaks

    class SinglePeakFitter(TopFaceFitter):
        def _polish_many(self, seeds, k):
            return [polish_peaks([seed], lambda q: self._score(q, k))[0] for seed in seeds]

    img, dep, poly = scene(-90, 63, yaw)
    t = measurer().measure(0, "hop", 0.9, poly, dep)
    a, b = copy.deepcopy(t), copy.deepcopy(t)
    assert refine_by_color(a, SinglePeakFitter(K, D), img, BOX)
    assert refine_by_color(b, TopFaceFitter(K, D), img, BOX)
    np.testing.assert_allclose(a.top_center_cam, b.top_center_cam, atol=1e-9, rtol=0)
    np.testing.assert_allclose(a.R_cam, b.R_cam, atol=1e-9, rtol=0)


def test_confirmed_square_tracks_across_90_degree_branch_and_misses():
    from robot7dof_vision.targets import Target

    def sample(yaw, square=True):
        a = math.radians(yaw)
        r = np.array([[math.cos(a), -math.sin(a), 0.],
                      [math.sin(a), math.cos(a), 0.], [0., 0., 1.]])
        return Target(0, "box", .95, True, top_center_cam=np.array([.1,.2,.6]),
                      center_cam=np.array([.1,.2,.55]), size_mm=(28.,28.,92.) if square else (92.,28.,28.),
                      yaw_rad=a, R_cam=r, graspable=True, pose_src="color", square_sym=square)

    s = TargetSmoother(confirm_stable=2, hold=2, basis=np.eye(3))
    for yaw in [28., -62., 28., -62., 28.]:
        t = s.update([sample(yaw)])[0]
        assert abs(math.degrees(t.yaw_rad) - 28.) < .01
        assert np.allclose(t.R_cam[:, 0], [math.cos(t.yaw_rad), math.sin(t.yaw_rad), 0])
    assert t.stable
    t = s.update([])[0]
    assert not t.observed and not t.stable and not t.graspable
    assert not s.update([sample(28.)])[0].stable
    assert s.update([sample(28.)])[0].stable

    s.reset()
    t0 = s.update([sample(44.)])[0]
    t1 = s.update([sample(-44.)])[0]
    assert abs(math.degrees(t1.yaw_rad - t0.yaw_rad)) < 3.
    s.reset()
    t0 = s.update([sample(28., False)])[0]
    t1 = s.update([sample(-62., False)])[0]
    assert abs(math.degrees(t1.yaw_rad - t0.yaw_rad)) > 10.


def test_interleaved_opencv_remap_matches_original_maps():
    rng = np.random.default_rng(42)
    g = rng.normal(size=(64, 64, 6)).astype(np.float32)
    uv = rng.uniform(-2, 65, size=(20, 60, 2)).astype(np.float32)
    old = cv2.remap(g, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    new = cv2.remap(g, uv, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    np.testing.assert_array_equal(old, new)
