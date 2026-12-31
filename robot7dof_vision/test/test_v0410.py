"""T17 differential tests. Run after building the C++ extensions."""
from pathlib import Path
import runpy
import threading
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from robot7dof_vision.obstacles import Tracker
from robot7dof_vision.preprocess import BandedDepthFilter
from robot7dof_vision.unity_preview import RawPreview, encode_raw


def test_launch_profile(monkeypatch, tmp_path):
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    monkeypatch.setenv("CYCLONEDDS_URI", "file:///keep.xml")
    path = tmp_path / "vision_rx.xml"
    path.write_text("<CycloneDDS/>")
    kw = dict(dynamic_obstacles="true", vision_v049="true",
              vision_dds_rx="true", vision_dds_rx_xml=str(path))
    for flag in (False, True):
        nodes = launch(**kw, **({"vision_v0410": "true"} if flag else {}))
        for key in ("depth_pipeline", "obstacle_detector", "color_enhance", "yolo_detector"):
            assert nodes[key]["additional_env"]["CYCLONEDDS_URI"] == path.as_uri()
            assert any(isinstance(p, dict) and p.get("vision_v0410") for p in nodes[key]["parameters"]) == flag
    for invalid in (dict(vision_v049="false"), dict(align="hw"), dict(enhance="false"),
                    dict(capture_guard="false"), dict(vision_v048="false")):
        with pytest.raises(RuntimeError):
            launch(**{**kw, "vision_v0410": "true", **invalid})


def raw(encoding="rgb8"):
    image = np.zeros((20, 32, 3), np.uint8)
    image[:, :, 0 if encoding == "rgb8" else 2] = 255
    return SimpleNamespace(encoding=encoding, data=image.tobytes(), header=object(),
                           height=20, width=30, step=96)


@pytest.mark.parametrize("encoding", ["rgb8", "bgr8"])
def test_preview_preserves_header_size_and_channels(encoding):
    msg = raw(encoding)
    data = msg.data
    output = encode_raw(msg, SimpleNamespace)
    bgr = cv2.imdecode(np.frombuffer(output.data, np.uint8), cv2.IMREAD_COLOR)
    assert bgr.shape == (20, 30, 3) and bgr[0, 0, 2] > 250
    assert output.header is msg.header and data == msg.data


def test_preview_cadence_demand_stale_and_error_recovery():
    events, sent = [], []
    done = threading.Event()
    pub = SimpleNamespace(get_subscription_count=lambda: 0, publish=sent.append)
    answers = iter([True, False, True, True, True])
    def record(key):
        events.append(key)
        done.set()
    p = RawPreview(pub, SimpleNamespace, lambda _: next(answers), record, lambda *a, **k: None)
    try:
        msg = raw()
        p.offer(msg, 1, 0.)
        assert done.wait(2)
        done.clear()
        pub.get_subscription_count = lambda: 1
        p.offer(msg, 2, .19)
        assert not events[1:] and p.due == .2
        for t, m in [(.21, msg), (.42, SimpleNamespace()), (.63, msg)]:
            p.offer(m, 3, t)
            assert done.wait(2)
            done.clear()
    finally:
        p.close()
    assert not p.worker.is_alive()
    assert events == ["preview_idle", "preview_stale", "preview_error", "preview_published"]
    assert len(sent) == 1 and sent[0].header is msg.header


@pytest.mark.parametrize("radius", [0, 1, 12, 25])
def test_dilation_matches_full_frame(radius):
    rng = np.random.default_rng(410)
    tracker = Tracker()
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (radius*2+1,)*2)
    for _ in range(80):
        image = np.zeros((120, 160), np.uint8)
        x, y = rng.integers([0, 0], [160, 120])
        image[y:y+30, x:x+40] = 1
        full = cv2.dilate(image, kernel) > 0
        u, v = rng.uniform([-40, -40], [165, 125])
        points = np.array([[u, v], [u+45, v-2], [u+40, v+27], [u+4, v+26]])
        obj = SimpleNamespace(poly_px=points.tolist(), foot_px=(points+[10, 4]).tolist())
        for top in (False, True):
            assert tracker.occluded_fraction(obj, image.view(bool), top, dilate=kernel) == (
                tracker.occluded_fraction(obj, full, top))


@pytest.mark.parametrize("bands", [1, 2, 3])
def test_direct_bands(bands):
    native = pytest.importorskip("robot7dof_vision._spatial")
    a, b = [BandedDepthFilter(bands=bands) for _ in range(2)]
    b.direct_mm = True
    b.candidate_filter = native.fill_candidates
    for f in (a, b):
        f.spatial, f.native_select = native, native.temporal
    rng = np.random.default_rng(410)
    try:
        for i in range(24):
            if i == 9:
                a.reset()
                b.reset()
            d = rng.integers(695, 706, (97 if i < 14 else 83, 101), np.uint16)
            d[rng.random(d.shape) < (i%5)*.12] = 0
            np.testing.assert_array_equal(a.apply_mm(d), b.apply_mm(d))
            assert a.last_stats == b.last_stats
            for u, v in zip(a.subs, b.subs):
                np.testing.assert_array_equal(u.temporal.state, v.temporal.state)
    finally:
        for f in (a, b):
            if f.pool:
                f.pool.shutdown()


def test_advisory_caps_and_loss_of_fast():
    from robot7dof_vision.depth_budget import ColorBudget, DepthBudget
    color = ColorBudget(balanced=True, redistribute=True)
    assert color.rate(0, 1.) == 16
    for level, cap in enumerate((16, 16, 15, 8)):
        color.update(level, 1.)
        assert color.rate(0, 1.1) == cap
        assert color.rate(7, 1.1) == 7
    assert color.rate(0, 2.) == 16
    for level, base, boost in ((1, 12, 15), (2, 8, 14), (3, 4, 4)):
        for hz in (24, 30):
            hd = DepthBudget(dynamic=True, windowed=True, balanced=True, redistribute=True)
            hd.level = level
            for i in range(hz):
                hd.observe(i/hz, 1+i/hz, True, .020)
                hd.published(.06)
            hd.observe(1., 2., True, .020)
            assert hd.rate(0, 1.) == (boost if hz == 30 else base)
            assert hd.rate(3, 1.) == 3
            hd.overrun()
            hd.observe(1.03, 2.03, True, .020)
            assert hd.rate(15, 1.03) == base
            assert hd.rate(15, 2.) == 4


def test_native_edge_scores():
    from robot7dof_vision.color_pose import TopFaceFitter
    native = pytest.importorskip("robot7dof_vision._fit")
    a, b = (TopFaceFitter(np.eye(3), np.zeros(5), native=x) for x in (False, True))
    rng = np.random.default_rng(410)
    for m in (1, 17, 51, 240):
        g = rng.normal(0, 8, (101, 111, 6)).astype(np.float32)
        j = np.array([[1.37, -.1], [.08, 1.4]])
        k = dict(g=g, J=j, Jn=np.linalg.inv(j).T, lw=np.array([68., 28.]), clip=12., p0=np.array([57., 48.]))
        q = rng.uniform([-7, -7, -3, -1.5], [7, 7, 3, 1.5], size=(m, 4))
        np.testing.assert_allclose(b._edges(q, k), a._edges(q, k), atol=2e-14, rtol=0)
    for wrong in (g, np.zeros(90, np.float64), np.zeros(89, np.float32)):
        with pytest.raises(ValueError):
            native.edge_scores(wrong, np.ones(8), 1, 15, 1.)
    with pytest.raises(ValueError):
        native.edge_scores(g, g, 2**30, 2**30, 1.)
    with pytest.raises(ValueError):
        native.project_edges(q, q, q, q, q, q, 3, 15)


@pytest.mark.parametrize("xy,yaw,lw,h", [
    ((-90, 63), -40, (28., 28.), 92.), ((187, 42), 7, (28., 28.), 92.),
    ((10, -120), 33, (28., 28.), 92.), ((-60, 40), 20, (92., 28.), 28.)])
def test_native_pose_matches_reference(xy, yaw, lw, h):
    pytest.importorskip("robot7dof_vision._fit")
    data = runpy.run_path(str(Path(__file__).with_name("test_color_pose.py")))
    img, d, poly = data["scene"](*xy, yaw, lw=lw, h=h, bad_depth=h == 92.)
    target = data["measurer"]().measure(0, "hop", .9, poly, d)
    for image in (img, np.full_like(img, 90)):
        fits = [data["TopFaceFitter"](data["K"], data["D"], native=flag).fit(
            image, target.top_center_cam, target.R_cam, lw, h, poly) for flag in (False, True)]
        if image is img:
            assert all(fits)
            np.testing.assert_allclose(list(vars(fits[0]).values()), list(vars(fits[1]).values()),
                                       atol=1e-12, rtol=0)
        else:
            assert fits == [None, None]


def test_mask_window_limits():
    from robot7dof_vision.engine_output import mask_window
    assert mask_window([23.6, 99.6, 81., 111.1]) == (21, 105, 83, 122)
    for box in ([0, 10, 30, 40], [10, 10, 1000, 700], [10, 10, 40, 720],
                [9, 20, 9, 40], [25, np.nan, 55, 120]):
        assert mask_window(box) is None


def test_ultralytics_mask_output(monkeypatch):
    from robot7dof_vision.engine_output import EngineOutput
    torch = pytest.importorskip("torch")
    ultra = pytest.importorskip("ultralytics")
    if ultra.__version__ != "8.4.257":
        pytest.skip("requires validated Ultralytics release")
    from ultralytics.engine.results import Results
    from ultralytics.utils import ops
    events = []
    reader = EngineOutput(ultra.__version__, events.append)
    image = np.zeros((720, 1280, 3), np.uint8)
    generator = torch.Generator().manual_seed(410)

    def result(x, y, n=1):
        boxes = torch.tensor([[x, y+8, x+75.8, y+78.6, .89, 0.]] * n)
        # Use the real dense mask path, including disconnected components.
        proto = torch.randn((2, 184, 320), generator=generator)
        coeff = torch.randn((n, 2), generator=generator)
        masks = ops.process_mask(proto, coeff, boxes[:, :4], (736, 1280), upsample=True)
        ops.scale_boxes((736, 1280), boxes[:, :4], image.shape)
        return Results(image, "test", {0: "hop"}, boxes=boxes, masks=masks)

    for i in range(12):
        r = result(75.5+i*66, 100.25+i*35)
        cls, conf, polys = reader.read(r)
        np.testing.assert_array_equal(cls, r.boxes.cls.numpy())
        np.testing.assert_array_equal(conf, r.boxes.conf.numpy())
        np.testing.assert_array_equal(polys[0], r.masks.xy[0])
    assert events.count("mask_roi_verified") == 1 and events.count("mask_roi") == 12
    for r in (result(0., 10.), result(50., 150., 2)):
        for a, b in zip(reader.read(r)[2], r.masks.xy, strict=True):
            np.testing.assert_array_equal(a, b)
    assert events.count("mask_full") == 2
    reader = EngineOutput(ultra.__version__, events.append)
    r = result(50., 150.)
    monkeypatch.setattr(reader, "_polygon", lambda *args: np.zeros((4, 2)))
    np.testing.assert_array_equal(reader.read(r)[2][0], r.masks.xy[0])
    assert not reader.roi and "mask_roi_mismatch" in events


@pytest.mark.parametrize("k", [3, 5])
def test_fill_candidates_matches_full(k):
    native = pytest.importorskip("robot7dof_vision._spatial")
    from robot7dof_vision.preprocess import fill_small_holes_mm
    rng = np.random.default_rng(42)
    calls = []
    def fill(*args):
        calls.append(True)
        return native.fill_candidates(*args)
    for fraction in (.45, .5, .75):
        for radius in (0, 4, 10, 65535):
            for noise in (.005, .02, .3):
                d = rng.integers(680, 685, (70, 160), np.uint16)
                d[:25] = 0
                d[40:60, 60:90] = 65535
                d[45, 70] = 0
                d[rng.random(d.shape) < noise] = 0
                ref, count = fill_small_holes_mm(d, k, fraction, radius)
                new, filled = fill_small_holes_mm(d, k, fraction, radius, candidate_filter=fill)
                assert count == filled
                np.testing.assert_array_equal(new, ref)
    assert 0 < len(calls) < 36
    for bad in (d, np.zeros(d.size-1, np.uint8)):
        with pytest.raises(ValueError):
            native.fill_candidates(d, *d.shape, k, .5, 10, bad)


def test_band_failure_waits_for_worker(monkeypatch):
    f = BandedDepthFilter(bands=2)
    f.direct_mm = True
    busy, release, ended = threading.Event(), threading.Event(), threading.Event()
    def write(i, *args):
        if i:
            busy.set()
            assert release.wait(3)
            ended.set()
            return {}
        assert busy.wait(2)
        threading.Timer(.04, release.set).start()
        raise ValueError("synthetic band failure")
    monkeypatch.setattr(f, "_write_band", write)
    try:
        with pytest.raises(ValueError, match="synthetic band failure"):
            f.apply_mm(np.ones((24, 42), np.uint16))
        assert ended.is_set()
    finally:
        release.set()
        if f.pool:
            f.pool.shutdown()


def test_preview_supersedes_only_pending_frame(monkeypatch):
    from robot7dof_vision import unity_preview
    started, release, done = threading.Event(), threading.Event(), threading.Event()
    sent, counts = [], []
    def encode(msg, _):
        started.set()
        assert release.wait(3)
        return msg
    def send(msg):
        sent.append(msg)
        if len(sent) == 2:
            done.set()
    monkeypatch.setattr(unity_preview, "encode_raw", encode)
    pub = SimpleNamespace(get_subscription_count=lambda: 1, publish=send)
    p = RawPreview(pub, SimpleNamespace, lambda _: True, counts.append, lambda *a, **kw: None)
    try:
        p.offer(1, 1., 0.)
        assert started.wait(2)
        p.offer(2, 2., .21)
        p.offer(3, 3., .42)
        release.set()
        assert done.wait(2)
    finally:
        release.set()
        p.close()
    assert sent == [1, 3] and counts.count("preview_overwrite") == 1
