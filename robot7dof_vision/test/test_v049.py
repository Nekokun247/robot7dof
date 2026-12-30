import os
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from robot7dof_vision.depth_budget import ColorBudget, DepthBudget
from robot7dof_vision.frame_schedule import FramePairer
from robot7dof_vision.transport_probe import SocketStats, socket_limits, udp_snapshot


def test_profile(monkeypatch):
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    kw = dict(dynamic_obstacles="true", vision_v049="true", vision_dds_rx="true")
    monkeypatch.delenv("CYCLONEDDS_URI", raising=False)
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    nodes = launch(**kw)
    for name in ("depth_pipeline", "color_enhance", "yolo_detector", "obstacle_detector"):
        env = nodes[name]["additional_env"]
        assert env["CYCLONEDDS_URI"] == "file:///test/config/cyclone_vision_rx.xml"
        if name != "obstacle_detector":
            assert any(isinstance(p, dict) and p.get("vision_v049") for p in nodes[name]["parameters"])
    assert "CYCLONEDDS_URI" not in launch(dynamic_obstacles="true")["depth_pipeline"]["additional_env"]
    monkeypatch.setenv("CYCLONEDDS_URI", "file:///custom.xml")
    assert "CYCLONEDDS_URI" not in launch(**kw)["depth_pipeline"]["additional_env"]
    monkeypatch.delenv("CYCLONEDDS_URI")
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    assert "CYCLONEDDS_URI" not in launch(**kw)["depth_pipeline"]["additional_env"]
    with pytest.raises(RuntimeError):
        launch(vision_v049="true")


@pytest.mark.parametrize("shape", [(1, 1), (51, 23), (800, 1280)])
def test_min2(shape):
    native = pytest.importorskip("robot7dof_vision._spatial")
    from robot7dof_vision.preprocess import decimate_min
    d = np.random.default_rng(49).integers(0, 65536, shape, dtype=np.uint16)
    d[::2, ::3] = 0
    d[:2, :2] = 0
    d[2:4, :2] = 65535
    ref = decimate_min(d, 2)
    np.testing.assert_array_equal(np.frombuffer(native.min2(d, *shape), np.uint16), ref.ravel())
    with pytest.raises(ValueError):
        native.min2(d, 1, 2147483647)


@pytest.mark.parametrize("persist", [0, 3, 255])
def test_temporal_equivalence(persist):
    native = pytest.importorskip("robot7dof_vision._spatial")
    from robot7dof_vision.preprocess import TemporalFilterMM
    a, b = [TemporalFilterMM(.3, 15., persist) for _ in range(2)]
    b.native_select = native.temporal
    rng = np.random.default_rng(49)
    for i in range(280):
        x = rng.integers(670, 710, (33, 71) if i < 275 else (60, 50), dtype=np.uint16)
        x[rng.random(x.shape) < .2] = 0
        x[0] = 0 if i else 500
        x[1] = 65535
        if i == 272:
            a.reset()
            b.reset()
        np.testing.assert_array_equal(a.apply(x), b.apply(x))
        np.testing.assert_array_equal(a.age, b.age)
    with pytest.raises(ValueError):
        native.temporal(x, x, x, x, *x.shape, 15., 3)


@pytest.mark.parametrize("holes", [.03, .14, .35])
def test_bands(holes):
    native = pytest.importorskip("robot7dof_vision._spatial")
    from robot7dof_vision.preprocess import BandedDepthFilter
    a, b = [BandedDepthFilter(bands=3) for _ in range(2)]
    a.spatial = b.spatial = native
    b.native_select = native.temporal
    rng = np.random.default_rng(49)
    for i in range(20):
        x = rng.integers(650, 670, (87, 124), dtype=np.uint16)
        x[21:60, 50:100] = 490+i
        x[rng.random(x.shape) < holes] = 0
        np.testing.assert_array_equal(a.apply_mm(x), b.apply_mm(x))
        assert a.last_stats == b.last_stats


def test_deadlines():
    t = [100.]
    pair = FramePairer(preferred_dt_s=.02, grace_s=.035, clock=lambda: t[0], deadline_wait=True)
    pair.add_color(1., "c")
    pair.add_depth(1.03, "d")
    assert pair.next(.12, 0) is None
    t[0] += .016
    assert pair.next(.12, 0) == ("c", "d")
    pair.add_color(2., "older")
    pair.add_depth(2.2, "d2")
    t[0] += .019
    assert pair.next(.12, 0) is None and pair.depths
    pair.add_color(2.19, "new")
    assert pair.next(.12, 0) == ("new", "d2")
    pair.add_depth(3., "d3")
    t[0] += .04
    assert pair.next(.12, 0) is None and not pair.depths


def test_caps_reversible():
    b = DepthBudget(True, True, True)
    b.level = 2
    for i in range(26):
        b.observe(i/25, i+1, True, .03)
        b.published(.045)
    assert b.rate(15, 1.) == 13 and b.rate(10, 1.) == 10
    b.observe(1.04, 27, False, .1)
    assert b.rate(15, 1.04) == 8 and b.rate(15, 2.) == 4
    c = ColorBudget(True)
    c.update(2, 1.)
    assert c.rate(0, 1.1) == 16 and c.rate(0, 2.) == 0


def test_per_socket(tmp_path, monkeypatch):
    fd = tmp_path/"5"/"fd"
    fd.mkdir(parents=True)
    for i in (1, 2):
        os.symlink("socket:[415]", fd/str(i))
    (tmp_path/"net").mkdir()
    (tmp_path/"net"/"udp6").write_text("header\nbad row\n0: a b 07 00:00FA 0:0 0 0 0 415 1 ptr 7\n")
    key = (5, 25, "depth_pipeline:depth_pipeline", 415)
    result = udp_snapshot({key[:2]: dict(name=key[2])}, tmp_path)
    assert result == {key: (7, 250)}
    monkeypatch.setattr("subprocess.run", lambda *a, **kw: SimpleNamespace(
        stdout="UNCONN x ino:415 sk:45\n\tskmem:(r0,rb65536,t0)\n"))
    stats = SocketStats()
    stats.update(2., result, socket_limits())
    stats.update(3., {key: (11, 10)})
    stats.update(4., {})
    stats.update(5., {key: (999, 10)})
    stats.update(6., {key: (1, 10), (5, 26, key[2], 415): (35, 0)})
    row, restarted = stats.summary()["sockets"]
    assert row["drops_delta"] == 4 and row["discontinuities"] == 2
    assert row["receive_limit_bytes"] == 65536 and row["observed_s"] == 1
    assert restarted["drops_delta"] is None
    assert not SocketStats().summary()["comparable"]


def test_message_ownership(monkeypatch):
    from robot7dof_vision.ros_utils import array_to_msg
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(Image=SimpleNamespace))
    for a in (np.arange(18, dtype=np.uint16).reshape(3, 6)[:, ::2], np.ones((2, 3, 3), np.uint8)):
        ref = a.tobytes()
        msg = array_to_msg(a, "16UC1" if a.ndim == 2 else "bgr8", None, direct=True)
        a.fill(0)
        assert bytes(msg.data) == ref and msg.data.typecode == "B"


@pytest.mark.parametrize("k", [3, 5])
def test_median_holes(k):
    from robot7dof_vision.preprocess import median_valid_mm
    rng = np.random.default_rng(49)
    for fraction in [0., .05, .3, .65, .99, 1.]:
        d = rng.integers(1, 65536, (125, 203), dtype=np.uint16)
        d[rng.random(d.shape) < fraction] = 0
        np.testing.assert_array_equal(median_valid_mm(d, k, compact=True), median_valid_mm(d, k))


@pytest.mark.parametrize("interval", [1, 2, 4, 30])
def test_adaptive_rate_keeps_phase(interval):
    from robot7dof_vision.frame_schedule import CaptureRateGate
    gate = CaptureRateGate(adaptive=True)
    rates = [(8., 13.)[(i // interval) % 2] for i in range(300)]
    kept = sum(gate.check(10 + i/30, i/30, rate) is None for i, rate in enumerate(rates))
    assert abs(kept - sum(rates)/30) <= 1
    assert gate.check(100., 100., 8.) is None  # long gap
    assert gate.check(100., 100., 13.) == "duplicate_skip"
    assert gate.check(99.99, 100.01, 8.) == "backward_skip"
    assert gate.check(10., 101., 8.) is None  # clock reset


def test_adaptive_color_returns_from_unlimited():
    from robot7dof_vision.frame_schedule import CaptureRateGate
    gate = CaptureRateGate(adaptive=True)
    assert gate.check(10., 100., 0.) is None
    assert gate.check(10.03, 100.03, 8.) == "rate_skip"
    assert gate.check(10.13, 100.13, 8.) is None
    assert gate.check(10.15, 100.15, 0.) is None
    assert gate.check(0., 100.16, 8.) is None  # monotonic epoch


def test_min2_full_domain_and_row_tails():
    native = pytest.importorskip("robot7dof_vision._spatial")
    from robot7dof_vision.preprocess import decimate_min
    levels = np.arange(65536, dtype=np.uint16).reshape(256, 256)
    for value in (0, 1, 32767, 32768, 65535):
        img = np.full((512, 512), value, dtype=np.uint16)
        for i, j in ((0, 0), (0, 1), (1, 0), (1, 1)):
            img[i::2, j::2] = levels
            np.testing.assert_array_equal(np.frombuffer(native.min2(img, *img.shape), np.uint16),
                                          decimate_min(img, 2).ravel())
            img[i::2, j::2] = value
    for width in range(1, 49):
        img = np.ascontiguousarray(levels[:7, :width])
        np.testing.assert_array_equal(np.frombuffer(native.min2(img, *img.shape), np.uint16),
                                      decimate_min(img, 2).ravel())


def test_explicit_worker_xml(monkeypatch, tmp_path):
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    monkeypatch.setenv("CYCLONEDDS_URI", "file:///existing.xml")
    xml = tmp_path/"custom.xml"
    kw = dict(vision_dds_rx="true", vision_dds_rx_xml=str(xml))
    with pytest.raises(RuntimeError):
        launch(**kw)
    xml.write_text("<CycloneDDS/>")
    nodes = launch(**kw)
    for name in ("depth_filter", "depth_filter_fast", "color_enhance", "obstacle_detector", "yolo_detector"):
        env = nodes[name]["additional_env"]
        assert env["CYCLONEDDS_URI"] == xml.as_uri()
        assert env["ROBOT7DOF_VISION_DDS_RX"] == "custom"
    assert os.getenv("CYCLONEDDS_URI") == "file:///existing.xml"
    with pytest.raises(RuntimeError):
        launch(vision_dds_rx_xml=str(xml))
    assert launch(vision_dds_rx="true")["depth_filter"]["additional_env"]["ROBOT7DOF_VISION_DDS_RX"] == "skipped_existing"


def test_udp_interval_does_not_invent_zero_drops():
    key = (5, 25, "depth_pipeline", 415)
    stats = SocketStats()
    assert stats.update(1., {key: (22, 125)})[0]["drops_delta"] is None
    row = stats.update(2.5, {key: (24, 0)})[0]
    assert row["drops_delta"] == 2 and row["observed_s"] == 1.5
    assert stats.update(3., {key: (24, 0)})[0]["drops_delta"] == 0
    assert not stats.update(4., {})
    assert stats.update(5., {key: (30, 10)})[0]["drops_delta"] is None
    assert stats.update(6., {key: (2, 5)})[0]["observed_s"] is None
