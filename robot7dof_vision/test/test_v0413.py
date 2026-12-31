"""T20 regression and synthetic camera tests, without ROS."""
import json
from pathlib import Path
import runpy

import cv2
import numpy as np
import pytest

from robot7dof_vision.targets import Target, TargetMeasurer, TargetSmoother, rejection, validated
from robot7dof_vision.obstacles import Obstacle, distinct_boxes, pixel_rays
from robot7dof_vision.target_evidence import TargetEvidence

BOX = (28., 28., 92.)


def sample(**kw):
    args = dict(cls=0, name="hop", conf=.8, ok=True, size_mm=BOX, graspable=True,
                center_cam=np.array([0., 0., .65]), top_center_cam=np.array([0., 0., .604]),
                R_cam=np.diag([1., -1., -1.]))
    return Target(**{**args, **kw})


@pytest.mark.parametrize("kw,reason", [
    (dict(size_mm=(30.7, 14.5, 31.4)), "size"), (dict(size_mm=(92, 28, 28)), None),
    (dict(size_mm=(18, 38, 100)), None), (dict(size_mm=(28, 28, 100.01)), "size"),
    (dict(name="unknown"), "class"), (dict(ok=False), "unmeasured"),
    (dict(observed=False), "held"), (dict(conf=float("nan")), "invalid"),
    (dict(R_cam=-np.eye(3)), "invalid"), (dict(center_cam=None), "invalid"),
    (dict(size_mm=(28, 28, np.inf)), "invalid")])
def test_gate(kw, reason):
    assert rejection(sample(**kw), BOX) == reason


def test_synthetic_depth():
    from test_targets import K, D, add_box, board_depth, mask_poly, frames, background_from_frames
    z, x, y = board_depth()
    rng = np.random.default_rng(413)
    bg = background_from_frames(frames(z, 10, rng), K, D)
    meter = TargetMeasurer(K, D, pixel_rays(z.shape, K, D), bg.plane)
    for size, expected in [(BOX, None), ((92, 28, 28), None), ((31, 15, 31), "size")]:
        depth = add_box(z, x, y, -60, 30, *size, 30)
        t = meter.measure(0, "hop", .85, mask_poly(z, depth), frames(depth, 1, rng)[0])
        assert rejection(t, BOX) == expected, t


def test_reconfirm_and_no_color_inheritance():
    smooth = TargetSmoother(hold=0)
    counts = []

    def step(raw):
        items = smooth.update(validated(raw, BOX, counts.append))
        return validated(items, BOX, counts.append, final=True)

    for ready in [False, False, True]:
        t, = step([sample(pose_src="color")])
        assert t.graspable == t.stable == ready
    assert not step([sample(size_mm=(31, 15, 31))])
    assert counts == ["target_raw_size"]
    assert not smooth.tracks
    t, = step([sample()])
    assert not t.graspable and t.pose_src == "depth"
    assert not step([])
    assert len(step([sample(), sample()])) == 2


def test_static_containment_and_reappearance():
    parent = Obstacle(np.zeros(3), np.zeros(3), (80, 60, 40), 0, np.eye(3), 100, False, [])
    child = Obstacle(np.zeros(3), np.zeros(3), (40, 20, 20), 0,
                     np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]), 40, False, [])
    tracks = [dict(id=i, miss=0, moving=False) for i in [1, 2]]
    items = [(1, parent), (2, child)]
    events = []
    assert distinct_boxes(items, tracks, events.append) == items[:1]
    for key in ("miss", "moving", "move_streak"):
        tracks[0][key] = 1
        assert distinct_boxes(items, tracks, events.append) == items
        tracks[0][key] = 0
    for i in (1, 2):
        child.center_cam[i] = .0101
        assert distinct_boxes(items, tracks, events.append) == items
        child.center_cam[i] = 0.
    assert events == ["contained_static_samples"]


def test_bounded_capture(tmp_path):
    counts = []
    recorder = TargetEvidence(tmp_path, counts.append)
    img = np.full((16, 20, 3), 120, np.uint8)
    recorder.capture(5., 4.98, img, [sample(size_mm=(31, 15, 31))], BOX)
    img[:] = 0
    recorder.capture(6., None, img, [], BOX)
    recorder.close()
    f, = recorder.root.glob("*.json")
    assert json.loads(f.read_text())["candidates"][0]["rejected"] == "size"
    assert cv2.imread(str(f.with_suffix(".jpg"))).mean() == 120
    assert counts == ["evidence_saved"]
    bad = TargetEvidence(f, counts.append)
    bad.capture(7., None, img, [], BOX)
    bad.close()
    assert counts[-1] == "evidence_error"


def test_chain():
    launch = runpy.run_path(str(Path(__file__).with_name("test_v046.py")))["LaunchTests"]().launch
    opts = dict(dynamic_obstacles="true", vision_v049="true", vision_v0410="true", vision_v0411="true")
    with pytest.raises(RuntimeError, match="vision_v0412"):
        launch(**opts, vision_v0413="true")
    opts.update(vision_v0412="true")
    assert not launch(**opts)["yolo_detector"]["parameters"][-1]["vision_v0413"]
    nodes = launch(**opts, vision_v0413="true", vision_evidence_dir="/tmp/test")
    for n in ("yolo_detector", "obstacle_detector"):
        assert nodes[n]["parameters"][-1]["vision_v0413"]
    assert nodes["yolo_detector"]["parameters"][-1]["vision_evidence_dir"] == "/tmp/test"


def test_held_union_preserves_both_volumes_and_does_not_mutate_tracks():
    K = np.array([[800., 0., 300.], [0., 800., 200.], [0., 0., 1.]])
    D = np.zeros(5)
    parent = Obstacle(np.array([0., 0., .6]), None, (80, 60, 40), 0, np.eye(3), 100, False, [])
    child = Obstacle(np.array([.025, 0., .609]), None, (40, 20, 30), 0, np.eye(3), 40, False, [])
    items = [(1, child), (2, parent)]
    tracks = [dict(id=1, miss=1, moving=False), dict(id=2, miss=0, moving=False)]
    counts = []
    (oid, merged), = distinct_boxes(items, tracks, counts.append, K, D)
    assert oid == 2 and counts == ["covered_held_samples"]
    np.testing.assert_allclose(merged.size_mm, (90, 60, 48))
    np.testing.assert_allclose(merged.top_center_cam, [0., 0., .624])
    assert len(merged.foot_px) == len(merged.poly_px) == 4
    assert parent.size_mm == (80, 60, 40) and parent.poly_px == []
    for key in ("moving", "miss"):
        tracks[1][key] = 1
        assert distinct_boxes(items, tracks, counts.append, K, D) == items
        tracks[1][key] = 0
    child.center_cam[0] += .00001
    assert distinct_boxes(items, tracks, counts.append, K, D) == items


def test_measure_pair_lifecycle(monkeypatch):
    import threading
    import time
    from unittest.mock import MagicMock
    pytest.importorskip("rclpy")
    from robot7dof_vision import yolo_detector as y

    node = MagicMock()
    node._pair_age.return_value = .02
    node._proc_lock = threading.Lock()
    node._last_processed_stamp = None
    node.smoother = TargetSmoother(hold=0)
    node._t_align = time.monotonic()
    node.color_box = BOX
    node._near_each_other.return_value = False
    node.v0413 = node.smooth_enabled = True
    node.stats = dict(n=0, infer=[], measure=[], no_depth=0)
    monkeypatch.setattr(y, "depth16_view", lambda msg: np.ones((4, 4)))
    cases = ("good", "good", "good", "bad", "good", "missing", "empty", "good", "mixed")
    for i, case in enumerate(cases):
        msg = MagicMock()
        msg.header.stamp.sec = 123
        msg.header.stamp.nanosec = i * 70000000
        dets = [(0, "hop", .7, np.zeros((4, 2)))] * {"empty": 0, "mixed": 2}.get(case, 1)
        bad = sample(size_mm=(30.7, 14.5, 31.4))
        node.measurer.measure.side_effect = [bad if case == "bad" else sample(), bad]
        depth = None if case == "missing" else msg
        y.YoloDetector.measure_pair(node, (msg, depth, np.zeros((4, 4, 3)), dets, 0., 0., 0., 0., 0., {}))
        result = node.publish.call_args.args[1]
        assert len(result) == int(case in ("good", "mixed"))
        if result:
            assert result[0].graspable == (i == 2)
    assert node.publish.call_count == 9 and node.evidence.capture.call_count == 4
