import sys

import numpy as np
import pytest

pytest.importorskip("cv2")
try:
    from robot7dof_vision import camera_view as cv
except ImportError:
    sys.path.insert(0, "/tmp/mockros")
    from robot7dof_vision import camera_view as cv


def _frames():
    col = np.full((480, 640, 3), (60, 90, 120), np.uint8)
    d = np.full((480, 640), 0.710, np.float32)
    d[:64] = 0
    d[200:240, 300:340] = 0.660          # khối cao 50 mm
    return {"color": col, "enhanced": col.copy(), "depth": d, "filtered": d.copy()}


def test_compose_and_probe():
    f = _frames()
    img, board = cv.compose(f, "height", grid=True, ref_roi=[182, 356, 202, 377])
    assert img.shape == (960 + cv.BAR, 1280, 3) and abs(board - 0.710) < 1e-3
    K = np.array([[453.8, 0, 322.9], [0, 453.8, 243.2], [0, 0, 1]])
    lines = cv.probe(f, 320, 220, K, np.zeros(5), board)
    assert any("cao hon mat van 50 mm" in s for s in lines)
    T = np.eye(4)
    T[2, 3] = 0.71
    assert any(s.startswith("he world") for s in cv.probe(f, 320, 220, K, np.zeros(5), board, T))


def test_missing_and_unregistered():
    f = {"depth": np.full((400, 640), 0.7, np.float32)}
    img, _ = cv.compose(f, "range")
    assert img.shape == (960 + cv.BAR, 1280, 3)
    assert cv.probe(f, 10, 10, None, None, 0.7)[0] == "u=10 v=10"


def test_hd_frames_map_to_source_pixels():
    col = np.zeros((720, 1280, 3), np.uint8)
    d = np.full((720, 1280), 0.710, np.float32)
    d[330:420, 600:700] = 0.610
    f = {"color": col, "filtered": d}
    img, board = cv.compose(f)
    assert img.shape == (960 + cv.BAR, 1280, 3)
    K = np.array([[907.6, 0, 645.8], [0, 907.6, 363.0], [0, 0, 1]])
    lines = cv.probe(f, 325, 245, K, np.zeros(5), board)    # ô 640x480 -> pixel 650, 367 trên ảnh 1280x720
    assert lines[0].startswith("u=650 v=367")
    assert any("cao hon mat van 100 mm" in s for s in lines)
