import sys

import numpy as np
import pytest

pytest.importorskip("cv2")
try:
    from robot7dof_vision.check_depth import overlay, roi_series_mm
except ImportError:  # chạy ngoài ROS (không có rclpy)
    sys.path.insert(0, "/tmp/mockros")
    from robot7dof_vision.check_depth import overlay, roi_series_mm


def _frames(n=10):
    rng = np.random.default_rng(1)
    out = []
    for _ in range(n):
        d = np.full((480, 640), 0.662, np.float32) + rng.normal(0, 0.0005, (480, 640)).astype(np.float32)
        d[200:260, 300:380] -= 0.040          # khối cao 40 mm
        d[:64] = 0                            # dải không có độ sâu
        out.append(d)
    return out


def test_roi_series_block_height():
    fr = _frames()
    board = roi_series_mm(fr, (100, 300, 160, 360))
    block = roi_series_mm(fr, (310, 210, 370, 250))
    assert board.size == block.size == 10
    assert abs((np.median(board) - np.median(block)) - 40.0) < 0.5


def test_roi_series_skips_holes():
    assert roi_series_mm(_frames(), (100, 0, 160, 60)).size == 0


def test_overlay_shape():
    fr = _frames(3)
    img = np.zeros((480, 640, 3), np.uint8)
    assert overlay(img, fr).shape == (480, 640, 3)
    assert overlay(None, fr).shape == (480, 640, 3)
