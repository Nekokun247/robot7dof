import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robot7dof_vision.derive_intrinsics import derive, estimate_similarity  # noqa: E402


def test_recovers_scale_and_crop():
    rng = np.random.default_rng(0)
    big = (rng.random((960, 1280)) * 255).astype(np.uint8)
    big = cv2.GaussianBlur(big, (0, 0), 2.0)
    for _ in range(300):                                  # thêm chi tiết có cạnh sắc
        x, y = rng.integers(0, 1240), rng.integers(0, 920)
        cv2.rectangle(big, (int(x), int(y)), (int(x + rng.integers(5, 40)), int(y + rng.integers(5, 40))),
                      int(rng.integers(0, 255)), -1)
    big = cv2.cvtColor(big, cv2.COLOR_GRAY2BGR)
    vga = cv2.resize(big, (640, 480), interpolation=cv2.INTER_AREA)
    hd = big[120:840]                                     # phóng x2 rồi cắt 120 px trên dưới
    s, ang, tx, ty, rms, n = estimate_similarity(vga, hd)
    assert abs(s - 2.0) < 0.01 and abs(ang) < 0.1 and rms < 1.0 and n > 30
    K = np.array([[453.8, 0, 322.9], [0, 453.8, 243.2], [0, 0, 1]])
    Kh = derive(K, s, tx, ty)
    # INTER_AREA thu x2: tâm pixel lệch 0.5 px -> cx_hd = 2*cx + 0.5 (phóng x2) và cy_hd = 2*cy + 0.5 - 120
    assert abs(Kh[0, 0] - 907.6) < 5 and abs(Kh[0, 2] - 646.3) < 3 and abs(Kh[1, 2] - 366.9) < 3


def test_fallback_intrinsics_file(monkeypatch, tmp_path):
    from robot7dof_vision import ros_utils
    monkeypatch.setattr(ros_utils, "DATA_DIR", str(tmp_path))
    monkeypatch.setattr(ros_utils, "_INTR_CACHE", {})
    r = ros_utils.load_intrinsics(1280, 720)
    assert r is not None and abs(r[0][0, 0] - 907.6) < 1e-6
