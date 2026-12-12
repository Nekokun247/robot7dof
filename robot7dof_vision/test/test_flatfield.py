import os
import sys

import numpy as np
import pytest

pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
try:
    from robot7dof_vision.depth_flatfield import fit_bias
except ImportError:
    sys.path.insert(0, "/tmp/mockros")
    from robot7dof_vision.depth_flatfield import fit_bias
from robot7dof_vision.preprocess import DepthRegistrarFast, bias_map  # noqa: E402

K = np.array([[957.0, 0, 641.3], [0, 957.0, 394.0], [0, 0, 1]])


def bowl_scene():
    """Mặt ván phẳng nghiêng nhẹ ở 0.705 m, camera thêm sai số lõm trong miền 1/z (tâm xa hơn mép ~6 mm)."""
    vv, uu = np.mgrid[0:800, 0:1280].astype(float)
    x, y = (uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1]
    zp = 0.705 / (1 - 0.01 * x - 0.005 * y)                 # mặt phẳng thật
    c_true = -0.012 * (1 - (x ** 2 + y ** 2) / 0.25)          # 1/m: tâm 1/z nhỏ hơn -> đo xa hơn
    z = 1.0 / (1.0 / zp + c_true)
    return z, zp, c_true


def test_fit_bias_removes_bowl():
    z, zp, _ = bowl_scene()
    rng = np.random.default_rng(0)
    zn = z + rng.normal(0, 0.0007, z.shape)
    zn[300:380, 500:600] -= 0.06                              # một vật lạ: phải bị loại
    mask = np.zeros(z.shape, bool)
    mask[150:650, 300:1000] = True
    r = fit_bias(zn, K, np.zeros(5), mask, degree=3)
    assert r["bowl_mm"] > 3.0
    assert r["rms_before_mm"] > 0.8 and r["rms_after_mm"] < 0.8   # nhiễu 0.7 mm còn lại là chính


def test_registrar_applies_bias():
    z, zp, _ = bowl_scene()
    mask = np.zeros(z.shape, bool)
    mask[150:650, 300:1000] = True
    r = fit_bias(z, K, np.zeros(5), mask, degree=3)
    c = bias_map(r["coef"], 3, (1280, 800), K)
    d16 = np.round(z * 1000).astype(np.uint16)
    reg = DepthRegistrarFast(K, np.zeros(5), (1280, 800), K, np.zeros(5), (1280, 800), np.eye(3), [0, 0, 0], bands=2)
    reg.set_bias(c / 1000.0)
    out = reg.apply(d16).astype(float) / 1000.0
    sel = mask & (out > 0)

    def plane_dev(zz):                                        # lệch so với mặt phẳng khớp tốt nhất (mm)
        vv, uu = np.nonzero(sel)
        x, y = (uu - K[0, 2]) / K[0, 0] * zz[sel], (vv - K[1, 2]) / K[1, 1] * zz[sel]
        A = np.column_stack([x, y, np.ones_like(x)])
        co, *_ = np.linalg.lstsq(A, zz[sel], rcond=None)
        return np.abs(zz[sel] - A @ co).max() * 1000

    # chỉ bù phần cong; độ xa tuyệt đối do inv_offset quyết định
    assert plane_dev(out) < 1.5 < plane_dev(z)                # 1.5: làm tròn mm ở đầu vào và đầu ra
