"""camera_rate: phân biệt tụt khung ở driver / USB với rơi trên đường truyền (không cần camera)."""
import os

import pytest

from robot7dof_vision import camera_rate as cr


def test_rate():
    hz, med, mx = cr.rate([0.1 * i for i in range(11)])
    assert hz == pytest.approx(10.0) and med == pytest.approx(100.0) and mx == pytest.approx(100.0)
    assert cr.rate([1.0, 1.0, 2.0]) is None


@pytest.mark.parametrize("args, text", [
    ((9.4, 9.4, 30, 106.0), "thưa đều"), ((9.4, 9.4, 30, 33.0), "mất cả cụm"), ((29.8, 9.4, 30, 33.0), "ĐƯỜNG TRUYỀN"),
    ((29.8, 29.5, 30, 33.0), "đủ nhịp ("), ((None, None, 30), "không nhận được camera_info"), ((29.8, None, 30, 33.0), "không nhận được ảnh")])
def test_verdict(args, text):
    assert text in cr.verdict(*args)


def test_usb(tmp_path):
    for name, ven, sp in (("1-1", "2bc5", "480"), ("2-1", "046d", "12")):
        os.makedirs(tmp_path / name)
        (tmp_path / name / "idVendor").write_text(ven + "\n")
        (tmp_path / name / "speed").write_text(sp + "\n")
    assert "480 Mbit/s" in cr.usb_text(str(tmp_path)) and "USB 2" in cr.usb_text(str(tmp_path))
    assert "không thấy" in cr.usb_text(str(tmp_path), "ffff")
