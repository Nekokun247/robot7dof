"""v0.31: tham số làm mượt / gửi đích trước từ PC xuống MCU. Tắt thì gói TRAJ_BEGIN phải y như trước (chạy được với firmware cũ)."""
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot7dof_bridge"))
import pc_tool  # noqa: E402
import traj_runner as tr  # noqa: E402
from trajectory import JointLimits  # noqa: E402


@pytest.fixture(autouse=True)
def _restore():
    old = (tr.DRIVER_SMOOTH, tr.DRIVER_LEAD_PCT, tr.DRIVER_ACC_FACTOR, tr.DRIVER_ACC_MIN_FACTOR)
    yield
    tr.DRIVER_SMOOTH, tr.DRIVER_LEAD_PCT, tr.DRIVER_ACC_FACTOR, tr.DRIVER_ACC_MIN_FACTOR = old


class _Traj:
    limits = JointLimits.default()

    def __init__(self, a):
        self.a = np.asarray(a, float)

    def peaks(self):
        return np.zeros(7), self.a, None, None


def test_begin_payload_length():
    sent = []
    link = pc_tool.RobotLink.__new__(pc_tool.RobotLink)
    link.request = lambda cmd, pay=b"", **k: (sent.append(pay), ("OK", b"\x40\x03"))[1]
    link.traj_begin(20, 8)
    link.traj_begin(20, 8, 4, 100)
    assert sent[0] == bytes([20, 0, 8, 0, 0, 3, 0, 0])              # byte 5 = 3: cả firmware v0.16..v0.32 cũng hiểu là F1/FC
    assert sent[1] == sent[0] + bytes([4, 100])


def test_shape_args_only_when_on():
    tr.DRIVER_SMOOTH, tr.DRIVER_LEAD_PCT = 0, 0
    assert tr.shape_args() == ()
    tr.DRIVER_SMOOTH, tr.DRIVER_LEAD_PCT = 4, 100
    assert tr.shape_args() == (4, 100)


def test_driver_acc_follows_trajectory_between_floor_and_table():
    amax = JointLimits.default().amax[:6]
    tr.DRIVER_ACC_FACTOR, tr.DRIVER_ACC_MIN_FACTOR = 1.0, 0.5
    tr.DRIVER_LEAD_PCT = 0
    assert np.allclose(tr.driver_acc(_Traj([1] * 7)), amax)                 # tắt: như v0.30
    tr.DRIVER_LEAD_PCT = 100
    assert np.allclose(tr.driver_acc(_Traj([1] * 7)), 0.5 * amax)           # quỹ đạo nhẹ: sàn
    assert np.allclose(tr.driver_acc(_Traj([500] * 7)), amax)               # quỹ đạo gắt: trần
    assert tr.driver_acc(_Traj([30] * 7))[0] == pytest.approx(45.0)         # J1: 1.5 x đỉnh, giữa 30 và 60


class _OldFw:
    """Firmware v0.30: TRAJ_BEGIN 10 byte bị ERR_LEN."""
    last_reject = None

    def __init__(self):
        self.acc = None

    def stream_setup(self, v, a):
        self.acc = list(a)
        return "OK", b""

    def traj_begin(self, *a):
        return ("ERR_LEN" if len(a) > 2 else "ERR_BUSY"), None


@pytest.mark.parametrize("abs_acc, want", [(0.0, [180, 180, 270, 360, 540, 540]), (120.0, [120] * 6), (200.0, [180, 180, 200, 200, 200, 200])])
def test_online_acc_and_old_firmware_message(abs_acc, want):
    tr.DRIVER_SMOOTH, tr.DRIVER_LEAD_PCT = 4, 100
    lim, L, out = JointLimits.default(), _OldFw(), []
    r = tr.OnlineRunner(L, lim.vmax, lim.amax, acc_factor=3.0, acc_dps2=abs_acc, on_done=lambda ok, m: out.append((ok, m)))
    r.start(); r.join(2)
    assert L.acc == pytest.approx(want)
    assert out and out[0][0] is False and "v0.31" in out[0][1]


def test_sim_link_accepts_and_validates():
    from sim_link import SimLink
    L = SimLink()
    L.homed = 0x7F
    assert L.traj_begin(20, 2)[0] == "ERR_PARAM"                    # chưa STREAM_SETUP: như firmware
    L.stream_setup([10] * 6, [60] * 6)
    assert L.traj_begin(20, 2, 4, 100)[0] == "OK"
    L.stop(); time.sleep(0.05)
    L.stream_setup([10] * 6, [60] * 6)
    assert L.traj_begin(20, 2, 0, 100)[0] == "ERR_PARAM"
