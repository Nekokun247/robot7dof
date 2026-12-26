"""v0.33: các công cụ dòng lệnh chạy thật trên STM32 ảo (nguyên mã firmware), và tương thích chéo PC v0.32 / firmware v0.32.
Lý do: online_check.py gọi servo_push() theo thứ tự tham số; khi đổi hàm đó thì không test nào báo."""
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_lossy_link import FW, ROOT, Mcu, exe, pytestmark                  # noqa: E402,F401

BR = ROOT / "robot7dof_bridge" / "robot7dof_bridge"
sys.path.insert(0, str(BR))
from robot_const import FW_VERSION                                          # noqa: E402

OLD = "d3894c3"                                                              # bridge v0.32.2 + firmware 0.32.0


@pytest.fixture
def mcu(exe):                                                                # noqa: F811
    m = Mcu(exe, 9)
    yield m
    m.close()


def run(folder, script, *args, timeout=60):
    r = subprocess.run([sys.executable, str(folder / script), *map(str, args)], capture_output=True, text=True, timeout=timeout)
    assert "Traceback" not in r.stderr, r.stderr
    return r.returncode, r.stdout


def test_pc_tool_read_commands(mcu):
    want = dict(ping="1.0", motion="", track="", linkdiag="Độ bền", state="OK", rtt="ms")
    for cmd, text in want.items():
        rc, out = run(BR, "pc_tool.py", mcu.port, cmd)
        assert rc == 0 and text in out, f"{cmd}: {out}"
    rc, out = run(BR, "pc_tool.py", mcu.port, "cpu", "--clear")
    assert rc == 0 and "Tải CPU" in out, out
    rc, out = run(BR, "pc_tool.py", mcu.port, "linkdiag")
    assert "CẢNH BÁO: driver" not in out and f"firmware {FW_VERSION}" in out


def test_drvcfg_reads_every_driver(mcu):
    rc, out = run(BR, "pc_tool.py", mcu.port, "drvcfg")
    assert rc == 0 and out.count("NHẢ TRỤC") == 6 and "J6: dòng tối đa 2944 mA, tốc độ tối đa 3000 rpm, Response Receive" in out, out
    assert "trên 2200 mA trong 2000 ms" in out and "J1, J2, J3, J4, J5, J6 sẽ nhả trục" in out


@pytest.mark.parametrize("args", [("--joints", "4,5,6", "--lead", "100", "--acc-dps2", "120"), ("--joints", "1,2,3,4,5,6", "--acc", "1.5")])
def test_online_check(mcu, args):
    rc, out = run(BR, "online_check.py", mcu.port, "--time", "3", *args)
    assert rc == 0 and "góc hiện tại" in out, out
    assert mcu.stat()["played"] >= 301


@pytest.fixture(scope="session")
def old_src(tmp_path_factory):
    if not shutil.which("git") or subprocess.run(["git", "cat-file", "-e", OLD], cwd=ROOT, capture_output=True).returncode:
        pytest.skip("cần lịch sử git để lấy bản v0.32")
    d = tmp_path_factory.mktemp("v032")
    tar = subprocess.run(["git", "archive", OLD, "firmware/App", "firmware/tests", "robot7dof_bridge/robot7dof_bridge"], cwd=ROOT,
                         capture_output=True, check=True).stdout
    subprocess.run(["tar", "-x", "-C", str(d)], input=tar, check=True)
    return d


GO = """
import sys, numpy as np
sys.path.insert(0, sys.argv[2])
import traj_runner
from robot_bridge import RobotBridge
traj_runner.DRIVER_LEAD_PCT, traj_runner.DRIVER_SMOOTH = 100, 4
b = RobotBridge(sys.argv[1], 460800); b.save_logs = False; b.on_log = lambda *a: None; b.wait_state(5.0)
assert b.ready_problem(wait_s=5.0) is None
q = np.array(b.state().position_deg); g = q + 5
r = b.execute([0, 1, 2], [q, (q + g) / 2, g], [[0] * 7, [3.75] * 7, [0] * 7])
print("KQ", r[0], round(float(np.abs(np.array(b.state().position_deg)[:6] - g[:6]).max()), 2), r[1].splitlines()[0])
b.close()
"""


def test_old_pc_with_new_firmware(mcu, old_src, tmp_path):
    (tmp_path / "go.py").write_text(GO)
    rc, out = run(tmp_path, "go.py", mcu.port, old_src / "robot7dof_bridge" / "robot7dof_bridge")
    assert rc == 0 and out.startswith("KQ True 0.0"), out


def test_new_pc_with_old_firmware(old_src, tmp_path):
    exe_old = tmp_path / "sim_old"
    src = [f"App/Src/{s}.c" for s in ("pc_frame", "motion", "monitor", "robot", "traj", "home_seq")]
    subprocess.run(["gcc", "-std=gnu11", "-O2", "-w", "-DSTART_BTN_Pin=8", "-DSTART_BTN_GPIO_Port=GPIOA", "-I", "tests/stubs", "-I", "App/Inc",
                    "-I", "tests", "tests/sim_mcu.c", *src, "-pthread", "-lm", "-o", str(exe_old)], cwd=old_src / "firmware", check=True)
    m = Mcu(exe_old, 9)
    try:
        (tmp_path / "go.py").write_text(GO)
        rc, out = run(tmp_path, "go.py", m.port, BR)
        assert rc == 0 and out.startswith("KQ True 0.0"), out
        rc, out = run(BR, "pc_tool.py", m.port, "cpu")
        assert rc == 0 and "cần firmware >= v0.33" in out, out
    finally:
        m.close()
