"""v0.29: MOTION_STATUS (0x2D), byte trạng thái chuyển động trong telemetry, và lý do từ chối đi tới người dùng. Không mở UART.

Chạy:  python3 -m pytest robot7dof_bridge/test/test_motion_status.py
Các chuỗi hex do chính firmware/App/Src/motion.c tạo ra trong tests/test_motion_sim.c (không gõ tay)."""
import struct
import sys
import time
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
if "serial" not in sys.modules:
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.modules["serial"] = types.SimpleNamespace(Serial=None)
import pc_tool as pc  # noqa: E402
from robot_bridge import RobotBridge  # noqa: E402

BOOT = bytes.fromhex("011d00a10f000002003f0000053f030004053fa10f00000000000000000000")
LOST_J3 = bytes.fromhex("011d00cd520900023b3f3b0005040d00010504cd5209000300070460510900")


def test_parse_golden_boot():
    m = pc.parse_motion_status(BOOT)
    assert (m["fw"], m["uptime_ms"], m["state"]) == ("0.29.0", 4001, 2)
    assert (m["homed"], m["online"], m["mark_armed"], m["mark_unsup"]) == (0, 0x3F, 0, 0)
    assert (m["block"], m["block_joints"]) == (pc.MR_NOT_HOMED, 0x3F)
    assert m["reject"] == dict(n=3, act=4, reason=5, joints=0x3F, age_ms=0)
    assert m["stop"]["n"] == 0


def test_parse_golden_power_lost():
    m = pc.parse_motion_status(LOST_J3)
    assert m["homed"] == 0x3B and m["mark_armed"] == 0x3B and m["block_joints"] == 0x04
    assert (m["stop"]["n"], m["stop"]["reason"], m["stop"]["joints"]) == (3, pc.MR_POWER_LOST, 0x04)
    assert 0 < m["stop"]["age_ms"] < 1000
    assert "J3" in pc.reason_text(m["stop"]["reason"], m["stop"]["joints"])


@pytest.mark.parametrize("p", [b"", BOOT[:-1], BOOT + b"\0", b"\x02" + BOOT[1:]])
def test_wrong_layout_is_refused(p):
    with pytest.raises(pc.ProtocolMismatchError):
        pc.parse_motion_status(p)


def test_reason_text():
    assert pc.reason_text(pc.MR_NOT_HOMED, 0x3F) == "CHƯA HOMING: bật công tắc START hoặc gọi /robot/home"
    assert pc.reason_text(pc.MR_NOT_HOMED, 0x05, hint=False) == "CHƯA HOMING (J1, J3)"
    assert pc.reason_text(99) == "lý do 99"                       # firmware mới hơn PC: không hỏng
    assert len(pc.MOTION_REASON) == pc.MR_POWER_LOST + 1


def test_telemetry_byte():
    p = bytearray(84)
    p[83] = 2 | pc.MR_NOT_HOMED << 4
    t = pc.parse_telemetry(bytes(p))
    assert (t["motion_state"], t["motion_block"]) == (2, pc.MR_NOT_HOMED)
    assert "motion_state" not in pc.parse_telemetry(bytes(80))      # firmware < v0.18


class _Link:
    def __init__(self, raw=None, st="OK"):
        self.raw, self.st = raw, st

    def motion_status(self, timeout=0.5):
        if self.raw is None:
            raise TimeoutError
        return self.st, pc.parse_motion_status(self.raw) if self.st == "OK" else None


def test_why_never_raises():
    assert pc.why_rejected(_Link(None)) == "" and pc.why_stopped(_Link(None)) == ""
    assert pc.why_rejected(_Link(BOOT, "ERR_UNKNOWN")) == ""         # firmware cũ
    assert pc.why_rejected(object()) == ""
    assert "CHƯA HOMING" in pc.why_rejected(_Link(BOOT))
    assert pc.why_stopped(_Link(BOOT)) == ""                        # chưa từng tự dừng
    assert "mất nguồn" in pc.why_stopped(_Link(LOST_J3)) and "J3" in pc.why_stopped(_Link(LOST_J3))
    old = bytearray(BOOT)
    old[3:7] = struct.pack("<I", 4001 + 10_000)                    # lần từ chối đã 10 s trước: không liên quan
    assert pc.why_rejected(_Link(bytes(old))) == ""


@pytest.fixture
def br():
    b = RobotBridge(sim=True)
    b.wait_state()
    yield b
    b.close()


def _wait(cond, t=3.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def _move(b):
    q0 = b.state().position_deg
    return b.execute([0.0, 0.5, 1.0], [q0, [q0[0] + 1] + q0[1:], q0])


def test_sim_default_unchanged(br):
    """Robot ảo mặc định vẫn chạy không cần homing như trước."""
    assert br.ready_problem(require_homed=False) is None
    ok, msg = _move(br)
    assert ok, msg


def test_reason_reaches_user(br):
    br.link.require_homed = True
    assert _wait(lambda: br.state().raw.get("motion_block") == pc.MR_NOT_HOMED)
    why = br.ready_problem()
    assert "CHƯA HOMING" in why and "START" in why
    ok, msg = _move(br)
    assert not ok and "ERR_NOT_HOMED" in msg and "CHƯA HOMING" in msg
    ok, why = br.servo_push(br.state().position_deg)
    assert _wait(lambda: not br.online_active())
    assert "CHƯA HOMING" in br.servo_status()["err"]


def test_old_firmware_telemetry(br):
    """Firmware < v0.29 gửi 0 ở byte này: dựa vào cờ homing như trước."""
    br.link._motion = lambda: (0, 0)
    assert _wait(lambda: br.state().raw.get("motion_state") == 0)
    assert "CHƯA HOMING" in br.ready_problem(require_homed=True)
    assert br.ready_problem(require_homed=False) is None
    br.link.homed = True
    assert _wait(lambda: br.state().homed)
    assert br.ready_problem(require_homed=True) is None


def test_stale_telemetry(br):
    br.link._run = False
    assert _wait(lambda: "telemetry" in (br.ready_problem() or ""))
    br.link._run = True
