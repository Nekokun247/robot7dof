"""Offline checks of the real legacy RobotLink. No UART or robot is opened."""
import importlib
import queue
import struct
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
# No pyserial installation is needed for this fake serial endpoint.
if "serial" not in sys.modules:
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.modules["serial"] = types.SimpleNamespace(Serial=None)
pc = importlib.import_module("pc_tool")


class FakeSerial:
    def __init__(self, response, command=0x81):
        self.response = response
        self.command = command
        self.sent = []
        self.closed = False
        self.rx = queue.Queue()

    def write(self, frame):
        self.sent.append(frame)
        self.rx.put(pc.build_frame(self.command, frame[4], self.response))
        return len(frame)

    def read(self, size):
        try:
            return self.rx.get(timeout=0.01)
        except queue.Empty:
            return b""

    def close(self):
        self.closed = True


def legacy_ping():
    return struct.pack("<BB6H", 0, 23, 1, 2, 0, 4, 5, 6)


class ProtocolGuardTests(unittest.TestCase):
    def check_rejected(self, response, command=0x81):
        fake = FakeSerial(response, command)
        with patch.object(pc.serial, "Serial", return_value=fake):
            with self.assertRaises(pc.ProtocolMismatchError):
                pc.RobotLink("FAKE", 460800)
        self.assertTrue(fake.closed)
        self.assertEqual(fake.sent, [pc.build_frame(0x01, 1)])

    def test_co01_only_ping_and_close(self):
        self.check_rejected(b"\x00CO01")

    def test_malformed_and_rejected_ping(self):
        for response in (b"", b"\x00", b"\x00"+bytes(13), b"\x00"+bytes(15), b"\x01"):
            with self.subTest(response=response):
                self.check_rejected(response)

    def test_wrong_reply_command(self):
        self.check_rejected(b"\x00"+legacy_ping(), 0x82)

    def test_actual_legacy_ping_still_works(self):
        fake = FakeSerial(b"\x00"+legacy_ping())
        with patch.object(pc.serial, "Serial", return_value=fake):
            link = pc.RobotLink("FAKE", 921600)
        try:
            st, d = link.ping()
            self.assertEqual(st, "OK")
            self.assertEqual(d, {"fw": "0.23", "drivers": [1, 2, None, 4, 5, 6]})
            self.assertEqual([fr[3] for fr in fake.sent], [1, 1])
        finally:
            link.close()

    def test_legacy_and_co01_telemetry_lengths(self):
        old = struct.pack("<IBBBB", 123, 255, 0x40, 0x3f, 0x3f)
        old += b"".join(struct.pack("<iBBBB", j*100-300, 0, 0, 0, 0) for j in range(6))
        old += struct.pack("<iHH", 1350, 1485, 1800)
        self.assertEqual(len(old), 64)
        for p in (old, old+bytes(16), old+bytes(20)):
            d = pc.parse_telemetry(p)
            self.assertEqual([j["deg"] for j in d["joints"]], [-3,-2,-1,0,1,2])
            self.assertEqual(d["j7"], 13.5)
            self.assertEqual(d["pwm"], (1485,1800))
        for n in (0,63,65,79,81,83,85,95,191,207):
            with self.subTest(n=n):
                with self.assertRaises(pc.ProtocolMismatchError):
                    pc.parse_telemetry(bytes(n))


if __name__ == "__main__":
    unittest.main(verbosity=2)
