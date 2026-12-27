"""Chạy servo_stress.py với MCU giả (không cần robot): phải tìm đúng pha làm servo chết."""
import importlib.util
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot7dof_bridge"))
import pc_tool as pc  # noqa: E402

spec = importlib.util.spec_from_file_location("servo_stress", Path(__file__).with_name("servo_stress.py"))
ss = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ss)


class Fake:
    def __init__(self, die_when_both=False):
        self.die, self.dead, self.moves, self.on_event = die_when_both, False, [], None

    def link_diag(self, page, clear=False):
        s = dict(reads_ok=9, reads_miss=0, lost_ms_max=0, reply_max_us=3000, reply_mean_us=2000,
                 miss_run=99 if self.dead else 0, lost_n=int(self.dead), resend=0, moving_miss=0)
        return "OK", dict(frames=9, echo_bad=0, reinit=0, late=0, rx_level=1, echo_on=0, servos=[s, dict(s)])

    def forward(self, m): pass
    def close(self): pass
    def state(self): return "OK", dict(pwm=(1485, 1800))

    def servo_raw(self, t):
        if not self.dead:
            self.on_event(pc.EVT_SERVO_RESP, f"{t[1:4]}T1927-08.1".encode())
        return "OK", b""

    def servo_move(self, i, p, t):
        self.moves.append((i, p))
        if self.die and len(self.moves) > 1 and self.moves[-2][0] == 1 and i == 0:
            self.dead = True                       # hai servo khởi động cùng lúc
        return "OK", b""


class T(unittest.TestCase):
    def go(self, fake, *extra):
        with patch.object(ss.pc, "RobotLink", return_value=fake), patch.object(ss.time, "sleep"), \
                patch.object(sys, "argv", ["x", "P", "--cycles", "4", *extra]):
            return ss.main()

    def test_ok(self):
        f = Fake()
        self.assertEqual(self.go(f), 0)
        j7 = [p for i, p in f.moves if i == 0]
        self.assertTrue(all(abs(p - 1485) <= 111 for p in j7))       # không vượt ±15°
        self.assertEqual(j7[-1], 1485)                               # trả J7 về chỗ cũ

    def test_finds_phase(self):
        f = Fake(die_when_both=True)
        with patch("builtins.print") as pr:
            self.assertEqual(self.go(f, "--phases", "j7,both"), 1)
        self.assertIn("pha 'both', chu kỳ 1", " ".join(str(c.args[0]) for c in pr.call_args_list if c.args))


if __name__ == "__main__":
    unittest.main()
