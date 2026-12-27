"""pick_loop với pick_place giả (không cần ROS / robot)."""
import csv
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot7dof_bridge import pick_loop as pl  # noqa: E402

FAKE = """
import sys, pathlib
p = pathlib.Path(sys.argv[1]); n = int(p.read_text()) + 1 if p.exists() else 1; p.write_text(str(n))
print("args", sys.argv[3:]); print("chạy", n)
if str(n) in sys.argv[2].split(","): print("\\nDỪNG: gripper 18.9 mm: CONTROL_FAILED"); print("  lưu ý: cube"); sys.exit(1)
"""


def go(tmp, fail, *args):
    log = tmp / "log"
    rc = pl.main([*args, "--pause", "0", "--log-dir", str(log), "--scene", "D01", "--vision-gate", "off"],
                 [sys.executable, "-c", FAKE, str(tmp / "n"), fail])
    return rc, list(csv.DictReader(open(log / "summary.csv", encoding="utf-8"))), log


def test_all_ok(tmp_path, capfd):
    rc, rows, log = go(tmp_path, "", "-n", "5")
    assert rc == 0 and len(rows) == 5 and all(r["ok"] == "1" for r in rows)
    assert "['--scene', 'D01', '--vision-gate', 'off']" in (log / "run_005.txt").read_text(encoding="utf-8")
    assert "đạt 5/5" in capfd.readouterr().out


def test_stop_at_first_failure(tmp_path):
    rc, rows, _ = go(tmp_path, "3", "-n", "10")
    assert rc == 1 and len(rows) == 3 and rows[2]["reason"] == "DỪNG: gripper 18.9 mm: CONTROL_FAILED"


def test_max_fail(tmp_path):
    rc, rows, _ = go(tmp_path, "2,4", "-n", "6", "--max-fail", "3")
    assert rc == 1 and len(rows) == 6 and [r["ok"] for r in rows] == list("101011")


def test_bad_args(tmp_path):
    assert pl.main(["-n", "0"]) == 2


def test_ctrl_c(tmp_path):
    child = "import time,sys\nprint('BAT DAU',flush=True)\ntry: time.sleep(20)\nexcept KeyboardInterrupt: print('da huy'); sys.exit(1)"
    code = (f"import sys; sys.path.insert(0, {str(ROOT)!r}); from robot7dof_bridge import pick_loop as p;"
            f"sys.exit(p.main(['-n','3','--log-dir',{str(tmp_path)!r}], [sys.executable,'-c',{child!r}]))")
    p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, start_new_session=True)
    while b"BAT DAU" not in p.stdout.readline():
        pass
    time.sleep(0.3)
    os.killpg(p.pid, signal.SIGINT)
    out = p.communicate(timeout=10)[0].decode()
    assert p.returncode == 130 and "da huy" in (tmp_path / "run_001.txt").read_text() and "đạt 0/0" in out
