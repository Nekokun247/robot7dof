"""results_table, pick_loop --note và a_dừng của stop_test (không cần ROS)."""
import csv
import math

import numpy as np
import pytest

from robot7dof_bridge import pick_loop as pl
from robot7dof_bridge import results_table as rt
from robot7dof_bridge import stop_test as stt

RUN = """[7] mang vật
  cảnh đã yên sau 5.2 s -> lập lại đường
XONG chu trình 'cube'. tool (world): x= 1
thời gian toàn bộ: {t} s (đã gắp 1 vật; đi thẳng: cbf, đi xa: cbf+plan, null-space: on)
các đoạn đi thẳng: J7 cách giới hạn ≥ 23°, thân tay cách vật cản ≥ 90 mm (link2–low_box)
cả quá trình (gồm OMPL): J7 cách giới hạn ≥ 23°, thân tay cách vật cản ≥ {d} mm (link2–low_box), hai khâu gần nhau nhất 30 mm
vật cản mới chắn đường lúc đi xa (cbf+plan): dừng sau 20 ms, cách vật cản 14 mm khi dừng
  [trực tuyến đi xa (cbf+plan)] 3.10 s, d_động_min 21.4 mm, d_tĩnh_min None mm, chờ 0.0 s, từ lúc phát hiện tới lệnh né đầu tiên 187 ms, SSM
vật cản mới chắn đường lúc đi xa (cbf+plan): dừng sau 7 ms, cách vật cản > 60 mm khi dừng
"""


def test_table_from_a_loop_folder(tmp_path, capsys):
    d = tmp_path / "ban_tinh"
    d.mkdir()
    for k, (t, mm) in enumerate(((40.0, 21), (44.0, 9)), 1):
        (d / f"run_{k:03d}.txt").write_text(RUN.format(t=t, d=mm), encoding="utf-8")
    (d / "run_003.txt").write_text("\nDỪNG: về home: GOAL_IN_COLLISION\n", encoding="utf-8")
    (d / "run_004.txt").write_text("[1] mở\n", encoding="utf-8")                     # bị STOP: không có trong summary.csv
    (d / "summary.csv").write_text("run,start,seconds,ok,reason,touch,gap_mm\n1,a,40,1,,0,18.5\n2,a,44,1,,1,\n3,a,9,0,x,0,30\n", encoding="utf-8")
    assert rt.main([str(d), "--csv", str(tmp_path / "b.csv")]) == 0
    row = dict(zip(*list(csv.reader(open(tmp_path / "b.csv", encoding="utf-8-sig")))))
    assert [row[h] for h in rt.HEAD] == ["ban_tinh", "3", "2/3", "21–94 %", "1/3", "18.5", "9", "4", "20", "14", "5", "42.0 ± 2.8", "2", "187", "21"]


def test_no_notes_is_said_plainly(tmp_path):
    (tmp_path / "run_001.txt").write_text(RUN.format(t=40, d=5), encoding="utf-8")
    assert rt.folder_row(tmp_path)[4] == "chưa ghi" and rt.folder_row(tmp_path.parent) is None


def test_wilson():
    assert rt.wilson(10, 10)[0] == pytest.approx(0.722, abs=0.002) and rt.wilson(0, 0) == (0.0, 1.0)


def test_note_asks_again_until_valid():
    ans = iter(["", "x", "C", "abc", "12,5"])
    assert pl.ask_note(lambda _p: next(ans)) == dict(touch=1, gap_mm=12.5)
    ans = iter(["k", ""])
    assert pl.ask_note(lambda _p: next(ans)) == dict(touch=0, gap_mm="")


def test_stop_deceleration_of_the_tool():
    """J1 quay 40 °/s rồi hãm đều 200 °/s²: a = r·200 °/s² với r là tầm với ngang."""
    from robot7dof_bridge import kin
    ts = np.arange(0.0, 3.0, 0.005)
    w = np.where(ts < 1.0, 40.0, np.clip(40.0 - 200.0 * (ts - 1.0), 0.0, None))
    qs = np.tile(np.zeros(7), (len(ts), 1))
    qs[:, 0] = np.radians(np.concatenate([[0.0], np.cumsum(w[:-1] * 0.005)]))
    m = stt.analyse(ts, qs, 1.0, 0)
    r = float(np.linalg.norm(kin.fk(qs[0])[:2, 3]))
    assert r > 0.1 and m["a_tool"] == pytest.approx(r * math.radians(200), rel=0.06)
    assert m["v_tool"] == pytest.approx(r * math.radians(40), rel=0.02)
