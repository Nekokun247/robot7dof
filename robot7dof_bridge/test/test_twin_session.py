"""Phiên ghi của bản sao số: tự ghi theo chu trình, số liệu lệnh – đo, phát lại và tua."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot7dof_bridge import twin_recorder as tr, twin_session as ts  # noqa: E402

S = 1_000_000_000


class Bag:
    def __init__(self, folder):
        self.folder, self.m, self.closed = folder, [], False

    def write(self, topic, data, t):
        assert not self.closed
        self.m.append((t, topic, data))

    def close(self):
        self.closed = True


@pytest.fixture
def rec(tmp_path):
    t, bags = [100 * S], []

    def open_bag(f):
        bags.append(Bag(f))
        return bags[-1]
    r = tr.Recorder(tmp_path, open_bag=open_bag, wall=lambda: t[0], analyze=False)

    def run(state, sec, **kw):
        for _ in range(round(sec * 10)):
            t[0] += S // 10
            if state:
                r.on_task(dict(state=state, obj="cube", elapsed=9.5, est0=9.9, **kw), t[0])
            r.feed(ts.JOINTS, b"x", t[0])
            r.tick()
    return r, run, bags, tmp_path


def test_each_cycle_becomes_a_session_with_lead_in(rec):
    r, run, bags, root = rec
    run("IDLE", 5)
    assert not r.active and not bags
    run("RUN", 10)
    assert r.active and r.info["auto"]
    run("DONE", 2)
    assert not r.active and bags[0].closed
    d = ts.load_sessions(root)[0]
    assert d["label"] == "Gắp thả · cube" and d["result"] == "ok" and d["act"] == 9.5 and d["est"] == 9.9
    assert 12.8 < d["dur"] < 13.4 and len(bags[0].m) == pytest.approx(131, abs=3)          # 2 s trước + 10 s chạy + ~1.1 s sau
    run("RUN", 3)
    run("FAIL", 2, code="NO_IK")
    d = ts.load_sessions(root)[0]
    assert len(bags) == 2 and d["result"] == "fail" and d["code"] == "NO_IK"


def test_cycle_that_vanishes_is_closed_as_cut(rec):
    r, run, bags, root = rec
    run("RUN", 3)
    run(None, 6)
    assert not r.active and ts.load_sessions(root)[0]["result"] == "cut"


def test_manual_session_and_refusals(rec):
    r, run, bags, root = rec
    with pytest.raises(tr.Refused) as e:
        r.stop()
    assert e.value.code == "REC_IDLE"
    r.start()
    with pytest.raises(tr.Refused) as e:
        r.start()
    assert e.value.code == "REC_ACTIVE"
    run("RUN", 3)
    run("DONE", 3)
    assert r.active and len(bags) == 1                           # ghi tay không bị chu trình cắt ngang
    r.stop(by_user=True)
    assert ts.load_sessions(root)[0]["result"] == "manual"


def test_user_stop_mid_cycle_does_not_restart(rec):
    r, run, bags, root = rec
    run("RUN", 3)
    r.stop(by_user=True)
    run("RUN", 3)
    assert not r.active and len(bags) == 1
    run("DONE", 1)
    run("RUN", 1)
    assert r.active and len(bags) == 2


def test_disk_problem_stops_auto_recording(tmp_path):
    def bad(_):
        raise RuntimeError("không ghi được")
    r = tr.Recorder(tmp_path, open_bag=bad, wall=lambda: 100 * S)
    r.on_task(dict(state="RUN"), 100 * S)
    with pytest.raises(tr.Refused) as e:
        r.tick()
    assert e.value.code == "REC_DISK" and not r.active
    r.tick()                                                     # không thử lại liên tục


def test_write_error_mid_session_keeps_node_alive_and_session(rec):
    r, run, bags, root = rec
    run("RUN", 3)

    def full(*_):
        raise RuntimeError("No space left on device")
    bags[0].write = full
    run("RUN", 3)                                                # không ném lỗi ra callback của node
    assert not r.active and bags[0].closed and r.failed and not r.auto_on
    assert len(ts.load_sessions(root)) == 1 and len(bags) == 1   # không mở phiên mới liên tục


def test_disk_filling_up_stops_session(rec, monkeypatch):
    r, run, bags, root = rec
    run("RUN", 3)
    monkeypatch.setattr(tr.shutil, "disk_usage", lambda _p: type("U", (), {"free": 10})())
    run("RUN", 6)
    assert not r.active and bags[0].closed and r.failed


def test_forgotten_manual_session_ends(rec):
    r, run, bags, root = rec
    r.start()
    r.t0 -= int((tr.MANUAL_MAX_S - 1) * S)
    run(None, 0.5)
    assert r.active
    run(None, 1)
    assert not r.active and not r.failed and ts.load_sessions(root)[0]["result"] == "manual"


def test_broken_info_is_skipped(tmp_path):
    for n, t in (("a", "{"), ("b", "{}"), ("c", '{"dur": 1, "start": "2026-12-25T17:00:00"}')):
        (tmp_path / n).mkdir()
        (tmp_path / n / "info.json").write_text(t)
    assert [d["name"] for d in ts.load_sessions(tmp_path)] == ["c"] and ts.label_time("2026-12-25T17:00:00") == "25/12 17:00"


# ---------------------------------------------------------------- phần cần kiểu tin ROS thật
def msgs_moving(lag=0.04, sec=6.0):
    pytest.importorskip("rosidl_runtime_py")
    from builtin_interfaces.msg import Time
    from rclpy.serialization import serialize_message as ser
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    def js(t, a):
        m = JointState(name=ts.ARM, position=[a, 0.3, 0.0, -0.5, 0.0, 0.2, 0.0])
        m.header.stamp = Time(sec=int(t), nanosec=int((t % 1) * 1e9))
        return ser(m)

    def path(t):
        return 0.4 * math.sin(1.2 * t)
    out = []
    for k in range(int(sec * 50)):
        t = k / 50
        out.append((int((1000 + t) * S), ts.DESIRED, js(1000 + t, path(t))))
        out.append((int((1000 + t + 0.004) * S), ts.JOINTS, js(1000 + t + 0.004, path(t + 0.004 - lag))))
    out.append((int(1002 * S), ts.CLEAR, ser(String(data=json.dumps(dict(near=True, d_mm=31.5, body="link4", other="wall"))))))
    return sorted(out, key=lambda m: m[0])


def test_stats_split_lag_from_path_error():
    s = ts.Samples(msgs_moving(lag=0.04))
    r = ts.stats_of(s)
    want = math.degrees(0.4 * 1.2 * 0.04)                        # tốc độ lớn nhất × độ trễ
    assert r["err_joint"] == 1 and abs(r["err_max"] - want) < 0.05 and abs(r["lag_ms"] - 40) <= 4
    assert r["path_max"] < 0.2 * r["tcp_max"] and r["d_min"] == 31.5 and r["d_pair"] == "link4 – wall"


def test_stats_without_commands_say_unknown():
    s = ts.Samples([m for m in msgs_moving() if m[1] == ts.JOINTS])
    r = ts.stats_of(s)
    assert r["err_max"] == -1.0 and r["lag_ms"] == -1.0 and r["d_min"] == -1.0
    assert ts.stats_of(ts.Samples([]))["tcp_max"] == -1.0


def test_bag_roundtrip_and_report(tmp_path, capsys):
    pytest.importorskip("rosbag2_py")
    from robot7dof_bridge import twin_report
    (tmp_path / "p1").mkdir()
    w = ts.BagWriter(tmp_path / "p1" / "bag")
    m = msgs_moving()
    for t, topic, data in m:
        w.write(topic, data, t)
    w.close()
    assert ts.read_bag(tmp_path / "p1" / "bag") == m
    ts.save_info(tmp_path / "p1", dict(start="2026-12-25T17:00:00", dur=6.0, sim=True, label="thử", result="ok"))
    assert twin_report.main(["--dir", str(tmp_path)]) == 0 and "err_max" in json.loads((tmp_path / "p1" / "info.json").read_text())
    assert twin_report.main(["last", "--dir", str(tmp_path)]) == 0
    head = (tmp_path / "p1" / "track.csv").read_text(encoding="utf-8-sig").splitlines()
    assert head[0].startswith("t_s,lenh_J1") and len(head) == 300 and "sau bù trễ" in capsys.readouterr().out
    assert twin_report.main(["last", "--dir", str(tmp_path), "--sim", "off"]) == 1


_SCENES = {}


def _make_scene(ids, diff):
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from rclpy.serialization import serialize_message
    m = PlanningScene(is_diff=diff)
    m.world.collision_objects = [CollisionObject(id=i) for i in ids]
    return serialize_message(m)


def scene(names, diff):
    """Cùng nội dung thì trả đúng một chuỗi byte: các byte đệm của CDR là rác trong bộ nhớ, mã hoá hai lần cho hai chuỗi khác nhau."""
    return _SCENES.setdefault((tuple(names), diff), _make_scene(names, diff))


def test_player_seek_rebuilds_state(tmp_path):
    pytest.importorskip("rosidl_runtime_py")
    now, out = [0.0], []
    msgs = [(0, ts.JOINTS, b"j0"), (S // 2, ts.SCENE, scene(["wall"], False))]
    msgs += [(k * S, ts.JOINTS, f"j{k}".encode()) for k in range(1, 11)]
    msgs += [(3 * S + 1, ts.SCENE, scene(["a"], True)), (6 * S + 1, ts.SCENE, scene(["wall", "a", "b"], False)), (7 * S + 1, ts.SCENE, scene(["c"], True)),
             (4 * S, ts.TASK, b"t4"), (5 * S, ts.DESIRED, b"khong phat")]
    msgs.sort(key=lambda m: m[0])
    p = ts.Player(msgs, lambda t, d: out.append((t, d)), now=lambda: now[0])
    assert out == [(ts.SCENE, msgs[1][2]), (ts.JOINTS, b"j0")]              # cảnh đủ đầu tiên tới sau 0.5 s vẫn hiện từ đầu
    out.clear()
    p.seek(5.5)
    assert [d for t, d in out if t == ts.SCENE] == [scene(["wall"], False), scene(["a"], True)] and (ts.JOINTS, b"j5") in out and (ts.TASK, b"t4") in out
    out.clear()
    p.seek(8.0)
    assert [d for t, d in out if t == ts.SCENE] == [scene(["wall", "a", "b"], False), scene(["c"], True)]
    out.clear()
    p.set_speed(1.9)
    now[0] += 0.6
    p.tick()
    assert p.speed == 2.0 and abs(p.t - 9.2) < 1e-9 and out == [(ts.JOINTS, b"j9")]
    now[0] += 5
    p.tick()
    assert p.paused and p.t == p.dur == 10.0
    out.clear()
    now[0] += 0.3
    p.tick()
    assert (ts.JOINTS, b"j10") in out and not any(t == ts.SCENE for t, _ in out)          # đang dừng: nhắc lại trạng thái, không dựng lại cảnh
    p.pause(False)
    assert p.t == 0.0 and not p.paused
    assert not any(d == b"khong phat" for _, d in out)


def test_replay_topics_are_never_the_live_ones():
    src = (Path(tr.__file__)).read_text(encoding="utf-8")
    assert '"/replay" + t' in src and src.count("create_publisher") == 3
    assert np.all([t.startswith("/") for t in ts.SHOWN])
