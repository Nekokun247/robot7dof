"""v0.32: phần mềm PC thật nói chuyện với STM32 ảo chạy NGUYÊN mã firmware (firmware/tests/sim_mcu.c) qua đường truyền bị hỏng ở mức byte.
Cần gcc (Linux); không có thì bỏ qua. Không có servo thật, UART thật, driver thật ở đây."""
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "robot7dof_bridge" / "robot7dof_bridge"), str(ROOT / "robot7dof_bridge")]
import traj_runner                                                    # noqa: E402
from pc_tool import MR_J7                                             # noqa: E402,F401
from robot_bridge import RobotBridge                                  # noqa: E402

FW = ROOT / "firmware"
pytestmark = pytest.mark.skipif(os.name != "posix" or not shutil.which("gcc") or not (FW / "tests" / "sim_mcu.c").exists(),
                                reason="cần gcc trên Linux và thư mục firmware")


@pytest.fixture(scope="session")
def exe(tmp_path_factory):
    out = tmp_path_factory.mktemp("mcu") / "sim_mcu"
    src = ["pc_frame", "motion", "monitor", "robot", "traj", "home_seq"]
    subprocess.run(["gcc", "-std=gnu11", "-O2", "-w", "-DSTART_BTN_Pin=8", "-DSTART_BTN_GPIO_Port=GPIOA", "-I", "tests/stubs", "-I", "App/Inc",
                    "-I", "tests", "tests/sim_mcu.c", *[f"App/Src/{s}.c" for s in src], "-pthread", "-lm", "-o", str(out)], cwd=FW, check=True)
    return out


class Mcu:
    def __init__(self, exe, seed):
        self.p = subprocess.Popen([str(exe), str(seed)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.port = self.p.stdout.readline().split()[1]

    def __call__(self, c):
        self.p.stdin.write(c + "\n")
        self.p.stdin.flush()

    def stat(self):
        self("stat")
        return json.loads(self.p.stdout.readline())

    def close(self):
        self.p.stdin.close()
        self.p.wait(5)


@pytest.fixture
def rig(exe, monkeypatch):
    for k, v in dict(DRIVER_LEAD_PCT=100, DRIVER_SMOOTH=4, DRIVER_ACC_FACTOR=1.0, DRIVER_ACC_MIN_FACTOR=0.5).items():
        monkeypatch.setattr(traj_runner, k, v)               # như bridge.yaml
    m = Mcu(exe, 5)
    b = RobotBridge(m.port, 460800)
    b.save_logs, b.on_log = False, lambda *a: None
    b.wait_state(5.0)
    assert b.ready_problem(wait_s=5.0) is None
    yield m, b
    m("loss 0 0")
    b.close()
    m.close()


def go(b, dq, T=0.8, **kw):
    q = np.array(b.state().position_deg)
    g = q + np.asarray(dq, float)
    return b.execute([0, T / 2, T], [q, (q + g) / 2, g], [[0] * 7, list((g - q) / T * 1.5), [0] * 7], **kw)


STEP = np.array([6, 4, 4, -4, 4, 4, 6.0])


def online(b, sec, amp=3.0, until_err=False):
    """Điểm đặt 100 Hz, giữ ~8 điểm chờ như online_exec. Trả về (số điểm, các lỗi)."""
    q = np.array(b.state().position_deg)
    t0, i, err = time.perf_counter(), 0, []
    while time.perf_counter() - t0 < sec:
        st = b.servo_status()
        if (st.get("lead", 0) + st.get("queued", 0) if st.get("alive") else 0) < 8:
            i += 1
            ok, why = b.servo_push(q + amp * np.sin(i * 0.012) * np.array([1, .8, .5, 1, 1, 1, 0]), 10, 2, .25, 100., 3.0, 120.)
            if not ok:
                err.append(why)
                if until_err:
                    break
        time.sleep(0.002)
    return i, err


@pytest.mark.parametrize("loss", [0.01, 0.04])
def test_lossy_pick_cycle_never_fails_never_repeats(rig, loss):
    m, b = rig
    m(f"loss {loss} {loss}")
    n = 8
    for k in range(n):
        ok, msg = go(b, STEP if k % 2 == 0 else -STEP, timeout=15)
        assert ok, msg
        assert b.gripper(2300 if k % 2 == 0 else 1500, 100)[0] == "OK"
    m("loss 0 0")
    time.sleep(0.2)
    s = m.stat()
    assert b.link.stats["resent"] > 0 and s["crc"] > 0, "đường truyền giả chưa làm hỏng khung nào"
    assert s["grip_moves"] == n, "một lệnh gripper bị mất hoặc chạy hai lần"
    assert max(abs(x) for x in s["q"]) < 0.05


def test_lost_reply_is_replayed_not_executed_again(rig):
    m, b = rig
    m("cuttx 60")                                            # lệnh tới, câu trả lời mất
    time.sleep(0.005)
    assert b.link.servo_move(1, 1500, 100)[0] == "OK"
    s = m.stat()
    assert (s["grip_moves"], s["replayed"] >= 1) == (1, True)
    st, d = b.link.link_diag(7)
    assert st == "OK" and d["replayed"] == s["replayed"] and tuple(int(x) for x in d["fw"].split(".")) >= (0, 32, 0)


def test_online_survives_lost_frames_and_short_cut(rig):
    m, b = rig
    m("loss 0.02 0.02")
    n, err = online(b, 4.0)
    assert not err and n > 300, (n, err)                     # 100 điểm/s, trừ vài lần chờ gửi lại
    m("loss 0 0")
    m("cut 200")                                             # trước v0.32: MẤT MỘT GÓI là phiên bị huỷ
    n, err = online(b, 2.0)
    assert not err and m.stat()["halts"] == 0, err


def test_online_long_cut_stops_robot_with_reason(rig):
    m, b = rig
    online(b, 0.6)
    m("cut 900")
    q = np.array(b.state().position_deg)
    for _ in range(3):                                       # luôn có gói đang trên đường lúc đứt; không có thì phiên tự đóng êm vì hết điểm
        b.servo_push(q)
    _, err = online(b, 8.0, until_err=True)
    assert len(err) == 1 and "không nhận được gì từ máy tính" in err[0], err
    assert m.stat()["halts"] == 1
    time.sleep(0.5)
    assert online(b, 0.6)[1] == []                           # phiên mới mở được ngay


def test_preloaded_trajectory_ignores_800ms_cut(rig):
    m, b = rig
    b.execute([0, 1, 2], [np.zeros(7), STEP / 2, STEP], [[0] * 7, list(STEP / 2 * 1.5), [0] * 7], wait=False)
    time.sleep(0.6)
    m("cut 800")
    ok, msg = b.wait(8.0)
    assert ok and m.stat()["underruns"] == 0, msg


def test_transient_rejections_wait_permanent_ones_do_not(rig):
    m, b = rig
    m("j7 900")
    time.sleep(0.1)
    t = time.time()
    assert b.ready_problem() is None and 0.4 < time.time() - t < 1.5
    m("j7 700")                                              # MCU từ chối TRAJ_BEGIN lúc J7 im: bộ gửi quỹ đạo tự thử lại
    time.sleep(0.05)
    ok, msg = go(b, STEP)
    assert ok and b._runner.start_retries > 0, msg
    m("can 1100")                                            # bus CAN đứt chốc lát lúc rảnh
    time.sleep(0.9)
    ok, msg = go(b, -STEP)
    assert ok, msg
    m("j7 4000")
    time.sleep(0.4)
    t = time.time()
    assert "J7" in b.ready_problem() and time.time() - t < 2.0
    ok, msg = go(b, STEP)
    assert not ok and "ERR_OFFLINE" in msg
    time.sleep(1.8)
    assert b.link.set_zero(1)[0] == "OK"                     # mất homing J1: phải báo ngay, không chờ
    time.sleep(0.2)
    t = time.time()
    assert "HOMING" in b.ready_problem() and time.time() - t < 0.5
    ok, msg = go(b, [0] * 7)
    assert not ok and "NOT_HOMED" in msg and b._runner.start_retries == 0


def test_stop_on_bad_link(rig):
    m, b = rig
    b.execute([0, 2, 4], [np.zeros(7), STEP * 2, STEP * 4], [[0] * 7, list(STEP * 1.5), [0] * 7], wait=False)
    time.sleep(1.5)
    m("loss 0.2 0.2")
    assert b.cancel()
    b.wait(3.0)
    m("loss 0 0")
    time.sleep(0.5)
    a = m.stat()
    time.sleep(0.4)
    c = m.stat()
    assert a["q"] == c["q"] and 1.0 < c["q"][0] < 20.0       # đứng yên giữa đường
    assert a["stop_max_us"] < 10000


def test_soft_stop_then_new_motion_at_once(rig):
    """v0.34: STOP hãm êm. Bridge gửi STOP 2-3 lần cho một lần dừng; quỹ đạo gửi NGAY sau đó phải tự chờ robot hãm xong rồi chạy đúng."""
    from pc_tool import MR_STOPPING
    m, b = rig
    b.execute([0, 2, 4], [np.zeros(7), STEP * 2, STEP * 4], [[0] * 7, list(STEP * 1.5), [0] * 7], wait=False)
    time.sleep(1.5)
    n0 = m.stat()["stop_n"] if "stop_n" in m.stat() else None
    assert b.cancel()
    st, mo = b.link.motion_status()
    assert st == "OK" and mo["block"] == MR_STOPPING, mo
    b.wait(3.0)
    r = go(b, np.zeros(7), T=0.6)                             # trong lúc còn đang hãm
    assert r[0], r
    time.sleep(0.3)
    assert b.link.motion_status()[1]["block"] == 0
    r = go(b, STEP)
    assert r[0], r
    assert n0 is None or m.stat()["stop_n"] - n0 <= 1


def _until(f, s=3.0):
    t = time.time()
    while not f() and time.time() - t < s:
        time.sleep(0.02)
    return f()


@pytest.mark.parametrize("kind", ["preloaded", "online"])
def test_estop_button_ends_the_program_and_never_restarts_it(rig, kind):
    """v0.35: nhả nút giữa đường. Bridge phải giữ như /robot/stop: nhấn nút lại KHÔNG được làm chương trình cũ chạy tiếp."""
    from pick_safety import STOP_TAG
    m, b = rig
    if kind == "preloaded":
        b.execute([0, 2, 4], [np.zeros(7), STEP * 2, STEP * 4], [[0] * 7, list(STEP * 1.5), [0] * 7], wait=False)
        time.sleep(1.5)
        m("btn 0")
        r = b.wait(3.0)
        assert r is not None and not r[0], r
    else:
        assert not online(b, 1.0)[1]
        m("btn 0")
        assert _until(lambda: not b.online_active())
    assert _until(lambda: b.hold)
    assert b.hold.startswith(STOP_TAG) and "E-STOP" in b.hold
    time.sleep(0.8)
    q = m.stat()["q"]
    t = time.time()
    assert b.ready_problem(wait_s=3.0) == b.hold and time.time() - t < 0.5              # báo ngay, không chờ thử lại
    b.resume()                                                                          # bỏ giữ khi nút còn nhả: MCU vẫn khoá
    t = time.time()
    assert "nút E-STOP" in b.ready_problem(wait_s=3.0) and time.time() - t < 1.0
    assert not go(b, STEP)[0] and b.link.home_seq("start")[0] == "ERR_ESTOP" and m.stat()["q"] == q
    b.hold = "giữ"
    m("btn 1")
    time.sleep(1.6)
    assert b.hold == "giữ" and m.stat()["q"] == q                                       # nhấn nút: không ai tự chạy, cờ giữ còn nguyên
    b.resume()
    assert b.ready_problem(wait_s=1.0) is None
    r = go(b, STEP * 0.5)                                                               # vẫn còn homing, chạy tiếp được
    assert r[0], r


def test_bridge_started_with_button_released_is_not_held(rig):
    m, b = rig
    m("btn 0")
    time.sleep(0.3)
    b._estop, b.hold = None, ""                                                         # như bridge vừa mở
    time.sleep(0.2)
    assert b.hold == "" and "nút E-STOP" in b.ready_problem(wait_s=0.2)
    m("btn 1")
    assert _until(lambda: b.ready_problem(wait_s=0.0) is None)


def test_point_packet_is_all_or_nothing(rig):
    _, b = rig
    L = b.link
    assert L.stream_setup([50] * 6, [100] * 6)[0] == "OK"
    assert L.traj_begin(20, 8)[0] == "OK"
    q = np.array(b.state().position_deg)
    far = q.copy()
    far[2] += 40.0
    st, sh = L.traj_points(0, [(q, 0), (q, 0), (far, 0)])
    assert st == "ERR_LIMIT" and (sh["next_index"], sh["fill"]) == (0, 0)
    st, sh = L.traj_points(0, [(q, 0), (q, 0), (q, 0)])
    assert st == "OK" and sh["next_index"] == 3
    L.stop()


def test_computer_pause_is_reported_and_harmless(rig):
    """v0.32.1: mục 4 của TEST_v0.32 không cho biết máy tính có khựng thật hay không. Giờ kết quả quỹ đạo tự ghi ra."""
    m, b = rig
    real, once = b.link.traj_status, []

    def slow(*a, **k):
        if not once and b.state().raw["traj"]["played"] > 30:
            once.append(1)
            time.sleep(0.6)
        return real(*a, **k)
    b.link.traj_status = slow
    b.execute([0, 1.5, 3], [np.zeros(7), STEP / 2, STEP], [[0] * 7, list(STEP / 3 * 1.5), [0] * 7], wait=False)
    ok, msg = b.wait(8.0)
    assert ok and once and m.stat()["underruns"] == 0, msg
    assert "MÁY TÍNH KHỰNG 1 lần" in msg and 300 < int(msg.split("còn ")[1].split(" ms")[0]) < 700, msg
    ok, msg = go(b, -STEP)
    assert ok and "KHỰNG" not in msg, msg


def test_underruns_are_counted_per_trajectory(rig):
    """24/12, robot: sau vài phiên trực tuyến, MỌI quỹ đạo nạp trước đều ghi "hụt điểm 7 lần" (số cộng dồn từ lúc MCU khởi động)."""
    m, b = rig
    for _ in range(2):
        online(b, 0.5)                                       # mỗi phiên trực tuyến kết thúc bằng một lần hết điểm
        time.sleep(0.8)
    assert m.stat()["underruns"] >= 2
    ok, msg = go(b, STEP)
    assert ok and "hụt" not in msg, msg
    b.execute([0, 2, 4], [STEP, STEP / 2, STEP * 0], [[0] * 7, list(-STEP / 4 * 1.5), [0] * 7], wait=False)
    time.sleep(1.0)
    m("cut 1900")                                            # dài hơn bộ đệm ~1.1 s: hụt thật thì phải báo, và đúng 1 lần
    ok, msg = b.wait(12.0)
    assert ok and "hụt điểm 1 lần" in msg, msg
