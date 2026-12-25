#!/usr/bin/env python3
"""
hmi_gateway - cửa vào duy nhất của lệnh vận hành từ bản sao số Unity.

robot.launch.py tự chạy node này. Chạy riêng: ros2 run robot7dof_bridge hmi_gateway

Mỗi lệnh có mã id và LUÔN được trả lời. Unity không quyết định gì về an toàn: node này kiểm điều kiện, lập đường tránh vật cản rồi mới
cho robot chạy, và nói rõ vì sao nếu không chạy.

Topic (std_msgs/String chứa JSON):
  /hmi/request  <- {"id": "u12", "cmd": "FK", "q": [7 góc, độ], "xyz": [mm], "rpy": [độ], "ref": "..."}
       MODE_AUTO | MODE_MANUAL       quyền điều khiển; FK, IK, GRIP_* chỉ nhận ở Thủ công, START chỉ nhận ở Tự động
       FK (q) | IK (xyz, rpy của tool_link trong world) | HOME (về góc 0)      đường do OMPL + CBF-QP lập, có giám sát vật cản
       GRIP_OPEN | GRIP_CLOSE
       START (preset, runs)          chạy chương trình gắp thả: preset = tên một mục trong cycle_presets (bỏ trống = mục đầu), runs = số lượt
       PAUSE | CONTINUE              tạm dừng ở hết đoạn chuyển động đang chạy | chạy tiếp
       ABORT                         kết thúc chu trình đang chạy: robot dừng tại chỗ, không bị khoá như sau E-STOP
       RESET                         bỏ trạng thái giữ sau lệnh dừng; robot không chuyển động
       PICK_OK | PICK_SKIP (ref)     trả lời yêu cầu xác nhận gắp (pick_place --hmi-confirm)
  /hmi/reply    -> {"id", "cmd", "state": "ACCEPTED" | "DONE" | "REJECTED" | "FAILED", "code", "why", "detail", "quiet"}
       REJECTED: chưa làm gì. FAILED: đã bắt đầu nhưng không xong. code: hmi_reason.py. quiet: lỗi đã được /task/state báo rồi
  /hmi/status   -> 5 Hz: {"mode", "job", "job_id", "cycle", "paused", "last_id", "last_cmd", "last_state", ...}
       vừa là nhịp sống, vừa để Unity lấy lại kết quả nếu câu trả lời bị mất lúc rớt mạng
       "presets": tên các chế độ chạy trong hmi.yaml, để Unity cho chọn
  /hmi/preview, /hmi/preview_reply: xem trước tư thế đích, robot không chuyển động (hmi_preview.py)
  /hmi/pause    -> std_msgs/Bool (transient local): pick_place đọc để tạm dừng

DỪNG KHẨN không đi qua đây: Unity phát thẳng /robot/estop cho bridge, nên node này treo hay chết thì nút dừng vẫn có tác dụng.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections import OrderedDict
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # chạy trực tiếp file này khi phát triển
from robot7dof_bridge import kin
from robot7dof_bridge.hmi_reason import code_of
from robot7dof_bridge.pick_safety import STOP_EXIT, Stopped
from robot7dof_bridge.robot_const import GRIP_CLOSE_US, GRIP_MAX_US, GRIP_OPEN_US

MANUAL_ONLY = ("FK", "IK", "GRIP_OPEN", "GRIP_CLOSE")
JOBS = MANUAL_ONLY + ("HOME", "RESET")
COMMANDS = JOBS + ("MODE_AUTO", "MODE_MANUAL", "START", "PAUSE", "CONTINUE", "ABORT", "PICK_OK", "PICK_SKIP")
MAX_RUNS = 50
DEFAULT_PRESETS = ["Kịch bản nền | --scene D01_ban_tinh"]
GHOST_LINKS = ["link0", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "tool_link", "left_link", "right_link"]
LIMIT_SLACK = math.radians(0.3)          # Unity làm tròn 0.1°: nhận giá trị nằm ngay trên mép giới hạn


class Refuse(Exception):
    """Không thực hiện lệnh. started = robot đã bắt đầu làm rồi mới hỏng.
    detail: phần cụ thể, ngắn, Unity ghép sau câu của mã lý do (khớp nào, hai vật nào)."""

    def __init__(self, code, why="", started=False, detail=""):
        super().__init__(why or code)
        self.code, self.why, self.started, self.detail = code, why, started, detail


def numbers(d, key, n):
    """n số hữu hạn trong d[key]; sai thì Refuse."""
    v = d.get(key)
    if not isinstance(v, list) or len(v) != n or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in v):
        raise Refuse("CONFIG", f"lệnh thiếu hoặc sai '{key}' (cần {n} số)")
    return [float(x) for x in v]


def joint_target(q_deg):
    """Đích FK (độ) -> rad, nằm trong giới hạn khớp."""
    q = np.radians(q_deg)
    out = (q < kin.Q_MIN - LIMIT_SLACK) | (q > kin.Q_MAX + LIMIT_SLACK)
    if out.any():
        j = int(np.argmax(out))
        lo, hi = math.degrees(kin.Q_MIN[j]), math.degrees(kin.Q_MAX[j])
        raise Refuse("JOINT_LIMIT", f"J{j + 1} = {q_deg[j]:.1f}° ngoài giới hạn [{lo:.0f}, {hi:.0f}]°",
                     detail=f"J{j + 1}: {lo:.0f}° đến {hi:.0f}°")
    return np.clip(q, kin.Q_MIN + 1e-3, kin.Q_MAX - 1e-3)


def parse_presets(items, custom=""):
    """["Tên | tham số pick_loop", ...] -> [(tên, [tham số])]. custom: tham số cycle_args của người dùng, đứng đầu danh sách.
    Mục sai cú pháp bị bỏ, trả về kèm danh sách lỗi."""
    out, bad = [], []
    for it in ([f"Cấu hình riêng | {custom}"] if str(custom).strip() else []) + [str(i) for i in items]:
        name, sep, args = it.partition("|")
        try:
            a = shlex.split(args)
        except ValueError as e:
            bad.append(f"{it!r}: {e}")
            continue
        if not name.strip() or not sep or not a or any(n == name.strip() for n, _ in out):
            bad.append(f"{it!r}: cần dạng 'Tên | tham số', tên không trùng")
            continue
        out.append((name.strip(), a))
    return out, bad


def with_runs(args, runs):
    """Tham số pick_loop với số lượt = runs; runs None thì giữ số trong cấu hình (không có thì 1)."""
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False, exit_on_error=False)
    ap.add_argument("-n", "--runs", type=int, default=1)
    known, rest = ap.parse_known_args(list(args))
    return ["-n", str(known.runs if runs is None else runs), *rest]


class Core:
    """Luật nhận lệnh, không phụ thuộc ROS. `robot` làm việc thật: ready(), run(cmd, d), start(on_end, d), presets(), abort(), cycle_active(), set_pause(b),
    pick(ref, ok). `send(dict)` gửi câu trả lời."""

    def __init__(self, robot, send, spawn=None):
        self.robot, self.send = robot, send
        self.spawn = spawn or (lambda f: threading.Thread(target=f, daemon=True).start())
        self.lock = threading.RLock()
        self.mode, self.job, self.job_id, self.paused = "AUTO", "", "", False
        self.seen = OrderedDict()                                # id -> câu trả lời gần nhất (Unity gửi lại thì trả lời lại, không làm lại)
        self.last = {}

    # ------------------------------------------------------------ trả lời
    def reply(self, d, state, code="", why="", quiet=False, detail=""):
        r = dict(id=d["id"], cmd=d["cmd"], state=state, code=code, why=why, detail=detail, quiet=quiet)
        with self.lock:
            self.seen[r["id"]] = r
            while len(self.seen) > 64:
                self.seen.popitem(last=False)
            if state != "ACCEPTED":
                self.last = r
        self.send(r)

    def status(self):
        with self.lock:
            la, cyc = self.last, bool(self.robot.cycle_active())
            if self.paused and not cyc:                          # chu trình đã hết: không để lệnh tạm dừng cũ chặn chu trình sau
                self.set_pause(False)
            return dict(mode=self.mode, job=self.job, job_id=self.job_id, cycle=cyc, paused=self.paused,
                        last_id=la.get("id", ""), last_cmd=la.get("cmd", ""), last_state=la.get("state", ""),
                        last_code=la.get("code", ""), last_why=la.get("why", ""), last_detail=la.get("detail", ""), last_quiet=la.get("quiet", False), presets=self.robot.presets())

    # ------------------------------------------------------------ nhận lệnh
    def handle(self, raw):
        try:
            d = json.loads(raw)
            d = dict(d, id=str(d["id"]), cmd=str(d["cmd"]))
        except (ValueError, KeyError, TypeError):
            return                                               # không có id thì không biết trả lời ai
        with self.lock:
            old = self.seen.get(d["id"])
            if old is not None:
                self.send(old)
                return
            try:
                self._accept(d)
            except Refuse as e:
                self.reply(d, "REJECTED", e.code, e.why, detail=e.detail)

    def _accept(self, d):
        cmd, cyc = d["cmd"], self.robot.cycle_active()
        if cmd not in COMMANDS:
            raise Refuse("UNSUPPORTED", f"không có lệnh {cmd}")
        if cmd in ("PICK_OK", "PICK_SKIP"):
            if not self.robot.pick(str(d.get("ref", "")), cmd == "PICK_OK"):
                raise Refuse("PICK_EXPIRED")
            return self.reply(d, "DONE")
        if cmd in ("PAUSE", "CONTINUE"):
            if cmd == "PAUSE" and not cyc:
                raise Refuse("NO_CYCLE")
            self.set_pause(cmd == "PAUSE")
            return self.reply(d, "DONE")
        if cmd == "ABORT":
            if not cyc:
                raise Refuse("NO_CYCLE")
            if not self.robot.abort():
                raise Refuse("EXTERNAL", "chu trình chạy từ terminal: dừng bằng Ctrl+C ở đó")
            return self.reply(d, "DONE")
        if self.job:
            raise Refuse("BUSY", f"đang thực hiện {self.job}")
        if cyc:
            raise Refuse("CYCLE", "chu trình gắp thả đang chạy")
        if cmd in ("MODE_AUTO", "MODE_MANUAL"):
            self.mode = cmd[5:]
            return self.reply(d, "DONE")
        if cmd in MANUAL_ONLY and self.mode != "MANUAL":
            raise Refuse("MODE", "chỉ nhận ở chế độ Thủ công")
        if cmd == "START" and self.mode != "AUTO":
            raise Refuse("MODE", "chỉ nhận ở chế độ Tự động")
        if cmd == "START":
            self._check_start(d)
        if cmd == "FK":                                          # tham số sai thì nói ngay, chưa cần hỏi robot
            d["q_rad"] = joint_target(numbers(d, "q", 7))
        if cmd == "IK":
            numbers(d, "xyz", 3), numbers(d, "rpy", 3)
        self.job, self.job_id = cmd, d["id"]
        self.spawn(lambda: self._work(d))

    def _check_start(self, d):
        runs = d.get("runs") or None                             # Unity gửi 0 khi không chọn
        if runs is not None and (isinstance(runs, bool) or not isinstance(runs, int) or not 1 <= runs <= MAX_RUNS):
            raise Refuse("CONFIG", f"số lượt phải từ 1 đến {MAX_RUNS}")
        d["runs"], names = runs, self.robot.presets()
        name = d["preset"] = str(d.get("preset") or (names[0] if names else ""))
        if name not in names:
            raise Refuse("CONFIG", f"không có chế độ chạy '{name}' trong hmi.yaml", detail="chế độ chạy không còn trong cấu hình" if name else "")

    def busy_code(self):
        """Mã vì sao lúc này không nên tính gì thêm cho robot; rỗng = rảnh."""
        with self.lock:
            return "BUSY" if self.job else ("CYCLE" if self.robot.cycle_active() else "")

    def set_pause(self, on):
        self.paused = bool(on)
        self.robot.set_pause(self.paused)

    def _work(self, d):
        """Luồng riêng: chờ robot, không giữ khoá trong lúc chờ. Mọi đường thoát đều phải trả lời và nhả self.job."""
        cmd, res = d["cmd"], None
        try:
            if cmd != "RESET":
                bad = self.robot.ready()
                if bad:
                    raise Refuse(code_of(bad), bad)
            if cmd == "START":
                self.set_pause(False)
                self.robot.start(lambda ok, code, why, quiet: self._cycle_end(d, ok, code, why, quiet), d)
                self.reply(d, "ACCEPTED")
                return
            self.reply(d, "ACCEPTED")
            self.robot.run(cmd, d)
            res = ("DONE", "", "")
        except Refuse as e:
            res = ("FAILED" if e.started else "REJECTED", e.code, e.why, False, e.detail)
        except Stopped as e:
            with self.lock:
                begun = self.seen.get(d["id"], {}).get("state") == "ACCEPTED"
            res = ("FAILED" if begun else "REJECTED", "STOPPED", str(e))
        except Exception as e:                                   # noqa: BLE001 - lệnh nào cũng phải có câu trả lời
            res = ("FAILED", code_of(str(e)) or "OTHER", f"{type(e).__name__}: {e}")
        finally:
            with self.lock:
                self.job = self.job_id = ""                      # nhả TRƯỚC khi báo kết quả: Unity có thể gửi lệnh kế ngay
            if res is not None:
                self.reply(d, *res)

    def _cycle_end(self, d, ok, code, why, quiet):
        with self.lock:
            if self.paused:
                self.set_pause(False)
        self.reply(d, "DONE" if ok else "FAILED", code, why, quiet)


# ==================================================================== phần chạm vào ROS / robot
class Cycle:
    """Chương trình gắp thả chạy như người dùng gõ ở terminal: tiến trình pick_loop riêng, log ra tệp."""

    def __init__(self, log_dir, saw_fail):
        self.log_dir, self.saw_fail, self.p = Path(log_dir).expanduser(), saw_fail, None
        self.aborted = False

    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self, args, on_end):
        self.log_dir.mkdir(parents=True, exist_ok=True)
        path = self.log_dir / time.strftime("hmi_cycle_%Y%m%d_%H%M%S.txt")
        t0, self.aborted = time.monotonic(), False
        with open(path, "wb") as f:
            self.p = subprocess.Popen([sys.executable, "-u", "-m", "robot7dof_bridge.pick_loop", *args], stdin=subprocess.DEVNULL,
                                      stdout=f, stderr=subprocess.STDOUT, start_new_session=True,
                                      # launch chạy nền (&, systemd) thì SIGINT bị bỏ qua và di truyền: khi đó nút Kết thúc mất tác dụng
                                      preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        threading.Thread(target=self._watch, args=(self.p, path, t0, on_end), daemon=True).start()
        return path

    def _watch(self, p, path, t0, on_end):
        rc = p.wait()
        text = path.read_text(encoding="utf-8", errors="replace")
        if rc == 0:
            return on_end(True, "", "", False)
        hits = re.findall(r"^(?:DỪNG|lỗi): (.*)$", text, re.M)
        why = hits[-1] if hits else f"chương trình thoát với mã {rc}, xem {path}"
        if self.aborted:
            return on_end(False, "CANCELLED", why, True)
        code = "STOPPED" if rc in (130, STOP_EXIT) else ("CONFIG" if rc == 2 and not hits else code_of(why))
        on_end(False, code, why, self.saw_fail(t0))

    def abort(self):
        """Như Ctrl+C ở terminal: chương trình gắp thả tự dừng robot rồi thoát. False = chu trình không phải do ở đây chạy."""
        if not self.running():
            return False
        self.aborted = True
        os.killpg(self.p.pid, signal.SIGINT)
        return True

    def close(self):
        """Tắt node: không để chương trình gắp thả chạy tiếp một mình."""
        if self.abort():
            try:
                self.p.wait(5.0)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL)


def main():
    import rclpy
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPositionFK
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from robot7dof_scene_tools.srv import ComputeDistances
    from std_msgs.msg import Bool, String, UInt16

    from robot7dof_bridge.hmi_monitor import RANGE_M, TARGET_IDS, TARGET_PREFIXES, closest
    from robot7dof_bridge.hmi_preview import Preview
    from robot7dof_bridge.move_pose import ERR, MovePose, make_executor

    class Robot:
        """Phần làm việc thật của Core."""

        def __init__(self, node, mp):
            self.node, self.mp = node, mp
            dp = node.declare_parameter
            self.speed = float(dp("speed_manual", 0.2).value)
            self.speed_home = float(dp("speed_home", 0.3).value)
            self.squeeze_us = int(dp("grip_squeeze_us", 60).value)
            self.info, self.t_info, self.task, self.t_task, self.t_fail = {}, -1e9, {}, -1e9, -1e9
            self.req, self.t_req = {}, -1e9                      # yêu cầu xác nhận gắp đang chờ
            self.modes, bad = parse_presets(dp("cycle_presets", DEFAULT_PRESETS).value, dp("cycle_args", "").value)
            for b in bad:
                node.get_logger().error(f"hmi.yaml, cycle_presets: bỏ qua {b}")
            self.cycle = Cycle(str(dp("log_dir", "~/robot7dof_logs").value),
                               lambda t0: self.t_fail >= t0)
            self.pub_grip = node.create_publisher(UInt16, "/gripper_us", 10)
            self.pub_ans = node.create_publisher(String, "/hmi/pick_answer", 10)
            self.pub_pause = node.create_publisher(Bool, "/hmi/pause", QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.set_pause(False)
            self.fk_cli = mp.create_client(GetPositionFK, "compute_fk")
            node.create_subscription(String, "/robot/info", self.on_info, 5)
            node.create_subscription(String, "/task/state", self.on_task, 10)
            node.create_subscription(String, "/hmi/pick_request", self.on_req, 5)

        @staticmethod
        def parse(m):
            try:
                d = json.loads(m.data)
                return d if isinstance(d, dict) else {}
            except ValueError:
                return {}

        def on_info(self, m):
            self.info, self.t_info = self.parse(m), time.monotonic()

        def on_task(self, m):
            self.task, self.t_task = self.parse(m), time.monotonic()
            if self.task.get("state") == "FAIL":
                self.t_fail = self.t_task

        def on_req(self, m):
            self.req, self.t_req = self.parse(m), time.monotonic()

        # ---- giao diện mà Core cần
        def cycle_active(self):
            """Kể cả pick_place chạy từ terminal."""
            return self.cycle.running() or (self.task.get("state") in ("RUN", "DETECT") and time.monotonic() - self.t_task < 1.5)

        def ready(self):
            if time.monotonic() - self.t_info > 2.0:
                return "robot_bridge không gửi trạng thái robot"
            return self.mp.robot_problem()                       # đang bị giữ sau STOP: ném Stopped

        def abort(self):
            return self.cycle.abort()

        def set_pause(self, on):
            self.pub_pause.publish(Bool(data=bool(on)))

        def pick(self, ref, ok):
            if not self.req.get("show") or str(self.req.get("id")) != ref or time.monotonic() - self.t_req > 2.0:
                return False
            self.pub_ans.publish(String(data=json.dumps(dict(id=ref, ok=bool(ok)))))
            return True

        def presets(self):
            return [n for n, _ in self.modes]

        def start(self, on_end, d):
            args = with_runs(dict(self.modes)[d["preset"]], d["runs"])
            self.node.get_logger().info(f"chạy pick_loop {shlex.join(args)}; log: {self.cycle.start(args, on_end)}")

        def run(self, cmd, d):
            if cmd == "RESET":
                self.mp.resume()
                bad = self.mp.robot_problem()
                if bad:
                    raise Refuse(code_of(bad), bad)
            elif cmd == "FK":
                self.go(d["q_rad"], self.speed)
            elif cmd == "HOME":
                self.go(np.zeros(7), self.speed_home)
                self.mp.settle_to([0.0] * 7)
            elif cmd == "IK":
                xyz, rpy = numbers(d, "xyz", 3), numbers(d, "rpy", 3)
                q = self.preview.recall(xyz, rpy) if self.preview is not None else None      # đúng tư thế người vận hành đã xem
                self.go(self.solve(xyz, rpy) if q is None else q, self.speed)
            else:
                self.grip(cmd == "GRIP_CLOSE")

        # ---- chuyển động
        preview = None

        # ---- xem trước tư thế đích (hmi_preview.Preview gọi, trong luồng riêng)
        def limits(self, d):
            return joint_target(numbers(d, "q", 7))

        def pose(self, d):
            return numbers(d, "xyz", 3), numbers(d, "rpy", 3)

        def arm_q(self):
            return self.mp.arm_q()

        def ik(self, xyz_mm, rpy_deg):
            """Nghiệm không va chạm; không có thì nghiệm có va chạm (để vẽ cho người vận hành thấy vướng ở đâu); None = không tới được."""
            try:
                return self.solve(xyz_mm, rpy_deg)
            except Refuse:
                from robot7dof_bridge.move_pose import rpy_to_mat
                return self.mp.solve_ik("world", np.array(xyz_mm) / 1000.0, rpy_to_mat(*np.radians(rpy_deg)), tries=4, perturb=1.0,
                                        avoid_collisions=False)

        def check(self, q):
            """Khoảng cách tính như ô khoảng cách trên màn hình (hmi_monitor): gồm cả khung camera, bỏ vật gắp."""
            r = self.mp.check_states([q])
            if not r.valid[0]:
                return False, r.contact[0], None
            rq = ComputeDistances.Request()
            rq.positions, rq.max_distance, rq.include_self = [float(v) for v in q], RANGE_M, True
            self.mp.need(self.mp.dist_cli, "/scene_tools/compute_distances", 2.0)
            best = closest(self.mp.wait(self.mp.dist_cli.call_async(rq), 3.0), TARGET_PREFIXES, set(TARGET_IDS))
            return True, "", None if best is None else max(0.0, best[0])

        def links(self, q):
            self.mp.need(self.fk_cli, "compute_fk", 2.0)
            rq = GetPositionFK.Request()
            rq.header.frame_id = "world"
            rq.robot_state = self.mp.with_arm(q)
            rq.fk_link_names = GHOST_LINKS
            r = self.mp.wait(self.fk_cli.call_async(rq), 3.0)
            return [(n, (p.pose.position.x, p.pose.position.y, p.pose.position.z),
                     (p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w))
                    for n, p in zip(r.fk_link_names, r.pose_stamped)]

        def solve(self, xyz_mm, rpy_deg):
            from robot7dof_bridge.move_pose import rpy_to_mat
            q = self.mp.solve_ik_best("world", np.array(xyz_mm) / 1000.0, rpy_to_mat(*np.radians(rpy_deg)))
            if q is None:
                raise Refuse("NO_IK", "ngoài tầm với, vượt giới hạn khớp hoặc va chạm tại đích")
            return q

        def go(self, q, speed):
            """Đường CBF-QP ba tầng (cbf+plan), giám sát vật cản trong lúc chạy (như đoạn đi xa của pick_place)."""
            q0 = self.mp.arm_q()
            code, st = self.mp.go_joints_cbf(q, speed, "cbf+plan", log=lambda s: self.node.get_logger().info(str(s).strip()))
            if code == MoveItErrorCodes.SUCCESS:
                return
            name = ERR.get(code, str(code))
            why = self.mp.robot_problem() or (f"{name}: {st['goal_in_collision']}" if "goal_in_collision" in st else name)
            moved = float(np.max(np.abs(self.mp.arm_q() - q0))) > math.radians(1.0)      # chưa nhúc nhích thì là bị từ chối
            raise Refuse(code_of(why), why, started=moved, detail=str(st.get("goal_in_collision", "")).replace(" chạm ", " – "))

        def grip(self, close):
            if self.info.get("state") == "SIM":
                raise Refuse("UNSUPPORTED", "tay kẹp thủ công chưa hỗ trợ Gazebo")
            self.pub_grip.publish(UInt16(data=GRIP_CLOSE_US if close else GRIP_OPEN_US))
            want, t0 = ((3, 5) if close else (2,)), time.monotonic()
            while True:                                          # trạng thái do firmware suy từ vị trí ĐO: 2 mở, 3 đóng, 5 đang kẹp vật
                time.sleep(0.05)
                t = time.monotonic() - t0
                g = self.info.get("grip", 0)
                if self.info.get("held"):
                    raise Stopped("dừng khi tay kẹp đang chạy")
                if t > 0.5 and g in want:
                    break
                if t > 4.0:
                    raise Refuse("GRIP_FAILED", f"trạng thái tay kẹp {g}", started=True)
            if g == 5:                                           # không để servo gồng hết lực vào vật: đích lùi về sát vật
                us = int(self.info.get("gripper_us", 0))
                if GRIP_OPEN_US <= us <= GRIP_MAX_US:
                    self.pub_grip.publish(UInt16(data=min(us + self.squeeze_us, GRIP_MAX_US)))

    rclpy.init()
    node = Node("hmi_gateway")
    mp = MovePose("hmi_motion", obey_pause=False)
    robot = Robot(node, mp)
    pub_r = node.create_publisher(String, "/hmi/reply", 20)
    pub_s = node.create_publisher(String, "/hmi/status", 2)

    def send(r):
        pub_r.publish(String(data=json.dumps(r, ensure_ascii=False)))
        lg = node.get_logger()
        (lg.info if r["state"] in ("ACCEPTED", "DONE") else lg.warn)(
            f"{r['cmd']}: {r['state']}" + (f" [{r['code']}] {r['why']}" if r["code"] else ""))

    core = Core(robot, send)
    robot.busy = core.busy_code
    pub_p = node.create_publisher(String, "/hmi/preview_reply", 5)
    robot.preview = Preview(robot, lambda r: pub_p.publish(String(data=json.dumps(r, ensure_ascii=False))), Refuse)
    node.create_subscription(String, "/hmi/preview", lambda m: robot.preview.ask(m.data), 5)
    threading.Thread(target=robot.preview.loop, daemon=True).start()
    node.create_subscription(String, "/hmi/request", lambda m: core.handle(m.data), 20)
    node.create_timer(0.2, lambda: pub_s.publish(String(data=json.dumps(core.status(), ensure_ascii=False))))
    node.get_logger().info(f"sẵn sàng nhận lệnh từ Unity; chế độ chạy: {', '.join(robot.presets())}")
    ex = make_executor()
    ex.add_node(node)
    ex.add_node(mp)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        robot.cycle.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
