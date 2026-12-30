#!/usr/bin/env python3
"""
twin_recorder - ghi phiên chạy và phát lại cho bản sao số Unity. robot.launch.py và gazebo.launch.py tự chạy node này.

GHI: mỗi chu trình gắp thả tự thành một phiên (bắt đầu và kết thúc theo /task/state, lấy thêm 2 s trước đó); hoặc ghi tay từ Unity.
     Không ghi ảnh. Một chu trình khoảng 40 s chiếm vài MB. Node không bao giờ tự xoá phiên cũ.
PHÁT LẠI: tin đã ghi được phát dưới tiền tố /replay (vd /replay/joint_states), KHÔNG BAO GIỜ trên topic thật, nên robot, MoveIt và
     bộ điều khiển không thể nhầm dữ liệu cũ với dữ liệu thật. Robot thật bắt đầu hoạt động thì tự thôi phát.

  /twin/rec/cmd    <- {"id", "cmd": REC_START | REC_STOP | PLAY (name) | PAUSE | RESUME | SEEK (t) | SPEED (speed) | STOP}
  /twin/rec/state  -> 5 Hz (10 Hz khi phát lại): {"rec", "auto", "rec_s", "play", "name", "label", "t", "dur", "paused", "speed",
                      "last_id", "last_ok", "last_code"}
  /twin/rec/list   -> 0.5 Hz và khi đổi: {"items": [{"name", "time", "label", "sim", "dur", "result", "err_max", "tcp_max", "d_min"}]}, mới nhất trước

Phân tích: ros2 run robot7dof_bridge twin_report (bảng số liệu, CSV, đồ thị). Tham số: dir, auto_record (true), list_max (40).
"""
from __future__ import annotations

import json
import shutil
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from robot7dof_bridge import twin_session as ts

PRE_S, END_S, SILENT_S = 2.0, 1.0, 3.0
MANUAL_MAX_S = 1800.0            # ghi tay dài nhất
ALWAYS = (ts.JOINTS, ts.DESIRED, ts.SERVO, ts.INFO, ts.TASK, ts.PATH, ts.TWIN)       # nghe liên tục để có phần trước khi bắt đầu
MIN_FREE = 500 * 1024 * 1024


class Refused(Exception):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


class Recorder:
    """Quyết định khi nào ghi, và phần ghi ra đĩa. Không phụ thuộc node: feed() nhận mọi tin."""

    def __init__(self, root: Path, auto=True, open_bag=ts.BagWriter, wall=time.time_ns, analyze=True):
        self.root, self.auto_on, self.open_bag, self.wall, self.analyze = Path(root), auto, open_bag, wall, analyze
        self.pre, self.w, self.info = deque(), None, {}
        self.task, self.t_task, self.t_idle = {}, 0, None
        self.sim, self.sig = False, 0                            # sig tăng khi danh sách phiên đổi
        self.failed, self.t_disk = False, 0                      # failed: phiên vừa rồi bị cắt vì không ghi được ra đĩa
        self.ignore_task = False                                 # người vận hành bấm dừng ghi giữa chu trình: không tự ghi lại chu trình đó

    @property
    def active(self):
        return self.w is not None

    def seconds(self):
        return (self.wall() - self.t0) * 1e-9 if self.active else 0.0

    def feed(self, topic, data, t_ns):
        if self.active:
            try:
                self.w.write(topic, data, t_ns)
            except Exception as e:                               # noqa: BLE001 - đĩa đầy giữa chừng: giữ phần đã ghi, node phải sống tiếp
                self.abandon(f"{type(e).__name__}: {e}")
        else:
            self.pre.append((t_ns, topic, data))
            while self.pre and t_ns - self.pre[0][0] > PRE_S * 1e9:
                self.pre.popleft()

    def on_info(self, d):
        self.sim = bool(d.get("sim", self.sim))

    def on_task(self, d, t_ns):
        self.task, self.t_task = d, t_ns

    def running(self, t_ns):
        """Chu trình gắp thả đang chạy (kể cả chạy từ terminal)."""
        return self.task.get("state") in ("RUN", "DETECT") and t_ns - self.t_task < SILENT_S * 1e9

    def tick(self):
        """Gọi vài lần mỗi giây: tự bắt đầu / kết thúc phiên theo chu trình."""
        t = self.wall()
        run = self.running(t)
        if not run:
            self.ignore_task = False
        if not self.active:
            if run and self.auto_on and not self.ignore_task:
                self.start(auto=True)
            return
        if t - self.t_disk > 5e9:
            self.t_disk = t
            if shutil.disk_usage(self.root).free < MIN_FREE:
                return self.abandon("đĩa sắp đầy")
        if not self.info["auto"]:
            if self.seconds() > MANUAL_MAX_S:                    # quên bấm dừng: khoảng 5 MB mỗi phút, để qua đêm là vài GB
                self.stop()
            return
        if run:
            self.t_idle = None
        elif self.t_idle is None:
            self.t_idle = t
        elif t - self.t_idle > END_S * 1e9:
            self.stop()

    def start(self, auto=False):
        if self.active:
            raise Refused("REC_ACTIVE")
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            if shutil.disk_usage(self.root).free < MIN_FREE:
                raise OSError("đĩa sắp đầy")
            now = datetime.now()
            base = name = now.strftime("%Y%m%d_%H%M%S")
            k = 1
            while (self.root / name).exists():
                k += 1
                name = f"{base}_{k}"
            (self.root / name).mkdir()
            self.folder = self.root / name
            self.w = self.open_bag(self.folder / "bag")
        except (OSError, RuntimeError) as e:
            print(f"không mở được phiên ghi: {e}")
            self.w = None
            self.auto_on = self.auto_on and not auto             # hỏng một lần thì thôi tự ghi, không thử lại 5 lần mỗi giây
            raise Refused("REC_DISK") from e
        self.t0 = self.wall()
        self.t_idle = None
        self.info = dict(start=now.isoformat(timespec="seconds"), auto=auto, sim=self.sim, dur=0.0, label="", result="")
        for t, topic, data in self.pre:
            self.t0 = min(self.t0, t)
            self.w.write(topic, data, t)
        self.pre.clear()

    def abandon(self, why):
        """Không ghi tiếp được: đóng phiên với phần đã có, thôi tự ghi cho tới khi mở lại node."""
        print(f"dừng phiên ghi: {why}")
        self.auto_on, self.failed = False, True
        try:
            self.stop()
        except Exception as e:                                   # noqa: BLE001
            print(f"không đóng được phiên ghi: {type(e).__name__}: {e}")

    def stop(self, by_user=False):
        if not self.active:
            raise Refused("REC_IDLE")
        w, self.w = self.w, None
        dur = (self.wall() - self.t0) * 1e-9
        w.close()
        self.ignore_task = by_user and self.running(self.wall())
        d, info = self.task, dict(self.info, dur=round(dur, 2))
        if self.info["auto"]:
            info.update(label=f"Gắp thả · {d.get('obj', '')}".strip(" ·"), result={"DONE": "ok", "FAIL": "fail"}.get(d.get("state"), "cut"),
                        code=d.get("code", ""), est=d.get("est0", -1.0), act=d.get("elapsed", -1.0))
        else:
            info.update(label="Ghi thủ công", result="manual")
        ts.save_info(self.folder, info)
        self.sig += 1
        if self.analyze:
            threading.Thread(target=self._stats, args=(self.folder, info), daemon=True).start()
        return self.folder

    def _stats(self, folder, info):
        """Đọc lại bag để tính số liệu: chạy ngoài luồng chính vì mất vài phần mười giây."""
        try:
            info.update(ts.stats_of(ts.Samples(ts.read_bag(folder / "bag"))))
            ts.save_info(folder, info)
            self.sig += 1
        except Exception as e:                                   # noqa: BLE001 - thiếu số liệu thì phiên vẫn xem lại được
            print(f"không tính được số liệu của phiên {folder.name}: {type(e).__name__}: {e}")


def brief(d):
    return dict(name=d["name"], time=ts.label_time(d["start"]), label=d.get("label", ""), sim=bool(d.get("sim")), dur=round(float(d["dur"]), 1),
                result=d.get("result", ""), err_max=d.get("err_max", -1.0), tcp_max=d.get("tcp_max", -1.0), d_min=d.get("d_min", -1.0))


def main():
    import rclpy
    from moveit_msgs.msg import PlanningSceneComponents as Psc
    from moveit_msgs.srv import GetPlanningScene
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_runtime_py.utilities import get_message
    from std_msgs.msg import String

    class TwinRecorder(Node):
        def __init__(self):
            super().__init__("twin_recorder")
            dp = self.declare_parameter
            folder = str(dp("dir", "").value)
            self.root = Path(folder).expanduser() if folder else ts.sessions_dir()
            self.rec = Recorder(self.root, bool(dp("auto_record", True).value))
            self.list_max = int(dp("list_max", 40).value)
            self.play, self.name, self.label = None, "", ""
            self.last = dict(last_id="", last_ok=True, last_code="")
            self.info, self.t_info, self.status, self.t_status = {}, -1e9, {}, -1e9
            self.items, self.sig, self.t_list = [], -1, -1e9
            for t in ALWAYS:
                self.listen(t, 100 if t in (ts.JOINTS, ts.SERVO, ts.DESIRED) else 20)
            self.listen(ts.SCENE, 20)
            self.sub_clear = None
            self.create_subscription(String, "/hmi/status", self.on_status, 5)
            self.create_subscription(String, "/twin/rec/cmd", self.on_cmd, 20)
            self.pub_s = self.create_publisher(String, "/twin/rec/state", 5)
            self.pub_l = self.create_publisher(String, "/twin/rec/list", 2)
            self.pubs = {t: self.create_publisher(get_message(ts.TYPES[t]), "/replay" + t, 100 if t == ts.JOINTS else 20) for t in ts.SHOWN}
            self.scene_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
            self.t_diff, self.t_full, self.fut = None, -1e9, None
            self.create_timer(0.1, self.tick)
            self.t_state = -1e9
            self.timer = self.create_timer(0.01, self.tick_play)
            self.timer.cancel()
            self.get_logger().info(f"phiên ghi: {self.root}; tự ghi chu trình: {'có' if self.rec.auto_on else 'không'}")

        # ---------------------------------------------------------------- ghi
        def listen(self, topic, depth):
            return self.create_subscription(get_message(ts.TYPES[topic]), topic, lambda b, t=topic: self.on_raw(t, b), depth, raw=True)

        def on_raw(self, topic, data):
            t = time.time_ns()
            data = bytes(data)
            if topic in (ts.INFO, ts.TASK):
                try:
                    d = json.loads(deserialize_message(data, String).data)
                except ValueError:
                    return
                if not isinstance(d, dict):
                    return
                if topic == ts.TASK:
                    self.rec.on_task(d, t)
                else:
                    self.info, self.t_info = d, time.monotonic()
                    self.rec.on_info(d)
            elif topic == ts.SCENE:
                if not self.rec.active:
                    return
                m = ts.decode(topic, data)
                att = m.robot_state.attached_collision_objects
                if m.is_diff and not m.world.collision_objects and not att:
                    return                                       # chỉ là góc khớp đổi
                if m.is_diff:
                    self.t_diff = time.monotonic()
            self.rec.feed(topic, data, t)

        def full_scene(self):
            """Cảnh đủ lúc bắt đầu và sau mỗi lần đổi: thiếu nó thì tua tới giữa phiên sẽ không biết đang có những vật nào."""
            now = time.monotonic()
            if self.fut is not None:
                if now - self.t_full > 5.0:
                    self.fut = None
                return
            want = self.t_diff is not None and now - self.t_diff > 0.3 and now - self.t_full > 1.0
            if not want or not self.scene_cli.service_is_ready():
                return
            rq = GetPlanningScene.Request()
            rq.components.components = Psc.WORLD_OBJECT_NAMES | Psc.WORLD_OBJECT_GEOMETRY | Psc.ROBOT_STATE_ATTACHED_OBJECTS
            self.t_diff, self.t_full = None, now
            self.fut = self.scene_cli.call_async(rq)
            self.fut.add_done_callback(self.on_full)

        def on_full(self, fut):
            if fut is not self.fut:
                return
            self.fut = None
            try:
                sc = fut.result().scene
            except Exception as e:                               # noqa: BLE001
                self.get_logger().warn(f"không lấy được cảnh cho phiên ghi: {e}")
                return
            if not self.rec.active:
                return
            sc.is_diff = False
            self.rec.feed(ts.SCENE, bytes(serialize_message(sc)), time.time_ns())

        def on_status(self, m):
            try:
                self.status, self.t_status = json.loads(m.data), time.monotonic()
            except ValueError:
                pass

        # ---------------------------------------------------------------- lệnh
        def live(self):
            """Robot (thật hoặc ảo) đang làm việc: không phát lại, người vận hành cần thấy trạng thái thật."""
            now = time.monotonic()
            if self.rec.running(time.time_ns()):
                return True
            if now - self.t_status < 1.5 and (self.status.get("job") or self.status.get("cycle")):
                return True
            return now - self.t_info < 2.5 and self.info.get("state") in ("RUN", "HOMING", "PARKING")

        def on_cmd(self, m):
            try:
                d = json.loads(m.data)
                i, cmd = str(d["id"]), str(d["cmd"])
            except (ValueError, KeyError, TypeError):
                return
            if i == self.last["last_id"]:
                return
            code = ""
            try:
                self.do(cmd, d)
            except Refused as e:
                code = e.code
            except (KeyError, TypeError, ValueError):
                code = "CONFIG"
            self.last = dict(last_id=i, last_ok=not code, last_code=code)
            self.state()

        def do(self, cmd, d):
            if cmd == "REC_START":
                if self.play is not None:
                    raise Refused("REPLAY_ON")
                self.rec.start()
            elif cmd == "REC_STOP":
                self.rec.stop(by_user=True)
            elif cmd == "PLAY":
                self.open(str(d["name"]))
            elif cmd in ("PAUSE", "RESUME", "SEEK", "SPEED", "STOP"):
                if self.play is None:
                    raise Refused("REPLAY_OFF")
                if cmd == "STOP":
                    self.close()
                elif cmd == "SEEK":
                    self.play.seek(float(d["t"]))
                elif cmd == "SPEED":
                    self.play.set_speed(float(d["speed"]))
                else:
                    self.play.pause(cmd == "PAUSE")
            else:
                raise Refused("UNSUPPORTED")

        def open(self, name):
            if self.rec.active:
                raise Refused("REC_ACTIVE")
            if self.live():
                raise Refused("REPLAY_LIVE")
            folder = self.root / name
            if not name or folder.parent != self.root or not (folder / "info.json").exists():
                raise Refused("REC_NOT_FOUND")
            try:
                info = json.loads((folder / "info.json").read_text(encoding="utf-8"))
                msgs = ts.read_bag(folder / "bag")
                self.name, self.label = name, f"{ts.label_time(info['start'])} · {info.get('label', '')}"
                self.t_play = time.monotonic()
                self.play = ts.Player(msgs, self.publish)
                self.play.pause(True)                            # chờ Unity chuyển sang chế độ xem lại rồi mới chạy
                self.began = False
            except Exception as e:                               # noqa: BLE001 - bag hỏng dở dang do tắt máy đột ngột
                self.get_logger().warn(f"không đọc được phiên {name}: {type(e).__name__}: {e}")
                self.close()
                raise Refused("REC_NOT_FOUND") from e
            self.timer.reset()

        def publish(self, topic, data):
            self.pubs[topic].publish(data)

        def close(self):
            self.play, self.name, self.label = None, "", ""
            self.timer.cancel()

        def tick_play(self):
            if self.play is None:
                return
            if not self.began and time.monotonic() - self.t_play > 0.6:
                self.began = True
                self.play.seek(0.0)
                self.play.pause(False)
            self.play.tick()

        # ---------------------------------------------------------------- vòng chậm
        def tick(self):
            was = self.rec.active
            try:
                self.rec.tick()
            except Refused as e:
                self.get_logger().error(f"không tự ghi được phiên ({e.code}): đĩa đầy hoặc không có quyền ghi vào {self.root}")
            except Exception as e:                               # noqa: BLE001 - lỗi ghi không được làm chết node
                self.get_logger().error(f"lỗi khi ghi phiên: {type(e).__name__}: {e}")
            if self.rec.failed:
                self.rec.failed = False
                self.last = dict(last_id="", last_ok=False, last_code="REC_DISK")
            if self.rec.active != was or (self.rec.active and self.sub_clear is None) or (not self.rec.active and self.sub_clear is not None):
                self.switch()
            if self.rec.active:
                self.full_scene()
            if self.play is not None and self.live():
                self.get_logger().warn("robot bắt đầu hoạt động: thôi phát lại")
                self.close()
                self.last = dict(self.last, last_id="", last_ok=False, last_code="REPLAY_LIVE")
            now = time.monotonic()
            if now - self.t_state >= (0.09 if self.play is not None else 0.19):
                self.state()
            if self.sig != self.rec.sig or now - self.t_list > 2.0:
                if self.sig != self.rec.sig:
                    self.sig = self.rec.sig
                    self.items = [brief(x) for x in ts.load_sessions(self.root)[:self.list_max]]
                self.t_list = now
                self.pub_l.publish(String(data=json.dumps(dict(items=self.items), ensure_ascii=False)))

        def switch(self):
            """Khoảng cách chỉ được tính khi có node nghe, nên chỉ nghe trong lúc ghi."""
            if self.rec.active:
                self.sub_clear = self.sub_clear or self.listen(ts.CLEAR, 10)
                self.t_diff, self.t_full = -1e9, -1e9             # lấy cảnh đủ ngay
            elif self.sub_clear is not None:
                self.destroy_subscription(self.sub_clear)
                self.sub_clear = None

        def state(self):
            self.t_state = time.monotonic()
            p, r = self.play, self.rec
            self.pub_s.publish(String(data=json.dumps(dict(
                rec=r.active, auto=bool(r.active and r.info["auto"]), rec_s=round(r.seconds(), 1), play=p is not None, name=self.name,
                label=self.label, t=round(p.t, 2) if p else 0.0, dur=round(p.dur, 2) if p else 0.0, paused=bool(p and p.paused and self.began),
                speed=p.speed if p else 1.0, **self.last), ensure_ascii=False)))

    rclpy.init()
    n = TwinRecorder()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if n.rec.active:
            n.rec.analyze = False                                # đang tắt máy: đóng bag cho lành, số liệu tính sau bằng twin_report
            n.rec.stop()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
