"""Phiên ghi của bản sao số: đọc / ghi bag, số liệu tóm tắt, bộ phát lại (không chạm vào node ROS; twin_recorder và twin_report dùng).

Mỗi phiên là một thư mục trong ~/robot7dof_logs/sessions:
  <tên>/bag/       rosbag2 (mcap): mở được bằng ros2 bag, PlotJuggler, Foxglove
  <tên>/info.json  thời điểm, vật, kết quả, thời gian dự tính / thực tế, sai lệch lệnh – đo, khoảng cách nhỏ nhất
"""
from __future__ import annotations

import bisect
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from robot7dof_bridge import kin, twin_state
from robot7dof_bridge.track_log import log_dir

JOINTS, DESIRED, SERVO = "/joint_states", "/robot_bridge/desired_joint_states", "/robot/servo_state"
INFO, CLEAR, TASK, PATH, TWIN, SCENE = ("/robot/info", "/robot/clearance", "/task/state", "/planned_tcp_path", "/twin/state",
                                        "/monitored_planning_scene")
TYPES = {JOINTS: "sensor_msgs/msg/JointState", DESIRED: "sensor_msgs/msg/JointState", SERVO: "std_msgs/msg/String", INFO: "std_msgs/msg/String",
         CLEAR: "std_msgs/msg/String", TASK: "std_msgs/msg/String", PATH: "nav_msgs/msg/Path", TWIN: "std_msgs/msg/String",
         SCENE: "moveit_msgs/msg/PlanningScene"}
SHOWN = (SCENE, JOINTS, INFO, TASK, CLEAR, PATH, TWIN)          # phát lại cho Unity; DESIRED và SERVO chỉ để phân tích
ARM = [f"joint{i}" for i in range(1, 8)]
MAX_LAG_S = 0.15


def sessions_dir() -> Path:
    return log_dir() / "sessions"


# ---------------------------------------------------------------- bag
class BagWriter:
    def __init__(self, folder: Path):
        import rosbag2_py as rb
        self.rb, self.w, self.known = rb, rb.SequentialWriter(), {}
        self.w.open(rb.StorageOptions(uri=str(folder), storage_id="mcap"), rb.ConverterOptions("cdr", "cdr"))

    def write(self, topic, data, t_ns):
        if topic not in self.known:
            self.known[topic] = len(self.known) + 1
            self.w.create_topic(self.rb.TopicMetadata(id=self.known[topic], name=topic, type=TYPES[topic], serialization_format="cdr"))
        self.w.write(topic, data, int(t_ns))

    def close(self):
        self.w.close()


def read_bag(folder: Path):
    """[(t_ns, topic, bytes)] theo thời gian."""
    import rosbag2_py as rb
    r = rb.SequentialReader()
    r.open(rb.StorageOptions(uri=str(folder)), rb.ConverterOptions("cdr", "cdr"))
    out = []
    while r.has_next():
        topic, data, t = r.read_next()
        out.append((int(t), topic, bytes(data)))
    out.sort(key=lambda m: m[0])
    return out


def decode(topic, data):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    return deserialize_message(data, get_message(TYPES[topic]))


def stamp_s(m, t_ns):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    return t if t > 0 else t_ns * 1e-9


# ---------------------------------------------------------------- số liệu
class Samples:
    """Lệnh và góc đo của một phiên, cùng một trục thời gian (s, 0 = lúc bắt đầu)."""

    def __init__(self, msgs):
        self.t0 = msgs[0][0] * 1e-9 if msgs else 0.0
        tm, qm, tc, qc, self.clear, self.task = [], [], [], [], [], {}
        online = twin_state.OnlineCommand()
        for t_ns, topic, data in msgs:
            if topic in (JOINTS, DESIRED):
                m = decode(topic, data)
                i = {n: k for k, n in enumerate(m.name)}
                if not all(j in i for j in ARM):
                    continue
                q, t = [float(m.position[i[j]]) for j in ARM], stamp_s(m, t_ns) - self.t0
                (tm if topic == JOINTS else tc).append(t)
                (qm if topic == JOINTS else qc).append(q)
            elif topic in (SERVO, CLEAR, TASK):
                try:
                    d = json.loads(decode(topic, data).data)
                except ValueError:
                    continue
                if topic == SERVO:
                    c = online.push(d)
                    if c is not None:
                        tc.append(c[0] - self.t0)
                        qc.append(list(c[1]))
                elif topic == CLEAR:
                    if d.get("near"):
                        self.clear.append((t_ns * 1e-9 - self.t0, float(d["d_mm"]), f"{d.get('body', '')} – {d.get('other', '')}"))
                elif d.get("state") not in (None, "IDLE"):
                    self.task = d
        self.tm, self.qm = self._sorted(tm, qm)
        self.tc, self.qc = self._sorted(tc, qc)

    @staticmethod
    def _sorted(t, q):
        if not t:
            return np.zeros(0), np.zeros((0, 7))
        t, i = np.unique(np.asarray(t, float), return_index=True)
        return t, np.asarray(q, float)[i]

    def measured_at(self, t):
        return np.stack([np.interp(t, self.tm, self.qm[:, j]) for j in range(7)], axis=1)

    def error(self, lag=0.0):
        """(t, lệnh, đo, lệnh − đo) rad; lag > 0: góc đo lấy muộn hơn lệnh ngần này (bù trễ). Chỉ lấy đoạn có đủ cả hai."""
        ok = (self.tc >= self.tm[0]) & (self.tc + lag <= self.tm[-1]) if len(self.tm) > 1 else np.zeros(len(self.tc), bool)
        t, qc = self.tc[ok], self.qc[ok]
        qm = self.measured_at(t + lag) if len(t) else np.zeros((0, 7))
        return t, qc, qm, qc - qm

    def lag(self):
        """Độ trễ chung (s) làm sai lệch J1..J6 nhỏ nhất; None khi chuyển động quá ít để đo."""
        if len(self.tc) < 20 or np.ptp(self.qc[:, :6], axis=0).max() < math.radians(2.0):
            return None
        best = min((float(np.mean(self.error(s)[3][:, :6] ** 2)), s) for s in np.arange(0.0, MAX_LAG_S + 1e-9, 0.002) if len(self.error(s)[0]))
        return best[1]


def tcp_error_mm(qc, qm):
    out = np.zeros(len(qc))
    for i, (a, b) in enumerate(zip(qc, qm)):
        a, b = np.array(a), np.array(b)
        a[6] = b[6]                                               # servo J7 đọc về nhiễu; không đổi vị trí đầu công cụ
        out[i] = 1000.0 * np.linalg.norm(kin.fk(a)[:3, 3] - kin.fk(b)[:3, 3])
    return out


def stats_of(s: Samples) -> dict:
    """Số liệu tóm tắt. raw: lệnh và đo cùng thời điểm (gồm độ trễ); path: sau khi bù độ trễ chung = robot lệch khỏi đường bao xa."""
    r = dict(err_max=-1.0, err_rms=-1.0, err_joint=0, tcp_max=-1.0, tcp_rms=-1.0, lag_ms=-1.0, path_max=-1.0, path_rms=-1.0, d_min=-1.0, d_pair="")
    if s.clear:
        _, d, pair = min(s.clear, key=lambda c: c[1])
        r.update(d_min=round(d, 1), d_pair=pair)
    t, qc, qm, e = s.error()
    if len(t) >= 5:
        a = np.degrees(np.abs(e[:, :6]))
        tcp = tcp_error_mm(qc, qm)
        r.update(err_max=round(float(a.max()), 3), err_joint=int(np.argmax(a.max(axis=0))) + 1, err_rms=round(float(np.sqrt(np.mean(a ** 2))), 3),
                 tcp_max=round(float(tcp.max()), 2), tcp_rms=round(float(np.sqrt(np.mean(tcp ** 2))), 2))
        lag = s.lag()
        if lag is not None:
            _, qc, qm, _ = s.error(lag)
            tcp = tcp_error_mm(qc, qm)
            r.update(lag_ms=round(1000 * lag), path_max=round(float(tcp.max()), 2), path_rms=round(float(np.sqrt(np.mean(tcp ** 2))), 2))
    return r


def save_info(folder: Path, info: dict):
    tmp = folder / "info.json.tmp"
    tmp.write_text(json.dumps(info, ensure_ascii=False, indent=1), encoding="utf-8")
    tmp.replace(folder / "info.json")


def load_sessions(root: Path):
    """Mọi phiên đọc được, mới nhất trước."""
    out = []
    for f in root.glob("*/info.json"):
        try:
            d = json.loads(f.read_text(encoding="utf-8"))
            d["name"] = f.parent.name
            float(d["dur"]), str(d["start"])
            out.append(d)
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return sorted(out, key=lambda d: (d["start"], d["name"]), reverse=True)


COLUMNS = ("name", "start", "sim", "label", "result", "dur", "est", "act", "err_max", "err_joint", "err_rms", "tcp_max", "tcp_rms", "lag_ms",
           "path_max", "path_rms", "d_min", "d_pair")


def write_table(rows, path: Path):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:           # utf-8-sig: Excel đọc đúng tiếng Việt
        w = csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows([[d.get(c, "") for c in COLUMNS] for d in rows])


# ---------------------------------------------------------------- phát lại
class Player:
    """Con trỏ thời gian trên một phiên đã nạp. now: đồng hồ (s). publish(topic, bytes) gọi theo đúng thứ tự đã ghi."""

    HOLD_S = 0.2                 # đang dừng: phát lại trạng thái hiện tại để phía nhận không coi là mất dữ liệu
    SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0)

    def __init__(self, msgs, publish, now=time.monotonic):
        self.msgs = [m for m in msgs if m[1] in SHOWN]
        if not self.msgs:
            raise ValueError("phiên không có dữ liệu hiển thị được")
        t0 = msgs[0][0]
        self.ts = [(m[0] - t0) * 1e-9 for m in self.msgs]
        self.full = [json_full(m) for m in self.msgs]
        self.dur = self.ts[-1]
        self.publish, self.now = publish, now
        self.speed, self.paused, self.t = 1.0, False, 0.0
        self.i, self.t_real, self.t_hold = 0, now(), -1e9
        self.seek(0.0)

    def seek(self, t):
        """Dựng lại trạng thái tại t: tin cuối của mỗi topic; riêng cảnh thì lấy bản đủ gần nhất rồi các thay đổi sau nó."""
        self.t = min(max(float(t), 0.0), self.dur)
        self.i = bisect.bisect_right(self.ts, self.t)
        self._snapshot(scene=True)
        self.t_real = self.t_hold = self.now()

    def _snapshot(self, scene):
        last, first = {}, {}
        for k in range(self.i - 1, -1, -1):
            topic = self.msgs[k][1]
            if topic != SCENE:
                last.setdefault(topic, k)
            elif scene and SCENE not in first and self.full[k]:
                first[SCENE] = k
            if len(last) == len(SHOWN) - 1 and (not scene or SCENE in first):
                break
        idx = sorted(last.values())
        if scene:
            f = first.get(SCENE)
            if f is None:                                         # bản đủ đầu tiên tới sau lúc bắt đầu một chút: dùng luôn
                f = next((k for k in range(self.i, len(self.msgs)) if self.full[k]), None)
                idx = ([f] if f is not None else []) + idx
            else:
                idx = [k for k in range(f, self.i) if self.msgs[k][1] == SCENE] + idx
        for k in idx:
            self.publish(self.msgs[k][1], self.msgs[k][2])

    def set_speed(self, s):
        self.speed = min(self.SPEEDS, key=lambda v: abs(v - float(s)))

    def pause(self, on):
        if self.paused and not on and self.t >= self.dur:         # đang ở cuối mà bấm chạy: xem lại từ đầu
            self.seek(0.0)
        self.paused = bool(on)

    def tick(self):
        now = self.now()
        dt, self.t_real = now - self.t_real, now
        if self.paused:
            if now - self.t_hold >= self.HOLD_S:
                self.t_hold = now
                self._snapshot(scene=False)
            return
        self.t = min(self.dur, self.t + dt * self.speed)
        while self.i < len(self.msgs) and self.ts[self.i] <= self.t:
            self.publish(self.msgs[self.i][1], self.msgs[self.i][2])
            self.i += 1
        if self.t >= self.dur:
            self.paused = True


def json_full(m):
    """Tin cảnh này là cảnh ĐỦ (không phải thay đổi)?"""
    return m[1] == SCENE and not decode(SCENE, m[2]).is_diff


def label_time(start: str) -> str:
    try:
        return datetime.fromisoformat(start).strftime("%d/%m %H:%M")
    except ValueError:
        return start
