"""Đọc tư thế các model trong Gazebo KÈM TÊN từ /world/<world>/pose/info.

ros_gz_bridge đổi Pose_V sang TFMessage nhưng bỏ mất tên model (child_frame_id rỗng), nên ở đây đọc thẳng từ
gz-transport:
  1. thư viện Python gz.transport13 / gz.msgs10 (nếu có),
  2. nếu không có: chạy `gz topic -e --json-output` và đọc từng dòng JSON.
Kết quả: dict tên -> (x, y, z [m], qx, qy, qz, qw, t_nhận).
"""
import json
import shutil
import subprocess
import threading
import time


class PoseSource:
    def __init__(self, world="workcell", log=print):
        self.topic = f"/world/{world}/pose/info"
        self.lock = threading.Lock()
        self.poses = {}
        self.backend = None
        self._proc = None
        try:
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GzNode
            self._gz = GzNode()
            if self._gz.subscribe(Pose_V, self.topic, self._on_pb):
                self.backend = "gz.transport13 (Python)"
        except ImportError:
            pass
        if self.backend is None:
            gz = shutil.which("gz")
            if gz is None:
                raise RuntimeError("không có gz.transport13 Python lẫn lệnh `gz`: cài ros-jazzy-ros-gz")
            self._proc = subprocess.Popen([gz, "topic", "-e", "--json-output", "-t", self.topic],
                                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
            threading.Thread(target=self._read_cli, daemon=True).start()
            self.backend = "gz topic --json-output"
        log(f"đọc tư thế model từ {self.topic} qua {self.backend}")

    def _store(self, items):
        now = time.time()
        with self.lock:
            for it in items:
                self.poses[it[0]] = (*it[1:], now)

    def _on_pb(self, m):
        self._store([(p.name, p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y,
                      p.orientation.z, p.orientation.w) for p in m.pose if p.name])

    def _read_cli(self):
        for line in self._proc.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            out = []
            for p in m.get("pose", []):
                if not p.get("name"):
                    continue
                pos, q = p.get("position", {}), p.get("orientation", {})
                out.append((p["name"], pos.get("x", 0.0), pos.get("y", 0.0), pos.get("z", 0.0),
                            q.get("x", 0.0), q.get("y", 0.0), q.get("z", 0.0), q.get("w", 1.0)))
            self._store(out)

    def snapshot(self, max_age=None):
        now = time.time()
        with self.lock:
            return {k: v for k, v in self.poses.items() if max_age is None or now - v[7] <= max_age}

    def wait(self, timeout=3.0):
        t_end = time.time() + timeout
        while time.time() < t_end and not self.poses:
            time.sleep(0.05)
        time.sleep(0.2)
        return self.snapshot()

    def close(self):
        if self._proc:
            self._proc.terminate()
