"""Tiến trình riêng cho vòng CBF-QP trực tuyến 100 Hz (giai đoạn 3, rà soát 17/12).

Vì sao: đo trong tiến trình pick_place (robot ảo, cảnh S01), một truy vấn khoảng cách ~0.9 ms nhưng đỉnh tới 52 ms chỉ vì
executor ROS cùng tiến trình, và p99 86–97 ms khi luồng lập trước kiểm đường song song — do GIL của Python, không do
khoá cảnh (khoá theo nhóm không đổi kết quả). Vòng điều khiển phải đứng một mình như controller server của robot tự hành.

Thiết kế: tiến trình con (multiprocessing "spawn") có node ROS "online_ctrl" riêng và MỘT luồng duy nhất:
    tính các điểm của chu kỳ -> spin_once trong phần thời gian còn lại (nhận /robot/servo_state, /obstacles/json,
    /joint_states, /monitored_planning_scene) -> chu kỳ sau.
Không luồng nào khác tranh GIL. Planning Scene đọc lại KHÔNG chặn (call_async, nạp khi xong, trong lúc rảnh).
Tiến trình cha (OnlineExec.run) gửi việc qua Pipe: đường đi, tham số, T base, q0 / trạng thái tiếp quản; nhận về
(code, reason, q_last, rec). Hỏng trước khi nhận việc -> cha chạy lại trong tiến trình như cũ; hỏng giữa chừng ->
CONTROL_FAILED (MCU tự dừng khi hết điểm / watchdog).
    ROBOT7DOF_ONLINE_PROC=0  tắt, chạy trong tiến trình như trước.
"""
from __future__ import annotations

import multiprocessing as mp
import os
import threading
import time
import traceback

READY_TIMEOUT_S = 40.0
REASK_S = 3.0             # s: câu hỏi cảnh không có trả lời lâu hơn mức này thì hỏi lại
SCENE_WAIT_S = 0.3        # s: đầu mỗi việc chờ cảnh mới lâu nhất ngần này (bình thường vài ms tới 50 ms); quá thì vừa né vừa chờ, không tiến dọc đường
URGENT_WAIT_S = 0.05      # s: như trên khi vật động đang tới (đã hỏi từ lúc bắt đầu dừng để chuyển giao, bình thường có rồi)
BEAT_S = 0.5              # s: đang chạy thì tiến trình con báo còn sống mỗi ngần này
BEAT_LOST = 25            # số lần chờ 0.2 s liên tiếp không có tin gì (5 s): coi tiến trình con đã treo


# ============================================================ phía tiến trình cha
class WorkerHandle:
    def __init__(self, use_sim_time=False, log=print):
        ctx = mp.get_context("spawn")
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_main, args=(child, {"use_sim_time": bool(use_sim_time)}), daemon=True,
                                name="online_ctrl")
        self.proc.start()
        child.close()
        self.log = log
        self.ready = False
        self.info = {}
        self._lock = threading.Lock()

    def wait_ready(self, timeout=READY_TIMEOUT_S):
        t_end = time.time() + timeout
        # KHÔNG dùng proc.is_alive(): trong tiến trình pick_place có thành phần thu dọn tiến trình con (waitpid) nên
        # is_alive() báo "đã thoát, mã 0" dù con vẫn chạy (gặp 17/12). Con chết thật -> đầu pipe đóng -> EOFError.
        while not self.ready and time.time() < t_end:
            try:
                has = self.conn.poll(0.1)
            except (EOFError, OSError):
                break
            if has:
                try:
                    kind, val = self.conn.recv()
                except (EOFError, OSError):
                    break
                if kind == "ready":
                    self.ready, self.info = True, val
                elif kind == "error":
                    self.log(f"  (tiến trình điều khiển riêng lỗi khi khởi động: {val})")
                    break
                elif kind == "log":
                    self.log(val)
        if not self.ready:
            self.log("  (tiến trình điều khiển riêng chưa sẵn sàng)")
        return self.ready

    def prepare(self):
        """Báo trước là sắp có việc (vật cản động tới gần, robot đang dừng để chuyển giao): tiến trình con đọc lại cảnh ngay từ bây giờ."""
        if self.ready and self._lock.acquire(blocking=False):
            try:
                self.conn.send(("prepare", None))
            except (BrokenPipeError, OSError):
                pass
            finally:
                self._lock.release()

    def run(self, job):
        """Chạy một đường. None: chưa bắt đầu được (cha tự chạy trong tiến trình)."""
        with self._lock:
            if not self.ready and not self.wait_ready():
                return None
            try:
                self.conn.send(("run", job))
            except (BrokenPipeError, OSError):
                return None
            mute = 0
            while True:
                try:
                    if not self.conn.poll(0.2):
                        mute += 1                            # đếm lần chờ, không so giờ: cả máy đứng hình (WSL) thì chỉ tính một lần
                        if mute > BEAT_LOST:                 # MCU đã tự dừng khi hết điểm; trước lượt 3 (31/12/2026) chương trình chờ mãi ở đây
                            self.proc.kill()
                            self.ready = False
                            return _failed(job, "tiến trình điều khiển riêng treo")
                        continue
                    mute = 0
                except (EOFError, OSError):
                    return _failed(job, "tiến trình điều khiển riêng dừng giữa chừng")
                try:
                    kind, val = self.conn.recv()
                except (EOFError, OSError):
                    return _failed(job, "mất liên lạc với tiến trình điều khiển riêng")
                if kind == "done":
                    return val
                if kind == "log":
                    self.log(val)
                elif kind == "error":
                    return _failed(job, f"tiến trình điều khiển riêng: {val}")

    def close(self):
        try:
            self.conn.send(("quit", None))
        except (BrokenPipeError, OSError):
            pass
        self.proc.join(1.0)
        if self.proc.is_alive():
            self.proc.terminate()


def _failed(job, reason):
    import numpy as np
    from moveit_msgs.msg import MoveItErrorCodes
    from robot7dof_bridge.online_exec import empty_rec
    return (MoveItErrorCodes.CONTROL_FAILED, reason, np.asarray(job["q0"], float),
            empty_rec(job.get("what", ""), MoveItErrorCodes.CONTROL_FAILED, reason, job.get("qt", 0.0)))


# ============================================================ phía tiến trình con
class _Runtime:
    """Môi trường chạy của control_loop trong tiến trình con (xem online_exec.control_loop)."""

    def __init__(self, node, ex):
        import rclpy
        from moveit_msgs.msg import PlanningScene
        from moveit_msgs.srv import GetPlanningScene
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        from robot7dof_bridge.dyn_obstacles import ObstacleStore

        self.rclpy = rclpy
        self.node, self.ex = node, ex
        self.store = ObstacleStore(stale_s=0.5, dynamic_only=True)
        self._state = None
        self.js = None
        self.qlog = os.environ.get("ROBOT7DOF_ONLINE_QLOG")
        self.qt = 0.0
        self.pub = node.create_publisher(JointState, "/robot/servo_cmd", 10)
        node.create_subscription(String, "/robot/servo_state", self._on_state, 10)
        node.create_subscription(String, "/obstacles/json", self._on_obs, 10)
        node.create_subscription(JointState, "joint_states", self._on_js, 10)
        node.create_subscription(PlanningScene, "/monitored_planning_scene", self._on_scene, 10)
        self.ps_cli = node.create_client(GetPlanningScene, "get_planning_scene")
        self._fut, self._t_fut, self.t_req = None, 0.0, 0.0      # câu hỏi đang chờ; lúc gửi nó; lúc gửi câu hỏi của cảnh ĐANG dùng
        self.n_load = 0
        self.conn, self._t_beat = None, 0.0                      # conn: chỉ có trong lúc chạy một việc
        # SceneMirror chỉ dùng để dựng mô hình robot + giữ geom/_sync_fingers; việc đọc cảnh làm KHÔNG chặn ở đây.
        node.wait = self.wait
        node.js = None
        node.joint_values = self.joint_values
        from robot7dof_bridge import geom
        from robot7dof_bridge.move_pose import ARM_JOINTS
        self.mir = geom.SceneMirror(node, ARM_JOINTS)

    # -------- ROS
    def wait(self, fut, timeout=10.0):
        self.rclpy.spin_until_future_complete(self.node, fut, executor=self.ex, timeout_sec=timeout)
        if not fut.done():
            raise TimeoutError("hết thời gian chờ dịch vụ")
        return fut.result()

    def _on_state(self, msg):
        import json
        try:
            self._state = json.loads(msg.data)
        except ValueError:
            pass

    def _on_obs(self, msg):
        import json
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.store.feed(data, self.now())              # tin hỏng: tiến trình chính in cảnh báo

    def _on_js(self, msg):
        self.js = msg
        self.node.js = msg

    def _on_scene(self, msg):
        m = getattr(self, "mir", None)                  # tin có thể tới khi SceneMirror còn đang dựng (executor quay
        if m is not None:                               # trong lúc chờ dịch vụ): bỏ qua, lần đọc đầu lấy cảnh mới nhất
            m.on_scene_msg(msg)

    def joint_values(self):
        js = self.js
        return dict(zip(js.name, js.position)) if js is not None else {}

    # -------- giao diện cho control_loop
    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def state(self):
        if self.conn is not None and time.time() - self._t_beat > BEAT_S:
            self._t_beat = time.time()
            self.conn.send(("beat", None))
        return self._state

    def reset_state(self):
        self._state = None

    def publish(self, q, seq, ack=None):
        from sensor_msgs.msg import JointState
        m = JointState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = str(seq)
        m.name = [f"joint{i}" for i in range(1, 8)]
        m.position = [float(x) for x in q]
        m.effort = [] if ack is None else [float(ack)]       # xem servo_guard
        self.pub.publish(m)

    def idle(self, sec):
        """Nhận tin trong phần thời gian còn lại của chu kỳ; đọc lại cảnh khi cần (không chặn)."""
        t_end = time.perf_counter() + sec
        while True:
            rem = t_end - time.perf_counter()
            if rem <= 0:
                break
            self.ex.spin_once(timeout_sec=rem)
            self._poll_scene()

    # -------- Planning Scene
    def _request(self):
        from moveit_msgs.msg import PlanningSceneComponents as C
        from moveit_msgs.srv import GetPlanningScene
        rq = GetPlanningScene.Request()
        rq.components.components = (C.WORLD_OBJECT_NAMES | C.WORLD_OBJECT_GEOMETRY | C.ROBOT_STATE
                                     | C.ROBOT_STATE_ATTACHED_OBJECTS | C.ALLOWED_COLLISION_MATRIX)
        self.mir.dirty = False
        self.mir.t_ask = self.mir.t_ask or time.time()
        self._t_fut = time.time()
        return self.ps_cli.call_async(rq)

    def _load(self, sc):
        with self.mir.lock:
            self.mir.geom.load_scene(sc)
        self.mir.t_load, self.mir.t_ask, self.n_load, self.t_req = time.time(), None, self.n_load + 1, self._t_fut

    def _poll_scene(self):
        m = self.mir
        if self._fut is not None:
            if self._fut.done():
                f, self._fut = self._fut, None
                try:
                    self._load(f.result().scene)
                except Exception:                                  # noqa: BLE001
                    m.dirty = True
            elif time.time() - self._t_fut > REASK_S:              # move_group chết rồi mở lại thì câu cũ không bao giờ có trả lời
                self._fut, m.dirty = None, True
            return
        if m.stale():
            self._fut = self._request()

    def refresh_now(self, timeout=3.0):
        """Đọc cảnh và CHỜ. Chỉ dùng lúc khởi động."""
        self._fut = None
        self._load(self.wait(self._request(), timeout).scene)

    def prepare(self):
        """Cha sắp giao việc (robot đang dừng để chuyển giao): hỏi cảnh ngay, không chờ."""
        self._fut = self._request()

    def ready_for(self, job):
        """Đầu mỗi việc cần cảnh được hỏi SAU lúc cha phát hiện vật cản / giao việc (cha có thể vừa gắn, tháo vật). MoveIt trả lời chậm hay treo thì
        không bỏ việc: coi như mất cảnh, control_loop giữ chỗ và vẫn né, có trả lời mới đi tiếp. Trước lượt 3 (31/12/2026) chờ 3 s rồi 3 s nữa rồi báo hỏng:
        MoveIt treo đúng lúc vật động tới thì robot đứng yên không né, chu trình hỏng (robot ảo, test/exp_standing.sh DELAY=0.9).
        Né tại chỗ (guard): không cần cảnh mới, không chờ."""
        if job.get("guard"):
            return
        need = job.get("t_det") or time.time()
        if self.t_req >= need:
            return
        if self._fut is None or self._t_fut < need:
            self._fut = self._request()
        try:
            sc = self.wait(self._fut, URGENT_WAIT_S if job.get("t_det") else SCENE_WAIT_S).scene
        except TimeoutError:
            self.mir.t_ask = min(self.mir.t_ask, time.time() - self.mir.LOST_S - 0.01)
            return
        self._fut = None
        self._load(sc)


def _main(conn, cfg):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    try:
        os.nice(-5)                                         # có quyền thì ưu tiên hơn tiến trình lập kế hoạch
    except OSError:
        pass
    try:
        rclpy.init()
        node = Node("online_ctrl", parameter_overrides=[Parameter("use_sim_time", value=cfg.get("use_sim_time", False))])
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        rt = None
        for k in range(3):                              # move_group có thể đang bận (máy tải nặng lúc pick_place khởi động)
            try:
                if rt is None:
                    rt = _Runtime(node, ex)
                rt.refresh_now(timeout=10.0)
                break
            except TimeoutError:
                if k == 2:
                    raise
                time.sleep(1.0)
        conn.send(("ready", {"pid": os.getpid(), "n_bodies": len(rt.mir.geom.bodies)
                             if hasattr(rt.mir.geom, "bodies") else None}))
    except Exception as e:                                      # noqa: BLE001
        try:
            conn.send(("error", f"{type(e).__name__}: {e}"))
        except (BrokenPipeError, OSError):
            pass
        return
    from robot7dof_bridge.online_exec import control_loop
    ppid = os.getppid()
    why = "rclpy dừng"
    while rclpy.ok():
        if os.getppid() != ppid:                            # cha đã chết
            why = "tiến trình cha đã thoát"
            break
        try:
            has = conn.poll(0)
        except (EOFError, OSError) as e:
            why = f"pipe đóng ({type(e).__name__})"
            break
        if not has:
            rt.idle(0.02)                                   # vẫn nhận tin: vật cản, trạng thái MCU, cảnh
            continue
        try:
            kind, job = conn.recv()
        except (EOFError, OSError):
            break
        if kind == "quit":
            why = "cha yêu cầu dừng"
            break
        if kind == "prepare":
            rt.prepare()
            continue
        if kind != "run":
            continue
        try:
            rt.ready_for(job)
            rt.conn, rt.t_det = conn, job.get("t_det")
            rt.qt = float(job.get("qt", 0.0))
            res = control_loop(rt, job["qs"], job["p"], job["exclude"], job["what"], job["d_plan"], job["timeout"],
                               job["start"], job["q0"], job["T"], job["secondary"], job["cam_prefix"], job.get("rail"), job.get("guard", False))
            rt.conn = None
            res[3]["where"] = f", tiến trình riêng (đọc cảnh {rt.n_load} lần)"
            conn.send(("done", res))
        except Exception as e:                                  # noqa: BLE001
            rt.conn = None
            try:
                conn.send(("error", f"{type(e).__name__}: {e}\n{traceback.format_exc(limit=4)}"))
            except (BrokenPipeError, OSError):
                break
    import sys
    print(f"[online_ctrl] thoát: {why}", file=sys.stderr, flush=True)
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:                                           # noqa: BLE001
        pass
