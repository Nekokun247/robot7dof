"""Kiểm hiệu chuẩn camera bằng chính động tác gắp: robot tới tâm marker (camera đo), kẹp vật đứng ở đó rồi nhả.
Dùng qua  ros2 run robot7dof_vision verify_calib --ros-args -p mode:=grip

Hai ngón song song chỉ đẩy vật về giữa theo HƯỚNG KẸP, nên kẹp hai lần vuông góc (kẹp dọc y rồi dọc x). Sau đó tâm vật = tâm kẹp
(TCP) theo cả hai trục. Người dùng đặt vật đúng tâm marker trước khi kẹp, và đo vật bị đẩy lệch khỏi tâm bao nhiêu (d):
    tâm marker trong hệ robot = TCP (động học thuận) − d;   sai số = tâm marker theo robot − tâm marker theo camera."""
import math
import signal
import threading
from types import SimpleNamespace

import numpy as np

OBJ = "calib_box"
AXES = ((0.0, 1, "y"), (90.0, 0, "x"))      # (yaw kẹp °, trục world mà hai ngón đóng dọc theo, tên)
H_MIN, H_MAX, W_MIN, W_MAX = 20.0, 200.0, 18.0, 36.0
FINGER_V = 0.02                              # m/s: tốc độ đỉnh mỗi ngón khi gửi thẳng quỹ đạo kẹp
TIP_ABOVE_BOARD = 10.0                       # mm: đầu ngón luôn cách mặt ván ít nhất chừng này


def check_object(h, w):
    """None nếu gắp được, ngược lại là lý do."""
    if not (math.isfinite(h) and math.isfinite(w)):
        return "chiều cao và bề rộng phải là số"
    if not H_MIN <= h <= H_MAX:
        return f"chiều cao {h:g} mm ngoài khoảng {H_MIN:g}..{H_MAX:g} mm"
    if not W_MIN <= w <= W_MAX:
        return f"bề rộng {w:g} mm ngoài khoảng {W_MIN:g}..{W_MAX:g} mm (khe kẹp mở 50 mm; vật phải hẹp hơn marker)"
    return None


def grasp_z(h, depth=25.0):
    """Độ cao TCP (đầu ngón) khi kẹp vật cao h đứng trên ván: sâu `depth` dưới mặt trên, không gần ván hơn TIP_ABOVE_BOARD."""
    return h - min(depth, h - TIP_ABOVE_BOARD)


def marker_error(tcp_by_axis, shift, cam_xy):
    """Sai số (x, y) = tâm marker theo robot − theo camera (mm); trục chưa kẹp được là nan.
    tcp_by_axis: {0: x của TCP ở lần kẹp dọc x, 1: y của TCP ở lần kẹp dọc y}; shift: vật bị đẩy khỏi tâm marker (dx, dy)."""
    return np.array([tcp_by_axis[k] - shift[k] - cam_xy[k] if k in tcp_by_axis else math.nan for k in (0, 1)])


def common_offset(errs):
    """(lệch chung x y, RMS còn lại sau khi trừ lệch chung) của nhiều marker; bỏ qua nan. Cần >= 2 giá trị mỗi trục."""
    E = np.array(errs, float).reshape(-1, 2)
    if len(E) == 0 or np.any(np.sum(np.isfinite(E), axis=0) < 2):
        return None, None
    m = np.nanmean(E, axis=0)
    return m, float(math.sqrt(np.nanmean((E - m) ** 2) * 2.0))


class GripSession:
    """Mở MoveIt + kẹp dùng lại nguyên các bước của pick_place (kiểm va chạm, CBF-QP, gắn vật vào tay, giám sát vật cản camera)."""

    def __init__(self, speed=0.3, speed_slow=0.1):
        import os

        from .move_pose import MovePose, make_executor
        from .pick_place import DEF_PICK, PickPlace, TaskPublisher, build_parser, configure_planner
        from .scene import SceneClient
        self.mp, self.sc = MovePose("verify_grip"), SceneClient("verify_grip_scene")
        self.ex = make_executor()
        self.ex.add_node(self.mp)
        self.ex.add_node(self.sc)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        self.pp = PickPlace(self.mp, self.sc, {"pick": {**DEF_PICK, "speed": speed, "speed_slow": speed_slow}}, False)
        self.pp.timer.path = os.devnull                    # không ghi vào lịch sử thời gian chu trình của pick_place
        configure_planner(self.mp, self.pp, build_parser().parse_args(["--no-prefetch"]))
        # /task/state: báo obstacle_detector rằng vật thử đã có trong Planning Scene, khỏi dựng khối vật cản đè lên nó
        self.task_pub = TaskPublisher(self.mp, self.pp)
        self.held = False

    def _spin(self):
        import rclpy
        try:
            self.ex.spin()
        except rclpy.executors.ExternalShutdownException:
            pass

    def start(self):
        """Nối tới robot. Trả về chuỗi lỗi nếu robot chưa sẵn sàng."""
        self.mp.current_state()
        self.mp.resume()
        bad = self.mp.robot_problem()
        if not bad:
            self.pp.vision.setup(self.mp, "auto", 3.0)
        return bad

    def _put_object(self, xy, h, w):
        from .scene import make_object
        from .target_vision import load_scene_preserve
        co = make_object(OBJ, "box", [w, w, h], [xy[0], xy[1], h / 2.0])
        load_scene_preserve(self.sc, [co], ("cam_obs_",))
        self.mp.scene_changed()
        return co

    def clear(self):
        """Gỡ vật thử khỏi Planning Scene (kể cả khi đang gắn ở tay) và thôi báo nó là vật đã biết."""
        from .target_vision import remove_from_scene
        self.pp.target_box = self.pp.held_size = None
        self.pp._ghost_anchor, self.pp._ghost_ids, self.pp.excl = None, (), ()
        if OBJ in self.sc.attached_objects():
            self.sc.detach(OBJ)
        remove_from_scene(self.sc, OBJ)
        self.mp.scene_changed()

    def _only(self, base, c, size):
        """Vật được phép chạm: `base` + mảnh cam_obs_* là bóng của chính vật thử."""
        self.pp._ghost_ids = self.pp.target_ghost_obstacles(c, size)
        self.pp.excl = (base,) + self.pp._ghost_ids

    def _gripper(self, mm):
        """Đóng / mở kẹp. Khi không dùng YOLO, camera dựng một khối cam_obs_* đúng chỗ vật thử (kiểm bằng target_ghost_obstacles);
        MoveIt coi ngón kẹp đang ở trong khối đó là va chạm nên từ chối cả đóng lẫn mở. Lúc này tay đứng yên, chỉ hai ngón trượt
        quanh vật, nên gửi thẳng quỹ đạo của kẹp."""
        from .pick_place import FINGER, FINGER_MAX_MM, FINGER_MIN_MM
        if not self.pp._refresh_excl_with_ghosts() and not self.pp._ghost_ids:
            self.pp.gripper(mm)
            return
        from moveit_msgs.action import ExecuteTrajectory
        from rclpy.duration import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        q0 = float(self.mp.joint_values()[FINGER])
        q1 = max(FINGER_MIN_MM, min(mm, FINGER_MAX_MM)) / 1000.0
        T = max(0.6, 1.875 * abs(q1 - q0) / FINGER_V)
        g = ExecuteTrajectory.Goal()
        jt = g.trajectory.joint_trajectory
        jt.joint_names = [FINGER]
        for u in np.linspace(0.0, 1.0, 16):
            pt = JointTrajectoryPoint()
            pt.positions = [float(q0 + (q1 - q0) * (10 * u**3 - 15 * u**4 + 6 * u**5))]
            pt.velocities = [float((q1 - q0) * (30 * u**2 - 60 * u**3 + 30 * u**4) / T)]
            pt.time_from_start = Duration(seconds=float(u * T)).to_msg()
            jt.points.append(pt)
        self.pp.check(self.mp.execute(g, T), f"gripper {mm:.1f} mm")

    def blockers(self, xy, h, w, wait_s=4.0):
        """Khối vật cản camera nằm đè chỗ vật thử mà KHÔNG phải bóng của chính nó (tay người, vật khác sát cạnh). Chờ tối đa wait_s."""
        import time
        c, size = np.array([xy[0], xy[1], h / 2.0]), (w, w, h)
        t_end = time.time() + wait_s
        while True:
            bad = set(self.pp._cam_boxes_over(c, size, 0.0)) - set(self.pp.target_ghost_obstacles(c, size))
            if not bad or time.time() > t_end:
                return sorted(bad)
            time.sleep(0.2)

    def _open_and_leave(self, c, size, w):
        from .pick_place import RELEASE_MM
        pp, P = self.pp, self.pp.p
        pp.say("nhả vật", "release")
        self._gripper(min(P["open"], w / 2.0 + RELEASE_MM))
        if self.held:
            self.sc.detach(OBJ)
            self.held = False
            self.mp.scene_changed()
        pp.set_target(c, size)
        self._only(OBJ, c, size)
        pp.say(f"rút thẳng lên {P['approach']} mm", "retreat")
        pp.straight([0.0, 0.0, P["approach"]], P["speed_slow"], min_mm=P["min_lift"])

    def _grip_once(self, co, xy, h, w, yaw):
        """Tới, hạ, kẹp, đọc TCP, nhả, rút lên. Trả về TCP (mm, world) lúc đang kẹp."""
        from .move_pose import rpy_to_mat
        from .pick_place import FRAME
        from .pick_safety import Fail, Stopped
        pp, P = self.pp, self.pp.p
        c, size = np.array([xy[0], xy[1], h / 2.0]), (w, w, h)
        dn = np.array([xy[0], xy[1], grasp_z(h, P["grasp_depth"])])
        up = np.array([xy[0], xy[1], h + P["approach"]])
        cands = [(f"tay thẳng đứng, yaw {yaw + f:.0f}°", rpy_to_mat(math.pi, 0.0, math.radians(yaw + f)), up, dn, w)
                 for f in (0.0, 180.0)]
        pp._ghost_anchor = (c, size, 0.0)
        self._only(OBJ, c, size)
        pp.say("mở gripper, tới phía trên vật", "approach")
        pp.gripper(P["open"])
        _, p_up, p_dn, _ = pp.access(cands, P["speed"], "vật")
        pp._refresh_excl_with_ghosts()
        pp.say("hạ thẳng xuống vật", "descend")
        try:
            pp.straight(p_dn - p_up, P["speed_slow"])
            pp.attach_held(OBJ, co, c, 0.0)
            self.held, pp.held_size = True, [float(v) for v in size]
            self._only(f"{OBJ}:base_link", c, size)
            pp.say("đóng gripper", "close")
            self._gripper(max(5.0, w / 2.0 - P["squeeze"]))
            self.mp.wait_reached(None, timeout=2.0)
            p, _ = self.mp.pose(FRAME)
        except Stopped:
            raise
        except Fail as e:
            print(f"    {e}\n    -> mở kẹp và rút tay lên")
            self._open_and_leave(c, size, w)
            raise
        self._open_and_leave(c, size, w)
        return np.asarray(p, float) * 1000.0

    def grip_marker(self, xy, h, w, log=print):
        """Kẹp vật ở xy hai lần vuông góc. Trả về {trục: tọa độ TCP lúc kẹp}; trục không tới được thì thiếu.
        Bị ngắt (Ctrl+C, Stopped) thì KHÔNG dọn dẹp ở đây: phải dừng robot trước, run() lo."""
        from .pick_safety import Fail, Stopped
        out = {}
        c, size = np.array([xy[0], xy[1], h / 2.0]), (w, w, h)
        self.pp.timer.begin(OBJ, self.pp.mode_key(), learn=False, task="verify_calib")
        self.pp.set_target(c, size)
        co = self._put_object(xy, h, w)
        for yaw, k, name in AXES:
            log(f"\n    == kẹp dọc trục {name}")
            try:
                p = self._grip_once(co, xy, h, w, yaw)
            except Stopped:
                raise
            except Fail as e:
                log(f"    không kẹp được dọc trục {name}: {e}")
                if self.low(h):                            # tay còn ở sát vật: không tự chạy tiếp
                    raise
                continue
            out[k] = float(p[k])
            log(f"    TCP lúc kẹp: ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm")
        self.pp.timer.end(bool(out))
        return out

    def low(self, h):
        """Đầu ngón còn thấp hơn mặt trên vật + 20 mm."""
        from .pick_place import FRAME
        p, _ = self.mp.pose(FRAME)
        return float(p[2]) * 1000.0 < h + 20.0

    def home(self):
        if np.max(np.abs(self.mp.arm_q())) < math.radians(1.0):
            return
        self.pp.say("về home", "home")
        self.pp.check(self.pp.go_retry([0.0] * 7, self.pp.p["speed"]), "về home")

    def halt(self):
        try:
            return bool(self.mp.halt())
        except (RuntimeError, TimeoutError, KeyboardInterrupt):
            return False

    def close(self):
        self.task_pub.close()
        self.ex.shutdown()
        self.th.join(timeout=2.0)
        self.mp.destroy_node()
        self.sc.destroy_node()


def ask_numbers(prompt, n, default=None, ask=input):
    """Hỏi n số; Enter trống = default; 's' = None (bỏ qua). Gõ sai thì hỏi lại."""
    while True:
        s = ask(prompt).strip().lower()
        if s == "s":
            return None
        if not s and default is not None:
            return tuple(default)
        try:
            v = tuple(float(t) for t in s.replace(",", " ").split())
        except ValueError:
            v = ()
        if len(v) == n and all(math.isfinite(t) for t in v):
            return v
        print(f"    cần {n} số, dùng dấu chấm cho phần thập phân (ví dụ: {' '.join(['1.5'] * n)})")


def run(marks, width=30.0, session=None, ask=input):
    """marks: {id: (x, y) tâm marker do camera đo, mm world}. Trả về [SimpleNamespace(id, cam, tcp, shift, err)]."""
    from .pick_safety import Fail, Stopped
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    s = session or GripSession()
    out, touched = [], False
    try:
        bad = s.start()
        if bad:
            print(f"DỪNG: {bad}")
            return out
        print("\nVật thử: hộp vuông hoặc trụ đứng, đáy phẳng, HẸP hơn marker để còn thấy viền marker quanh đáy vật.")
        while True:
            h = ask_numbers("  chiều cao vật (mm): ", 1, ask=ask)
            w = ask_numbers(f"  bề rộng vật (mm, Enter = {width:g}): ", 1, (width,), ask=ask)
            if h is None or w is None:
                return out
            h, w = h[0], w[0]
            why = check_object(h, w)
            if why is None:
                break
            print(f"  {why}")
        print(f"  TCP sẽ kẹp ở z = {grasp_z(h):.0f} mm, sâu {h - grasp_z(h):.0f} mm dưới mặt trên vật.")
        for i, xy in sorted(marks.items()):
            print(f"\n--- marker id {i}: camera đo tâm ở ({xy[0]:.1f}, {xy[1]:.1f}) mm")
            if ask("    đặt vật ĐÚNG TÂM marker, cạnh vật song song mép ván, RÚT TAY RA rồi Enter (robot sẽ chạy), 's' = bỏ qua: "
                   ).strip().lower() == "s":
                continue
            skip = False
            while s.blockers(xy, h, w):
                if ask("    camera thấy vật cản khác đè lên chỗ này (tay, hoặc vật sát cạnh). Dọn ra rồi Enter, 's' = bỏ qua: "
                       ).strip().lower() == "s":
                    skip = True
                    break
            if skip:
                continue
            touched = True
            try:
                tcp = s.grip_marker(xy, h, w)
            except Stopped:
                raise
            except Fail as e:
                print(f"    DỪNG: {e}\n    tay còn ở sát vật nên không tự chạy tiếp: đưa tay lên bằng lệnh move_pose hoặc jog")
                break
            stuck = ""
            try:
                s.home()                                   # về home rồi mới mời người đo: không đưa tay xuống dưới cánh tay robot
            except Stopped:
                raise
            except Fail as e:
                stuck = str(e)
                print(f"    không về home được: {e}. Robot đứng yên phía trên vật, cẩn thận khi đưa tay vào đo.")
            s.clear()
            touched = False
            if not tcp:
                print("    không kẹp được ở marker này (lý do ở trên; thường là ngoài tầm với khi tay thẳng đứng), bỏ qua")
                if stuck:
                    break
                continue
            d = ask_numbers("    vật bị đẩy lệch khỏi tâm marker bao nhiêu? nhập 'dx dy' (mm; +x, +y: chiều số trên "
                            "thước tăng), Enter = 0 0, 's' = bỏ qua: ", 2, (0.0, 0.0), ask=ask)
            if d is None:
                if stuck:
                    break
                continue
            e = marker_error(tcp, d, xy)
            out.append(SimpleNamespace(id=i, cam=tuple(xy), tcp=tcp, shift=d, err=e))
            print("    robot − camera: " + "  ".join(
                f"d{n} = {v:+.1f} mm" if math.isfinite(v) else f"d{n}: không đo được" for n, v in zip("xy", e)))
            if stuck:
                break
        return out
    except Stopped as e:
        print(f"\nDỪNG: {e}")
        return out
    except Fail as e:
        print(f"\nDỪNG: {e}")
        return out
    except (RuntimeError, TimeoutError) as e:              # mất liên lạc với move_group: không chắc robot đã đứng
        ok = touched and s.halt()
        print(f"\nDỪNG: {e}" + (" (đã gửi lệnh dừng robot)" if ok else ""))
        return out
    except KeyboardInterrupt:
        ok = s.halt()
        print("\nDỪNG: người dùng huỷ" + (", robot dừng tại chỗ" if ok else
              ". CẢNH BÁO: không gửi được lệnh dừng, robot có thể còn chạy"))
        return out
    finally:
        try:
            if touched:                                    # chỉ tới đây khi bị ngắt giữa chừng, robot đã được lệnh dừng
                if getattr(s, "held", False):
                    print("  lưu ý: vật thử có thể còn đang bị kẹp, đỡ vật trước khi mở kẹp")
                s.clear()
        except (Fail, RuntimeError, TimeoutError, KeyboardInterrupt) as e:
            print(f"  chưa gỡ được vật thử khỏi Planning Scene ({e}); chạy `ros2 run robot7dof_bridge scene clear`")
        if session is None:
            s.close()
