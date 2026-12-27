"""Kiểm hiệu chuẩn camera bằng động tác tiếp cận: robot đưa kẹp MỞ xuống quanh vật đứng ở tâm marker (camera đo) rồi đứng yên, KHÔNG kẹp.
Dùng qua  ros2 run robot7dof_vision verify_calib --ros-args -p mode:=approach

Người dùng đặt vật đúng tâm marker. Robot dừng với TCP ở tọa độ camera báo; hai ngón cách đều TCP, nên khe hở hai bên vật cho biết vật lệch
khỏi TCP bao nhiêu theo hướng ngón mở:  vật − TCP = (khe phía số nhỏ − khe phía số lớn) / 2.
Làm hai lần vuông góc (ngón mở dọc y rồi dọc x). Khi đó
    tâm marker theo robot = TCP (động học thuận) + (vật − TCP);   sai số = tâm marker theo robot − tâm marker theo camera."""
import math
import signal
import threading
from types import SimpleNamespace

import numpy as np

OBJ = "calib_box"
AXES = ((0.0, 1, "y"), (90.0, 0, "x"))      # (yaw tay °, trục world mà hai ngón mở dọc theo, tên)
H_MIN, H_MAX, W_MIN, W_MAX = 20.0, 200.0, 18.0, 36.0
GAP_OPEN = 50.0                              # mm: khe giữa hai ngón khi mở (pick.open 25 mm mỗi ngón)
LOOK_MM = 10.0                               # mm: điểm dừng cho người nhìn, đầu ngón cao hơn mặt trên vật chừng này
J1_SWEEP = 1.5                               # °: quãng lấy rơ ở mode j1 (khe đo được trên robot thật: 0.3-0.9°)
TOUCH = 0.5                                  # mm: khe nhỏ hơn mức này coi như ngón đã chạm vật
TIP_ABOVE_BOARD = 10.0                       # mm: đầu ngón luôn cách mặt ván ít nhất chừng này


def check_object(h, w):
    """None nếu dùng được, ngược lại là lý do."""
    if not (math.isfinite(h) and math.isfinite(w)):
        return "chiều cao và bề rộng phải là số"
    if not H_MIN <= h <= H_MAX:
        return f"chiều cao {h:g} mm ngoài khoảng {H_MIN:g}..{H_MAX:g} mm"
    if not W_MIN <= w <= W_MAX:
        return f"bề rộng {w:g} mm ngoài khoảng {W_MIN:g}..{W_MAX:g} mm (khe kẹp mở 50 mm; vật phải hẹp hơn marker)"
    return None


def grasp_z(h, depth=25.0):
    """Độ cao TCP (đầu ngón) khi dừng quanh vật cao h đứng trên ván: sâu `depth` dưới mặt trên, không gần ván hơn TIP_ABOVE_BOARD."""
    return h - min(depth, h - TIP_ABOVE_BOARD)


def object_offset(gap_lo, gap_hi):
    """Vật lệch khỏi TCP (mm, dọc hướng ngón mở) từ khe ngón - vật phía số nhỏ và phía số lớn."""
    return (gap_lo - gap_hi) / 2.0


def marker_error(tcp, offset, cam_xy):
    """Sai số (x, y) = tâm marker theo robot − theo camera (mm). tcp, offset: {trục: mm}; trục chưa đo được là nan."""
    return np.array([tcp[k] + offset[k] - cam_xy[k] if k in tcp and k in offset else math.nan for k in (0, 1)])


def common_offset(errs):
    """(lệch chung x y, RMS còn lại sau khi trừ lệch chung) của nhiều marker; bỏ qua nan. Cần >= 2 giá trị mỗi trục."""
    E = np.array(errs, float).reshape(-1, 2)
    if len(E) == 0 or np.any(np.sum(np.isfinite(E), axis=0) < 2):
        return None, None
    m = np.nanmean(E, axis=0)
    return m, float(math.sqrt(np.nanmean((E - m) ** 2) * 2.0))


class ApproachSession:
    """Dùng lại các bước tiếp cận của pick_place (kiểm va chạm, CBF-QP, giám sát vật cản camera), không có bước kẹp."""

    def __init__(self, speed=0.3, speed_slow=0.1, j1_takeup=None, yaws=None):
        """yaws: {'x': yaw, 'y': yaw} (°) ép hướng kẹp của từng lượt đo; không nêu thì tự chọn một trong hai hướng ngược nhau 180°."""
        import os

        from .move_pose import MovePose, make_executor
        from .pick_place import DEF_PICK, PickPlace, TaskPublisher, build_parser, configure_planner
        from .scene import SceneClient
        self.yaws = dict(yaws or {})
        self.mp, self.sc = MovePose("verify_approach"), SceneClient("verify_approach_scene")
        self.ex = make_executor()
        self.ex.add_node(self.mp)
        self.ex.add_node(self.sc)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        self.pp = PickPlace(self.mp, self.sc, {"pick": {**DEF_PICK, "speed": speed, "speed_slow": speed_slow}}, False)
        self.pp.timer.path = os.devnull                    # không ghi vào lịch sử thời gian chu trình của pick_place
        configure_planner(self.mp, self.pp, build_parser().parse_args(
            ["--no-prefetch"] + ([] if j1_takeup is None else [f"--j1-takeup={j1_takeup}"])))
        # /task/state: báo obstacle_detector rằng vật thử đã có trong Planning Scene, khỏi dựng khối vật cản đè lên nó
        self.task_pub = TaskPublisher(self.mp, self.pp)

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
        """Gỡ vật thử khỏi Planning Scene và thôi báo nó là vật đã biết."""
        from .target_vision import remove_from_scene
        self.pp.target_box = None
        self.pp._ghost_anchor, self.pp._ghost_ids, self.pp.excl = None, (), ()
        remove_from_scene(self.sc, OBJ)
        self.mp.scene_changed()

    def _allow_object(self, c, size):
        """Vật được phép tới sát: vật thử + mảnh cam_obs_* là bóng của chính nó."""
        self.pp._ghost_ids = self.pp.target_ghost_obstacles(c, size)
        self.pp.excl = (OBJ,) + self.pp._ghost_ids

    def blockers(self, xy, h, w, wait_s=4.0):
        """Khối vật cản camera nằm đè chỗ vật thử mà KHÔNG phải bóng của chính nó (tay người, vật khác sát cạnh; khối cao hơn
        vật nhiều cũng tính là tay người). Chờ tối đa wait_s."""
        import time
        c, size = np.array([xy[0], xy[1], h / 2.0]), (w, w, h)
        t_end = time.time() + wait_s
        while True:
            self.pp._ghost_anchor = (c, size, 0.0)
            bad = set(self.pp._cam_boxes_over(c, size, 0.0)) - set(self.pp.low_ghosts(self.pp.target_ghost_obstacles(c, size)))
            if not bad or time.time() > t_end:
                return sorted(bad)
            time.sleep(0.2)

    def _leave(self, c, size, ask):
        """Rút thẳng lên. Vừa có tay người đo ở đó nên khối vật cản của tay có thể chưa tan: bị chặn thì hỏi rồi thử lại."""
        from .pick_safety import Fail, Stopped
        pp, P = self.pp, self.pp.p
        while True:
            self.blockers(c[:2], size[2], size[0])                       # chờ camera thấy tay đã rút ra
            self._allow_object(c, size)
            try:
                pp.say(f"rút thẳng lên {P['approach']} mm", "retreat")
                pp.straight([0.0, 0.0, P["approach"]], P["speed_slow"], min_mm=P["min_lift"])
                return
            except Stopped:
                raise
            except Fail as e:
                print(f"    chưa rút lên được: {e}")
                if ask("    rút tay và dụng cụ đo ra xa rồi Enter để thử lại, 's' = dừng: ").strip().lower() == "s":
                    raise

    def _split(self, path, z_mm):
        """Cắt đường khớp ở điểm đầu tiên có TCP thấp hơn z_mm. Trả về ((đoạn trên, đoạn dưới), TCP tại chỗ cắt, mm world)."""
        from . import kin
        from .pick_place import FRAME
        Tw = np.linalg.inv(self.mp.T_base(FRAME))
        P = [(Tw @ kin.fk(q))[:3, 3] * 1000.0 for q in path]
        i = next((i for i, p in enumerate(P) if p[2] <= z_mm), len(P) - 1)
        i = min(max(i, 1), len(P) - 2)
        return (list(path[:i + 1]), list(path[i:])), P[i]

    def _approach_once(self, xy, h, w, yaw, measure, ask, only=None):
        """Mở kẹp, tới phía trên, hạ xuống quanh vật, đứng yên chờ measure() rồi rút lên. Trả về (TCP mm world lúc dừng, kết quả đo)."""
        from .move_pose import rpy_to_mat
        from .pick_place import FRAME
        from .pick_safety import Fail, Stopped
        pp, P = self.pp, self.pp.p
        c, size = np.array([xy[0], xy[1], h / 2.0]), (w, w, h)
        dn = np.array([xy[0], xy[1], grasp_z(h, P["grasp_depth"])])
        up = np.array([xy[0], xy[1], h + P["approach"]])
        cands = [(f"tay thẳng đứng, yaw {a:.0f}°", rpy_to_mat(math.pi, 0.0, math.radians(a)), up, dn, w)
                 for a in ((yaw, yaw + 180.0) if only is None else (only,))]
        pp._ghost_anchor = (c, size, 0.0)
        self._allow_object(c, size)
        pp.say("mở gripper, tới phía trên vật", "approach")
        pp.gripper(P["open"])
        _, p_up, p_dn, _ = pp.access(cands, P["speed"], "vật")
        pp._refresh_excl_with_ghosts()
        # access() đã lập sẵn đường hạ LIỀN tới đáy (gồm quãng lấy rơ J1, J1 khoá khi hạ, đúng như lúc gắp): cắt đôi ở điểm nhìn
        info, (above, below), look = pp.approach_info, *self._split(pp.approach_path, h + LOOK_MM)
        goal = pp.approach_goal
        pp.approach_path, pp.approach_goal = above, (look / 1000.0, goal[1])
        pp.say(f"hạ tới điểm dừng, đầu ngón cao hơn mặt trên vật {LOOK_MM:.0f} mm", "descend")
        try:
            pp.straight(look - p_up, P["speed_slow"], precise=True)
            self.mp.wait_reached(None, timeout=2.0)
            if ask("    robot ĐỨNG YÊN phía trên vật. Nhìn từ hai phía: hai ngón có nằm HẲN ra ngoài hai bên vật không? "
                   "Có = Enter (hạ tiếp, không kẹp), không = 's' (rút lên): ").strip().lower() == "s":
                print("    không hạ xuống. Camera và robot có thể đang lệch nhiều, hoặc vật chưa đúng tâm marker")
                self._leave(c, size, ask)
                return look, None
            pp._refresh_excl_with_ghosts()
            pp.say("hạ thẳng xuống quanh vật, không kẹp", "descend")
            pp.approach_path, pp.approach_info, pp.approach_goal = below, info, goal
            pp.straight(p_dn - look, P["speed_slow"], precise=True)
        except Stopped:
            raise
        except Fail as e:
            print(f"    {e}")
            if self.low(h):
                self._leave(c, size, ask)
            raise
        self.mp.wait_reached(None, timeout=2.0)
        p = np.asarray(self.mp.pose(FRAME)[0], float) * 1000.0
        print(f"    TCP đang đứng ở ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm")
        got = measure()
        self._leave(c, size, ask)
        return p, got

    def clear_above(self, xy, h, w, ask):
        """Chờ camera thấy tay người đã rút khỏi vật; quá 4 s thì in khối đang chặn và hỏi. False = người dùng bỏ qua."""
        while True:
            bad = self.blockers(xy, h, w)
            if not bad:
                return True
            for o in bad:
                d = self._box_text(o)
                if d:
                    print(f"    {o}: {d}")
            if ask("    camera thấy vật cản khác đè lên chỗ này (tay, hoặc vật sát cạnh). Dọn ra rồi Enter, 's' = bỏ qua: "
                   ).strip().lower() == "s":
                return False

    def _retry_near_boxes(self, xy, h, fn, tries=3, wait_s=3.0, near_mm=150.0):
        """fn() hỏng vì không có nghiệm IK trong khi camera còn thấy vật gì đó sát chỗ gắp (thường là tay người vừa rút): in ra, chờ, thử lại.
        Lúc này robot chưa hạ xuống nên thử lại là an toàn."""
        import time
        from .pick_safety import Fail, Stopped
        from .scene import obj_pose_mm
        for n in range(tries):
            try:
                return fn()
            except Stopped:
                raise
            except Fail as e:
                if n == tries - 1 or "không có nghiệm IK" not in str(e) or self.low(h):
                    raise
                near = [k for k, o in self.sc.world_objects().items() if k.startswith("cam_obs_") and o.primitives
                        and math.hypot(*(obj_pose_mm(o)[0][:2] - np.asarray(xy, float)[:2])) < near_mm]
                if not near:
                    raise
                print("    chưa có chỗ vào vì camera thấy vật cản sát vật thử:")
                for o in near:
                    print(f"      {o}: {self._box_text(o)}")
                print(f"    chờ {wait_s:.0f} s rồi thử lại (lần {n + 2}/{tries})")
                time.sleep(wait_s)

    def _box_text(self, oid):
        from .scene import obj_pose_mm
        co = self.sc.world_objects().get(oid)
        if co is None or not co.primitives:
            return ""
        c, d = obj_pose_mm(co)[0], [v * 1000.0 for v in co.primitives[0].dimensions]
        return f"tâm ({c[0]:.0f}, {c[1]:.0f}) mm, rộng {d[0]:.0f} x {d[1]:.0f}, mặt trên cao {c[2] + d[2] / 2:.0f} mm"

    def j1_marker(self, xy, h, w, measure, ask=input, log=print, repeats=2):
        """Đo riêng J1: cùng một tư thế đích, cùng một vật không dời, vào đích xen kẽ chiều dương / âm của J1. measure(trục, tên) như
        approach_marker. Trả về SimpleNamespace(axis, lever_mm, rows=[(dấu, vật − TCP mm)])."""
        from .move_pose import rpy_to_mat
        from .pick_place import FRAME
        from .pick_const import J1
        from .pick_safety import Fail, Stopped
        pp, P = self.pp, self.pp.p
        base = np.linalg.inv(self.mp.T_base(FRAME))[:2, 3] * 1000.0
        t = np.array([-(xy[1] - base[1]), xy[0] - base[0]])            # mm đầu công cụ dời cho 1 rad của J1
        k = int(np.argmax(np.abs(t)))
        yaw, _, name = next(a for a in AXES if a[1] == k)
        c, size = np.array([xy[0], xy[1], h / 2.0]), (w, w, h)
        dn, up = np.array([xy[0], xy[1], grasp_z(h, P["grasp_depth"])]), np.array([xy[0], xy[1], h + P["approach"]])
        out = SimpleNamespace(axis=k, lever_mm=float(t[k]), rows=[])
        pp.timer.begin(OBJ, pp.mode_key(), learn=False, task="verify_calib")
        pp.set_target(c, size)
        self._put_object(xy, h, w)
        pp._ghost_anchor = (c, size, 0.0)
        self._allow_object(c, size)
        pp.p["j1_takeup"] = J1_SWEEP
        pp.say(f"mở gripper, tới phía trên vật (hai ngón nằm dọc trục {name})", "approach")
        pp.gripper(P["open"])
        cands = [(f"tay thẳng đứng, yaw {yaw + f:.0f}°", rpy_to_mat(math.pi, 0.0, math.radians(yaw + f)), up, dn, w) for f in (0.0, 180.0)]
        pp.access(cands, P["speed"], "vật")
        path, goal = [np.asarray(q, float) for q in pp.approach_path], pp.approach_goal
        line = [q for q in path if abs(q[J1] - path[-1][J1]) < 1e-9]    # đoạn hạ với J1 khoá, dùng lại cho mọi lần
        if abs(path[-1][J1] - path[0][J1] - pp.j1_step()) > 1e-6 or len(line) < 3:
            raise Fail("không khoá được J1 khi hạ ở chỗ này: chọn marker khác")
        for i in range(2 * repeats):
            sgn = 1 if i % 2 == 0 else -1
            pp.p["j1_takeup"] = sgn * J1_SWEEP
            sweep = pp.j1_sweep(line[0], pp.j1_step())
            log(f"\n    == lần {i + 1}/{2 * repeats}: J1 vào đích theo chiều {'dương' if sgn > 0 else 'âm'}")
            if i and not self.clear_above(xy, h, w, ask):
                break
            self._allow_object(c, size)
            if not pp.j1_sweep_ok(sweep, pp.excl):
                raise Fail("không đủ chỗ quay lấy rơ J1 ở chỗ này: chọn marker khác")
            if i:
                pp.say("tới đầu quãng lấy rơ J1", "approach")
                pp.check(pp.go_retry(sweep[0], P["speed"]), "tới đầu quãng lấy rơ")
            down = sweep[:-1] + line
            try:
                if i == 0:                                           # chỉ lần đầu cần người nhìn: các lần sau cùng đích
                    (down, below), look = self._split(down, h + LOOK_MM)
                    pp.approach_path, pp.approach_info, pp.approach_goal = down, None, (look / 1000.0, goal[1])
                    pp.straight(look - up, P["speed_slow"], precise=True)
                    self.mp.wait_reached(None, timeout=2.0)
                    if ask("    robot ĐỨNG YÊN phía trên vật. Hai ngón có nằm HẲN ra ngoài hai bên vật không? "
                           "Có = Enter (hạ tiếp, không kẹp), không = 's' (rút lên): ").strip().lower() == "s":
                        self._leave(c, size, ask)
                        break
                    down = below
                pp.approach_path, pp.approach_info, pp.approach_goal = down, None, goal
                pp.straight(dn - up, P["speed_slow"], precise=True)
            except Stopped:
                raise
            except Fail as e:
                print(f"    {e}")
                if self.low(h):
                    self._leave(c, size, ask)
                raise
            self.mp.wait_reached(None, timeout=2.0)
            p, _ = self.mp.pose(FRAME)
            print(f"    TCP đang đứng ở ({p[0] * 1000:.1f}, {p[1] * 1000:.1f}, {p[2] * 1000:.1f}) mm, J1 = {math.degrees(self.mp.arm_q()[J1]):.2f}°")
            d = measure(k, name)
            if d is not None:
                out.rows.append((sgn, float(d)))
            self._leave(c, size, ask)
        pp.timer.end(True)
        return out

    def approach_marker(self, xy, h, w, measure, ask=input, log=print):
        """Tiếp cận vật ở xy hai lần vuông góc; measure(trục, tên) được gọi khi robot đã đứng yên. Trả về ({trục: TCP}, {trục: kết quả đo}).
        Bị ngắt (Ctrl+C, Stopped) thì KHÔNG dọn dẹp ở đây: phải dừng robot trước, run() lo."""
        from .pick_safety import Fail, Stopped
        tcp, off = {}, {}
        self.pp.timer.begin(OBJ, self.pp.mode_key(), learn=False, task="verify_calib")
        self.pp.set_target(np.array([xy[0], xy[1], h / 2.0]), (w, w, h))
        self._put_object(xy, h, w)
        for yaw, k, name in AXES:
            log(f"\n    == hai ngón nằm dọc trục {name}")
            if tcp and not self.clear_above(xy, h, w, ask):               # vừa có tay người đo ở trục trước
                continue
            try:
                p, d = self._retry_near_boxes(xy, h, lambda: self._approach_once(xy, h, w, yaw, lambda: measure(k, name), ask,
                                                                                   only=self.yaws.get(name)))
            except Stopped:
                raise
            except Fail as e:
                log(f"    không tiếp cận được dọc trục {name}: {e}")
                if self.low(h):                            # tay còn ở sát vật: không tự chạy tiếp
                    raise
                continue
            if d is not None:
                tcp[k], off[k] = float(p[k]), float(d)
        self.pp.timer.end(True)
        return tcp, off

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
            print(f"    (đã nhập: {' '.join(f'{t:g}' for t in v)})")          # chữ gõ không đi qua tee: in lại để có trong file log
            return v
        print(f"    cần {n} số, dùng dấu chấm cho phần thập phân (ví dụ: {' '.join(['1.5'] * n)})")


def ask_gaps(name, w, ask=input):
    """Hỏi khe hở hai bên vật. Trả về độ lệch vật − TCP (mm) hoặc None nếu bỏ qua."""
    while True:
        g = ask_numbers(f"    robot đang ĐỨNG YÊN. Đo khe ngón - vật dọc trục {name}, nhập 'khe phía {name} nhỏ' 'khe phía {name} lớn' (mm), "
                        "'s' = bỏ qua. Rút tay ra trước khi Enter, robot sẽ rút lên: ", 2, ask=ask)
        if g is None:
            return None
        if min(g) < 0:
            print("    khe hở không thể âm")
            continue
        if min(g) < TOUCH:
            print("    ngón đã chạm vật nên vật có thể đã bị đẩy: không dùng được số đo trục này")
            return None
        total = sum(g) + w
        if abs(total - GAP_OPEN) > 5.0 and ask(
                f"    hai khe + bề rộng vật = {total:.1f} mm, đáng lẽ khoảng {GAP_OPEN:g} mm. Enter = đo và nhập lại, 'd' = vẫn dùng: "
                ).strip().lower() != "d":
            continue
        return object_offset(*g)


def j1_summary(r):
    """r = kết quả j1_marker. Trả về SimpleNamespace(plus, minus: vị trí TCP so với vật (mm), diff_mm, diff_deg, spread_mm); None nếu thiếu
    một chiều. diff > 0: vào theo chiều dương thì tay đứng xa hơn về phía dương; diff < 0: tay tụt lại sau (rơ kéo theo thông thường)."""
    s = 1.0 if r.lever_mm > 0 else -1.0                      # đổi sang chiều dương của J1
    pos = {g: [-d * s for sg, d in r.rows if sg == g] for g in (1, -1)}
    if not pos[1] or not pos[-1]:
        return None
    plus, minus = float(np.mean(pos[1])), float(np.mean(pos[-1]))
    return SimpleNamespace(plus=plus, minus=minus, diff_mm=plus - minus, diff_deg=math.degrees((plus - minus) / abs(r.lever_mm)),
                           spread_mm=max(max(v) - min(v) for v in pos.values()))


def run(marks, width=28.0, session=None, ask=input, j1_takeup=None, j1_test=False, fixed=None):
    """marks: {id: (x, y) tâm marker do camera đo, mm world}. Trả về [SimpleNamespace(id, cam, tcp, shift, err)]; shift = vật − TCP.
    j1_test: đo riêng độ rơ J1 (mode:=j1), trả về [SimpleNamespace(id, cam, j1, sum)].
    fixed: (cao, rộng) mm của vật đặt đúng vạch kẻ sẵn trên ván, không dùng marker / camera (repeat_test): marks là tọa độ gửi cho robot."""
    from .pick_safety import Fail, Stopped
    if j1_takeup is not None and not abs(j1_takeup) <= 3.0:
        print(f"j1_takeup_deg = {j1_takeup}: phải trong -3..3 độ")
        return []
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    s = session or ApproachSession(j1_takeup=j1_takeup)
    out, touched = [], False
    try:
        bad = s.start()
        if bad:
            print(f"DỪNG: {bad}")
            return out
        if fixed is None:
            print("\nVật thử: hộp vuông hoặc trụ đứng, đáy phẳng, HẸP hơn marker để còn thấy viền marker quanh đáy vật.")
        while True:
            if fixed is not None:
                (h, w), why = fixed, check_object(*fixed)
                if why:
                    print(f"DỪNG: {why}")
                    return out
                break
            h = ask_numbers("  chiều cao vật (mm): ", 1, ask=ask)
            w = ask_numbers(f"  bề rộng vật (mm, Enter = {width:g}): ", 1, (width,), ask=ask)
            if h is None or w is None:
                return out
            h, w = h[0], w[0]
            why = check_object(h, w)
            if why is None:
                break
            print(f"  {why}")
        print(f"  TCP sẽ dừng ở z = {grasp_z(h):.0f} mm, sâu {h - grasp_z(h):.0f} mm dưới mặt trên vật, kẹp để mở.")
        for i, xy in sorted(marks.items()):
            print(f"\n--- marker id {i}: camera đo tâm ở ({xy[0]:.1f}, {xy[1]:.1f}) mm" if fixed is None else
                  f"\n--- vị trí cố định: robot tới ({xy[0]:.1f}, {xy[1]:.1f}) mm")
            if ask(("    đặt vật GẦN tâm marker (không cần chính xác), dán chặt để KHÔNG XÊ DỊCH suốt 4 lần đo" if j1_test else
                    "    đặt vật ĐÚNG TÂM marker" if fixed is None else "    đặt vật ĐÚNG VẠCH kẻ") + ", cạnh vật song song mép ván, RÚT TAY RA rồi Enter (robot sẽ chạy), 's' = bỏ qua: "
                   ).strip().lower() == "s":
                continue
            if not s.clear_above(xy, h, w, ask):
                continue
            touched = True
            try:
                if j1_test:
                    tcp, off, r = {}, {}, s.j1_marker(xy, h, w, lambda k, name: ask_gaps(name, w, ask), ask)
                else:
                    tcp, off = s.approach_marker(xy, h, w, lambda k, name: ask_gaps(name, w, ask), ask)
            except Stopped:
                raise
            except Fail as e:
                if j1_test and not s.low(h):
                    print(f"    không đo được ở marker này: {e}")
                    s.home()
                    s.clear()
                    touched = False
                    continue
                print(f"    DỪNG: {e}\n    tay còn ở sát vật nên không tự chạy tiếp: đưa tay lên bằng lệnh move_pose hoặc jog")
                break
            stuck = ""
            try:
                s.home()                                   # về home rồi mới mời người dời vật sang marker sau
            except Stopped:
                raise
            except Fail as e:
                stuck = str(e)
                print(f"    không về home được: {e}. Robot đứng yên phía trên vật.")
            s.clear()
            touched = False
            if j1_test:
                m = j1_summary(r)
                out.append(SimpleNamespace(id=i, cam=tuple(xy), j1=r, sum=m))
                if m is None:
                    print("    thiếu số đo ở một chiều, không tính được độ rơ")
                else:
                    print(f"    TCP so với vật, tính theo chiều dương của J1: vào chiều dương {m.plus:+.1f} mm, vào chiều âm {m.minus:+.1f} mm\n"
                          f"    -> chênh {m.diff_mm:+.1f} mm = {m.diff_deg:+.2f}° ở J1; cùng chiều lệch nhau nhiều nhất {m.spread_mm:.1f} mm")
            elif tcp:
                e = marker_error(tcp, off, xy)
                out.append(SimpleNamespace(id=i, cam=tuple(xy), tcp=tcp, shift=off, err=e))
                print(f"    robot − {'camera' if fixed is None else 'vạch'}: " + "  ".join(
                    f"d{n} = {v:+.1f} mm" if math.isfinite(v) else f"d{n}: không đo được" for n, v in zip("xy", e)))
            else:
                print("    không có số đo ở marker này (lý do ở trên; nếu không tiếp cận được thì thường là ngoài tầm với)")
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
                s.clear()
        except (Fail, RuntimeError, TimeoutError, KeyboardInterrupt) as e:
            print(f"  chưa gỡ được vật thử khỏi Planning Scene ({e}); chạy `ros2 run robot7dof_bridge scene clear`")
        if session is None:
            s.close()
