"""Đoạn đi xa: lập đường giữ biên d_s, làm mượt, chạy, lập lại khi vật cản mới chắn. Phần của MovePose, tách riêng ngày 25/12/2026.

    go_joints_cbf ─┬─ _take_prepared     đường đã lập trước (prepare_joints_cbf) còn dùng được không
                   ├─ _plan_cbf_once ─┬─ cbf+plan: _plan_cbf_tiers -> cbf_plan.plan
                   │                  └─ ompl+cbf: plan_joints (OMPL) -> cbf_qp.follow_path -> _smooth_result
                   └─ exec_joint_path    chạy có giám sát (motion_exec); cảnh đổi -> lập lại, tối đa MAX_REPLANS lần"""
from __future__ import annotations

import copy
import json
import math
import os
import threading
import time

import numpy as np
from moveit_msgs.msg import MoveItErrorCodes, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene

from robot7dof_bridge import cbf_plan, cbf_qp, geom, kin, smooth
from robot7dof_bridge.arm_const import PREP_TOL, SMOOTH_SLACK
from robot7dof_bridge.path_timing import run_law

MAX_REPLANS = 3           # số lần lập lại NGAY vì vật cản mới trong một đoạn; quá mức này thì chờ cảnh yên rồi mới lập lại
BLOCK_WAIT_S = 30.0       # s: tổng thời gian đứng chờ vật cản đi trong một đoạn, hết thì mới báo lỗi
QUIET_S = 1.0             # s: Planning Scene không đổi chừng này thì coi là đã yên
WAIT_STEP_S = 6.0         # s: cảnh cứ đổi mãi (camera nhiễu, vật đi qua đi lại) thì sau chừng này vẫn thử lập lại một lần
CLEAR_TOL = 0.001         # m: sai số cho phép khi kiểm lại biên an toàn của cả đường (bằng path_monitor.path_invalid)
GUARD_S = 0.03            # s: chu kỳ canh vật động trong lúc lập đường
GUARD_MAX_S = 60.0        # s: cứ lập lại vì phải né tại chỗ mãi thì bỏ đoạn này sau chừng này
GOAL_MIN = 0.008          # m: vật cản XUẤT HIỆN lúc đang chạy mà cách điểm đích ít hơn mức này (= d₀) thì bỏ điểm đích đó


class _Job:
    """Một việc chạy ở luồng nền."""

    def __init__(self, fn):
        self.val, self.err = None, None

        def work():
            try:
                self.val = fn()
            except BaseException as e:                       # noqa: BLE001 - ném lại ở luồng gọi
                self.err = e
        self.th = threading.Thread(target=work, daemon=True)
        self.th.start()

    def done(self, timeout):
        self.th.join(timeout)
        return not self.th.is_alive()

    def result(self):
        if self.err is not None:
            raise self.err
        return self.val


class FarMove:
    """Mixin của MovePose: cần arm_q(), dist_fn(), plan_joints(), path_risk(), exec_joint_path(), mirror, cbf_params."""

    # Chỉ để hiển thị. wait_since: time.time() lúc robot phải đứng lại vì vật cản mới; đặt ở execute() và _wait_scene, chuyển động kế tiếp xoá.
    # wait_leave: đang chờ vật rời đi (True) hay đang tìm đường / tư thế khác (False). wait_cam: đứng lại vì mất camera, không phải vì vật cản.
    # _wait0: wait_since ngay trước chuyển động đang gửi.
    wait_since, wait_leave, wait_cam, _wait0, vision_gate = None, False, False, None, None
    online = None
    _plan_stop = threading.Event()                       # đặt khi đường đang lập không còn dùng được: cbf_plan dừng sớm

    def blocked(self):
        """dict(wait, wait_leave, wait_cam): đã đứng vì vật cản hoặc vì mất camera bao lâu (s), -1 = không."""
        t, cam = self.wait_since, self.wait_cam     # luồng khác có thể xoá giữa chừng
        gate = getattr(self.vision_gate, "wait_since", None)
        if gate is not None:                        # đang chờ camera trước khi chuyển động; đã đứng từ trước thì đếm tiếp
            t, cam = min(x for x in (gate, t, self._wait0) if x is not None), True
        if t is None:
            return dict(wait=-1.0, wait_leave=False, wait_cam=False)
        return dict(wait=round(max(0.0, time.time() - t), 1), wait_leave=self.wait_leave and not cam, wait_cam=cam)

    def go_joints_cbf(self, q, speed, mode, exclude=(), params=None, tries=3, log=print):
        """_go_joints_cbf, có chờ khi MoveIt treo giữa chừng (robot đang đứng yên): trước 31/12/2026 lỗi này làm hỏng cả chu trình."""
        for k in range(3):
            try:
                return self._go_joints_cbf(q, speed, mode, exclude, params, tries, log)
            except TimeoutError as e:
                if k == 2:
                    raise
                log(f"  {e}: đứng yên chờ rồi lập lại")
                self.wait_moveit()

    def _go_joints_cbf(self, q, speed, mode, exclude, params, tries, log):
        """Tới bộ góc q bằng đường đã qua CBF-QP (cbf_qp.follow_path), chạy bằng exec_joint_path.
        mode "cbf":      CBF-QP một mình bám đường thẳng trong không gian khớp q_hiện_tại -> q (KHÔNG dùng OMPL);
        mode "cbf+plan": ba tầng của cbf_plan (CBF-QP thẳng -> điểm vòng -> CBF-RRT), KHÔNG dùng OMPL;
        mode "ompl+cbf": lập đường OMPL rồi dùng CBF-QP làm bộ lọc an toàn dọc đường đó (giữ ≥ d_s với vật cản).
        Bị chặn: "ompl+cbf" lập OMPL lại (tối đa `tries`), vẫn chặn thì chuyển sang "cbf+plan"; các chế độ khác trả về lỗi.
        Không bao giờ chạy đường không giữ biên d_s. Trả về (mã lỗi, dict số liệu)."""
        q = np.asarray(q, float)
        self._excl_last = tuple(exclude)
        self.scene_alive()
        judged = self.mark()                            # đích va chạm (trả về ngay dưới đây) cũng là kết luận dựa trên bản cảnh này
        prm, fn = self._far_params(q, params, exclude, log)
        stat = {"mode": mode, "replans": 0}
        cg = self.check_states([q], exclude)
        if not all(cg.valid):                       # OMPL chỉ trả FAILURE (99999) khi đích va chạm: báo rõ hơn
            log(f"  đích va chạm với cảnh hiện tại ({cg.contact[0]}): không lập đường")
            stat["goal_in_collision"] = cg.contact[0]
            return MoveItErrorCodes.GOAL_IN_COLLISION, stat
        if os.environ.get("ROBOT7DOF_DUMP_FAR") and self._assumed() is None:
            self._dump_far(q, mode, exclude)
        n_try, n_bad = {"ompl+cbf": tries, "cbf+plan": 2}.get(mode, 1), 0      # n_bad: số đường đã bị bỏ trên CÙNG một cảnh
        waited, t_begin = 0.0, time.time()
        while True:
            if n_bad >= n_try:                          # hết đường trên cảnh này. Do vật cản mới, hoặc cảnh đã đổi trong lúc đang lập, thì chờ: không bỏ cả chu trình
                again = stat["replans"] or self._scene_version() != judged
                t = self._wait_scene(BLOCK_WAIT_S - waited, need_change=True, log=log) if again and mode != "ompl+cbf" else None
                if t is None:
                    break
                waited, n_bad = waited + t, 0
                prm, fn = self._far_params(q, params, exclude, log)
            self.guard_here(exclude)
            q0, first = self.arm_q(), n_bad == 0 and stat["replans"] == 0
            prep = self._take_prepared(q, mode, exclude, q0) if first else None
            if prep is not None:                        # đã lập trước trong lúc robot chạy bước trước
                r = prep["r"]
                for line in prep["logs"]:
                    log(line)
                stat.update(prep["stat"])
            else:
                t_plan = time.time()
                judged = self.mark()
                r, moved = self._plan_guarded(q, speed, mode, prm, fn, stat, log, exclude, n_bad)
                waited += (time.time() - t_plan) if waited else 0.0       # đang trong lúc chờ: thời gian lập đường cũng tính vào hạn mức
                if moved:                               # vừa phải né: đường này xuất phát từ chỗ cũ
                    if time.time() - t_begin > GUARD_MAX_S:
                        break
                    prm, fn = self._far_params(q, params, exclude, log)
                    continue
            if r is None or not r.ok:
                n_bad += 1
                continue
            # kiểm va chạm + khoảng cách cả đường một lần; lúc bắt đầu chạy, giám sát dùng lại kết quả này
            d, coll, pair = self.path_risk(np.asarray(r.qs, float), exclude)
            near = None if coll else self._too_close(r.qs, d, prm, fn)
            if coll or near is not None:
                log(f"  đường đã lọc {f'va chạm ({pair})' if coll else f'chỉ cách vật cản {1000 * near[0]:.1f} mm ({near[1]})'} -> bỏ")
                stat["ok"], n_bad = False, n_bad + 1
                continue
            code = self.exec_joint_path(r.qs, speed, monitor={"exclude": exclude, "what": f"đi xa ({mode})",
                                                              "d_plan": r.info.get("d_min"),
                                                              "floors": {} if d is None or d >= prm.d_safe else self.path_floors(r.qs, exclude)})
            if code == MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE:
                if stat["replans"] >= MAX_REPLANS:      # vật còn qua lại: lập lại ngay thì lại bị chắn
                    t = self._wait_scene(BLOCK_WAIT_S - waited, log=log)
                    if t is None:
                        return code, stat
                    waited += t
                stat["replans"] += 1                    # vật cản mới chắn đường: lập lại từ vị trí đang đứng
                self.scene_alive()
                log(f"  -> lập lại đoạn đi xa từ vị trí đang đứng (lần {stat['replans']})")
                d = self._goal_clearance(q, fn)
                if d < min(prm.d_safe, GOAL_MIN):       # vật mới nằm sát chính điểm đích: để tầng trên chọn đích khác
                    log(f"  vật cản mới cách điểm đích {1000 * d:.1f} mm: không tới đó nữa")
                    stat["goal_in_collision"] = f"vật cản mới sát điểm đích ({1000 * d:.0f} mm)"
                    return MoveItErrorCodes.GOAL_IN_COLLISION, stat
                prm, fn = self._far_params(q, params, exclude, log)
                continue
            if code == MoveItErrorCodes.SUCCESS:
                self.wait_reached(q)
            stat["waited_s"] = round(waited, 1)
            return code, stat
        if mode == "ompl+cbf":
            # trước 25/12/2026: chạy đường OMPL thô, tức là bỏ biên an toàn đúng ở cảnh chật nhất
            log("  không lọc được đường OMPL nào bằng CBF-QP -> chuyển sang bộ lập đường cbf+plan (vẫn giữ biên d_s)")
            code, st2 = self.go_joints_cbf(q, speed, "cbf+plan", exclude, params, log=log)
            return code, {**st2, "mode": mode, "fallback": True, "replans": stat["replans"] + st2["replans"]}
        return MoveItErrorCodes.PLANNING_FAILED, stat

    _spawn = staticmethod(_Job)

    def guarded(self, fn, exclude=None, on_move=lambda: None):
        """(fn(), có phải né giữa chừng không). fn chỉ tính toán hoặc chờ, robot đứng yên: chạy nó ở luồng nền, luồng gọi canh vật động lao tới chỗ robot
        đang đứng. on_move: gọi mỗi khi vừa né, tức là robot có thể không còn ở chỗ cũ. Không có chế độ trực tuyến thì chạy thẳng."""
        if self.online is None:
            return fn(), False
        job, moved = self._spawn(fn), False
        while not job.done(GUARD_S):
            if self.guard_here(exclude):
                moved = True
                on_move()
        return job.result(), moved

    def scene_alive(self):
        """Robot đang đứng yên và việc kế tiếp cần cảnh mới: đọc cảnh ở luồng nền, luồng này vẫn canh vật động; MoveIt treo thì chờ như wait_moveit. True khi đã
        phải né giữa chừng. Tới lượt 3 (31/12/2026) đọc ngay ở luồng chính: MoveIt treo thì 5 s không ai canh trước khi biết là nó treo."""
        if self.online is None or self._mirror is None or not self._mirror.stale():
            return False
        try:
            return self.guarded(self._mirror.refresh)[1]
        except TimeoutError:
            self.wait_moveit()
            return True

    def _plan_guarded(self, q, speed, mode, prm, fn, stat, log, exclude, retry):
        """(kết quả _plan_cbf_once, có phải né giữa chừng không). Đã né thì đường đang lập xuất phát từ chỗ cũ: bảo nó thôi."""
        self._plan_stop.clear()
        try:
            return self.guarded(lambda: self._plan_cbf_once(q, speed, mode, prm, fn, stat, log, exclude=exclude, retry=retry), exclude, self._plan_stop.set)
        finally:
            self._plan_stop.clear()                     # luồng lập trước (prefetch) cũng xem cờ này

    def mark(self, v=None):
        """Ghi lại bản cảnh mà việc xét sắp làm (lập đường, tìm tư thế, đường thẳng) dựa vào; v: đặt lại bản đã ghi trước. Việc đó hỏng thì _wait_scene chờ cảnh
        KHÁC bản này, chứ không khác bản lúc bắt đầu chờ: vật cản đi khỏi ngay trong lúc đang tính (tìm tư thế gắp mất tới hơn 10 s) thì cảnh đã đổi rồi. Tới
        lượt 3 (31/12/2026) thay đổi đó bị bỏ lỡ: robot đứng chờ hết 45 s một thay đổi không tới nữa rồi báo hỏng, dù bàn đã trống."""
        v = self._scene_version() if v is None else v
        self.__dict__.setdefault("_judged", {})[threading.get_ident()] = v             # theo luồng: luồng lập trước không đè lên của luồng chính
        return v

    def _wait_scene(self, budget, need_change=False, log=print):
        self.wait_leave = True
        try:
            return self._wait_scene_quiet(budget, need_change, log)
        finally:
            self.wait_leave = False

    def _wait_scene_quiet(self, budget, need_change, log):
        """Đứng yên chờ Planning Scene không đổi trong QUIET_S. need_change: cảnh đang yên mà vẫn bị chắn, phải đổi trước đã.
        Trả về số giây đã chờ; None khi hết hạn mức (budget, s), hoặc khi camera đã mất quá thời gian chờ của VisionGate: lúc đó cảnh không thể tự đổi nữa.
        Người dùng STOP trong lúc chờ: robot_problem ném Stopped."""
        if budget <= 0.0:
            return None
        log(f"  vật cản còn chắn đường: đứng yên chờ, tối đa {budget:.0f} s")
        t0 = t_change = t_ask = time.time()
        if self.wait_since is None:
            self.wait_since = t0
        v0 = v = self._version_or_wait()
        if need_change:
            v0 = self.__dict__.get("_judged", {}).pop(threading.get_ident(), None)
            v0 = v if v0 is None else v0
            if v0 != v:
                log("  (cảnh đã đổi trong lúc đang tính: chờ yên rồi thử lại)")
        t_seen, gate = t0, self.vision_gate
        while time.time() - t0 < budget:
            time.sleep(0.1)
            if gate is None or gate.state()[0]:
                t_seen = time.time()
            elif time.time() - t_seen > gate.wait_s:
                log(f"  mất camera ({gate.state()[1]}): không biết vật cản đã đi chưa, thôi chờ")
                return None
            if self.guard_here():
                t_change = time.time()
            now, v2 = time.time(), self._version_or_wait()
            if v2 != v:
                v, t_change = v2, now
            elif now - t_change >= QUIET_S and not (need_change and v == v0):
                log(f"  cảnh đã yên sau {now - t0:.1f} s -> lập lại đường")
                return now - t0
            if v != v0 and now - t0 >= WAIT_STEP_S and now - t_change < QUIET_S:
                log(f"  cảnh vẫn đổi sau {now - t0:.1f} s -> thử lập lại đường")
                return now - t0
            if now - t_ask >= 0.5:
                t_ask = now
                self.robot_problem()
        log(f"  đã chờ {budget:.0f} s mà vật cản vẫn chắn đường")
        return None

    def _too_close(self, qs, d, prm, fn):
        """(khoảng cách, tên cặp) đầu tiên sát hơn biên của CHÍNH cặp đó trên đường đã lập; None = đủ biên. d: khoảng cách nhỏ nhất đã biết.
        Biên của một cặp là d_s; cặp vốn đã sát hơn ở một trong hai đầu, hoặc có trong prm.tight, thì chỉ không được sát hơn mức đó.
        Bản đầu (31/12/2026, _short) so với một số nhỏ nhất chung: có một cặp sát 5 mm ở đích là mọi vật khác cũng được phép sát 5 mm."""
        if d is None or d >= prm.d_safe - CLEAR_TOL:
            return None
        may = dict(prm.tight)
        for q in (qs[0], qs[-1]):
            for x in fn(np.asarray(q, float)):
                may[x.name] = min(may.get(x.name, prm.d_safe), x.d)
        for q in qs:
            for x in fn(np.asarray(q, float)):
                if x.d < min(prm.d_safe, may.get(x.name, prm.d_safe)) - CLEAR_TOL:
                    return x.d, x.name
        return None

    @staticmethod
    def _goal_clearance(q, fn):
        """Khoảng cách nhỏ nhất (m) ở tư thế đích, kể cả giữa các khâu; vô cùng khi không có gì trong tầm của fn."""
        return min((x.d for x in fn(q)), default=math.inf)

    def _far_params(self, q, params, exclude, log=lambda _s: None):
        """(tham số CBF, dist_fn) của đoạn đi xa tới q. Cặp nào ở đích đã nằm trong biên d_s (cảnh rất chật) thì hạ biên của RIÊNG cặp đó cho
        tới được đích. Trước 31/12/2026 hạ biên của cả đường với mọi vật: đích sát một vật 5 mm thì tay đi ngang các vật khác cũng chỉ giữ 3 mm."""
        prm = copy.copy(params or self.cbf_params)
        fn = self.dist_fn(exclude, max_distance=prm.d_act)
        near, prm.tight = [x for x in fn(q) if x.d < prm.d_safe], {}
        for x in near:
            prm.tight[x.name] = min(prm.tight.get(x.name, prm.d_safe), max(x.d - 5e-4, 0.002))       # 0.5 mm: để tới được đích, như shape_opt.ramp
        if near:
            log(f"  đích cách vật cản {1000 * min(x.d for x in near):.1f} mm < d_s {prm.d_safe * 1000:.0f} mm: riêng "
                + ", ".join(f"{n} dùng d_s = {1000 * d:.1f} mm" for n, d in prm.tight.items()))
        return prm, fn

    def _dump_far(self, q, mode, exclude):
        """Ghi bài toán đi xa (đầu, đích, exclude, vật đang cầm) thành một dòng JSON vào $ROBOT7DOF_DUMP_FAR, để
        test/planner_bench.py chạy lại cùng bài toán với nhiều bộ lập kế hoạch."""
        rq = GetPlanningScene.Request()
        rq.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        sc = self.wait(self.ps_cli.call_async(rq), timeout=5.0).scene
        att = []
        for a in sc.robot_state.attached_collision_objects:
            co = a.object
            if not co.primitives:
                continue
            T = geom.pose_T(co.pose) @ (geom.pose_T(co.primitive_poses[0]) if co.primitive_poses else np.eye(4))
            att.append({"id": co.id, "link": a.link_name, "type": int(co.primitives[0].type),
                        "dims": [float(x) for x in co.primitives[0].dimensions], "T": T.tolist(),
                        "touch": list(a.touch_links)})
        rec = {"start": [float(x) for x in self.arm_q()], "goal": [float(x) for x in q], "mode": mode,
               "exclude": list(exclude), "attached": att}
        with open(os.environ["ROBOT7DOF_DUMP_FAR"], "a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")

    def _plan_cbf_once(self, q, speed, mode, prm, fn, stat, log, exclude=(), retry=0):
        """Một lần lập đoạn đi xa từ arm_q() tới q. Trả về kin.LineResult (ok = False: không đi hết đường, đã in lý do) hoặc None
        (OMPL không lập được). retry: số lần đường lập trên CÙNG một cảnh đã bị bỏ, không tính các lần lập lại vì cảnh đổi."""
        q0 = self.arm_q()
        if mode == "cbf+plan":
            return self._plan_cbf_tiers(q0, np.asarray(q, float), speed, prm, fn, stat, log, exclude, retry)
        if mode == "cbf":
            ref = np.array([q0, q])
        else:
            self._inproc_ignore = tuple(exclude)
            code, path = self.plan_joints(q, speed)
            if code != MoveItErrorCodes.SUCCESS:
                log(f"  OMPL lần {retry + 1} không lập được ({code})")
                return None
            ref = np.vstack([q0, path[1:]])
            dr = cbf_qp.path_clearance(ref, fn)
            stat["raw_clear_mm"] = None if dr[2] is None else dr[2] * 1000
            stat["raw_clear_pair"] = dr[3]
        t0 = time.perf_counter()
        r = cbf_qp.follow_path(ref, fn, prm, secondary=self.far_secondary)
        stat.update({"t_filter_s": time.perf_counter() - t0, "ok": r.ok, "reason": r.reason,
                     "progress": r.fraction, "clear_mm": None if r.min_clear is None else r.min_clear * 1000,
                     "clear_pair": r.min_clear_pair, "dev_max_deg": r.info["dev_max_deg"],
                     "len_ref_rad": r.info["path_len_rad"],
                     "len_out_rad": float(np.sum(np.linalg.norm(np.diff(np.asarray(r.qs), axis=0), axis=1)))})
        if not r.ok:
            log(f"  CBF-QP ({mode}) dừng ở {100 * r.fraction:.0f} % đường: {r.reason}; "
                f"cặp sát biên: {r.info['near_at_end'] or 'không'}, còn lệch đích {r.info['err_end_deg']:.2f}°")
        elif self.smooth_far:
            self._smooth_result(r, prm, stat, log, exclude=exclude)
        return r

    def _plan_cbf_tiers(self, q0, q, speed, prm, fn, stat, log, exclude, retry):
        """Bộ lập đường tự viết (cbf_plan): không gọi OMPL ở bất kỳ tầng nào."""
        if self.geom_mode != "inproc":
            raise RuntimeError("--global cbf+plan cần geom trong tiến trình (coal); bỏ ROBOT7DOF_GEOM=service")
        g, T = self.mirror.geom, self.T_base(self.mirror.geom.robot.root)
        boxes = [cbf_plan.Box(n, T[:3, :3] @ c + T[:3, 3], T[:3, :3] @ R, h)
                 for n, c, R, h in g.world_boxes() if n not in exclude]
        ok = self.mirror.clear_fn(prm.d_safe - 1e-4, prm.d_safe - 1e-4, exclude, prm.tight)
        shape = None
        if self.smooth_far:
            m_min = min(0.5, kin.manip_rel(q0), kin.manip_rel(q)) - 0.02     # không sát điểm kỳ dị hơn hai đầu (và không cần hơn 0.5)
            ds = prm.d_safe - 1e-4
            d0, d1 = (min((x.d for x in fn(x_)), default=1.0) for x_ in (q0, q))
            shape = cbf_plan.Shape(lambda p: bool(np.all(p >= kin.Q_MIN) and np.all(p <= kin.Q_MAX))
                                   and all(kin.manip_rel(x) >= m_min for x in p[::4])
                                   and smooth.path_ok_ends(p, ok, ds, d0, d1, lambda d: self.mirror.clear_fn(d, d, exclude)),
                                   lambda p: float(run_law(p, speed)[0][-1]), urgent=stat.get("replans", 0) > 0)
        pl = cbf_plan.plan(q0, q, fn, prm, boxes, hang=g.hang_below(q0, kin.fk(q0)[:3, 3], T), ok=ok, secondary=self.far_secondary,
                           seed=retry, only_tree=retry > 0, shape=shape, stop=self._plan_stop.is_set)
        r = pl.r if pl.r is not None else pl.r1
        stat.update({"t_filter_s": pl.t, "ok": pl.r is not None, "reason": "" if pl.r is not None else r.reason, "progress": r.fraction,
                     "clear_mm": None if r.min_clear is None else r.min_clear * 1000, "clear_pair": r.min_clear_pair,
                     "dev_max_deg": r.info["dev_max_deg"], "len_ref_rad": float(np.linalg.norm(q - q0)),
                     "len_out_rad": smooth.path_len(r.qs), "tier": pl.tier, "tier_how": pl.how, "n_sample": pl.n_sample, "shaped": pl.shaped, "t_run_s": pl.cost})
        if pl.r is None:
            r.ok = False
            log(f"  CBF-QP (cbf+plan) không tìm được đường: thẳng dừng ở {100 * r.fraction:.0f} % ({r.reason}; "
                f"{r.info['near_at_end'] or 'không cặp nào sát biên'}), {pl.n_via} điểm vòng, {pl.n_sample} mẫu CBF-RRT, {pl.t:.1f} s")
            return r
        how = {1: "tầng 1, đi thẳng được", 2: "thẳng bị chặn -> tầng 2, " + (f"uốn từ '{pl.how}' (so {pl.n_shape} đường)" if pl.n_via == 0
               else f"điểm vòng '{pl.how}' (thử {pl.n_via})"), 3: f"thẳng và điểm vòng bị chặn -> tầng 3, CBF-RRT ({pl.how})"}[pl.tier]
        log(f"  lập đường CBF-QP, không OMPL: {how}, {pl.t:.2f} s")
        if pl.shaped:
            d = r.info["d_min"]
            log(f"  uốn đường: dài {np.degrees(smooth.path_len(r.qs)):.0f}°, tổng góc đổi hướng {smooth.turn_deg(r.qs):.0f}°, chạy dự tính {pl.cost:.2f} s, "
                f"cách vật cản ≥ {1000 * d:.0f} mm" if d is not None else f"  uốn đường: chạy dự tính {pl.cost:.2f} s, không vật nào gần")
        elif self.smooth_far:
            self._smooth_result(r, prm, stat, log, exclude=exclude)
        return r

    def _smooth_result(self, r, prm, stat, log, exclude=()):
        """Làm mượt đường đi xa đã lọc CBF (smooth.py): cắt tắt + bo góc, giữ khoảng cách ≥ min(d_s, d nhỏ nhất của
        đường cũ) với vật cản và giữa các khâu. Đường mới ngắn hơn, ít gấp khúc -> bridge không phải kéo chậm."""
        if self.geom_mode != "inproc":
            return
        t0 = time.perf_counter()
        qs = np.asarray(r.qs, float)
        c = self.mirror.check(qs, exclude, stop_at_first=False, compute_distance=True)
        if not all(c.valid):
            return
        dw = min([d for d in c.min_distance if np.isfinite(d)], default=prm.d_safe)
        ds_ = min([d for d in c.min_self_distance if np.isfinite(d)], default=prm.d_safe)
        if prm.tight:                                # cặp vốn sát ở đích có ngưỡng riêng, không kéo ngưỡng của các vật khác xuống theo
            fn = self.dist_fn(exclude, max_distance=prm.d_safe)
            rest = [(x.d, x.is_self) for q in qs for x in fn(q) if x.name not in prm.tight]
            dw, ds_ = (min((d for d, s in rest if s == want), default=prm.d_safe) for want in (False, True))
        d_w, d_s = min(prm.d_safe, dw) - 1e-4, min(prm.d_safe, ds_) - 1e-4
        # khả năng thao tác: đường mới không được sát điểm kỳ dị hơn đường cũ (và không cần hơn manip_on = 0.5)
        # (gần hai đầu đường — 10 % chiều dài — chỉ cần ≥ min cả đường: tư thế đầu / đích có thể vốn thấp)
        mr = np.array([kin.manip_rel(x) for x in qs])
        L = smooth.path_len(qs)
        dq0 = np.linalg.norm(qs - qs[0], axis=1)
        dq1 = np.linalg.norm(qs - qs[-1], axis=1)
        inner = (dq0 > 0.1 * L) & (dq1 > 0.1 * L)
        m_all = min(0.5, float(mr.min())) - 1e-3
        m_in = min(0.5, float(mr[inner].min())) - 1e-3 if inner.any() else m_all
        c_ok = self.mirror.clear_fn(d_w, d_s, exclude, prm.tight)
        c_strict = self.mirror.clear_fn(d_w + SMOOTH_SLACK, d_s + SMOOTH_SLACK, exclude, prm.tight)

        def m_ok(x):
            near_end = min(np.linalg.norm(x - qs[0]), np.linalg.norm(x - qs[-1])) <= 0.1 * L
            return kin.manip_rel(x) >= (m_all if near_end else m_in)

        def ok(x):
            return m_ok(x) and c_ok(x)

        def ok_strict(x):
            return m_ok(x) and c_strict(x)
        new, info = smooth.smooth_path(qs, ok, ok_strict=ok_strict)
        if not info["used"]:
            return
        d_new, coll, _ = self.path_risk(new, exclude)
        if coll:
            return
        r.qs = new
        r.info["d_min"] = d_new
        info["t_s"] = time.perf_counter() - t0
        stat["smooth"] = info
        log(f"  làm mượt đường đi xa: dài {np.degrees(info['len_in']):.0f}° -> {np.degrees(info['len_out']):.0f}°, "
            f"tổng góc đổi hướng {info['turn_in']:.0f}° -> {info['turn_out']:.0f}°, góc gấp lớn nhất "
            f"{info['kink_in']:.0f}° -> {info['kink_out']:.0f}°, {info['n_vertex']} đỉnh, bo góc "
            f"{'Chaikin %d lần' % info['chaikin'] if info['chaikin'] else '%d góc (Bézier)' % info['blend']}, {'không vật nào gần' if d_new is None else f'cách vật cản ≥ {1000 * d_new:.0f} mm'} "
            f"({1000 * info['t_s']:.0f} ms)")

    def prepare_joints_cbf(self, q, speed, mode, exclude=(), params=None):
        """Lập trước (KHÔNG chạy) đoạn đi xa tới q, xuất phát từ arm_q() của luồng gọi — thường là tư thế giả định
        (assume) = điểm cuối của bước robot đang chạy. go_joints_cbf dùng lại ở lần lập đầu tiên nếu đích, exclude,
        cảnh và tư thế đầu thật (lệch ≤ PREP_TOL) khớp; không thì tự lập lại như thường."""
        if mode not in ("cbf", "ompl+cbf", "cbf+plan"):
            return
        q = np.asarray(q, float)
        prm, fn = self._far_params(q, params, exclude)
        logs, stat = [], {}
        r = self._plan_cbf_once(q, speed, mode, prm, fn, stat, logs.append, exclude=exclude)
        if r is None or not r.ok:
            return
        self._prepared = dict(q0=self.arm_q(), q=q, mode=mode, excl=tuple(exclude), r=r, stat=stat, logs=logs, version=self._scene_version())

    def _version_or_wait(self):
        self.scene_alive()
        try:
            return self._scene_version()
        except TimeoutError:
            self.wait_moveit()
            return self._scene_version()

    def _scene_version(self):
        if self.geom_mode != "inproc":
            return None
        self.mirror.refresh()
        return self.mirror.geom.version

    def _take_prepared(self, q, mode, exclude, q0):
        p, self._prepared = self._prepared, None
        if p is None or p["mode"] != mode or p["excl"] != tuple(exclude) or not np.allclose(p["q"], q, atol=1e-9):
            return None
        if self.geom_mode != "inproc" or p["version"] != self._scene_version():
            print("  (bỏ đoạn đi xa đã lập trước: Planning Scene đã đổi)")
            return None
        dq = np.abs(np.asarray(q0) - p["q0"])
        if np.any(dq > PREP_TOL):
            print(f"  (bỏ đoạn đi xa đã lập trước: tư thế đầu thật lệch {np.degrees(dq.max()):.2f}°)")
            return None
        r = p["r"]
        qs = np.asarray(r.qs, float).copy()
        qs[0] = q0                                  # nối từ vị trí thật (lệch ≤ PREP_TOL); kiểm lại cả đường sau đó
        r.qs = qs
        p["logs"].insert(0, "  (đoạn đi xa đã lập trong lúc robot chạy bước trước)")
        return p
