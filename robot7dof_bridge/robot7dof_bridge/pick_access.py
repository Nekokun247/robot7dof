"""Chọn tư thế và đi tới vật / chỗ thả. Phần của PickPlace, tách riêng ngày 25/12/2026.

    lấy rơ J1 (j1_*)                           vào đích luôn theo một chiều của J1, rồi khoá J1 suốt đoạn hạ
    access ── access_options ── _cand_sols     chấm điểm các hướng (grasp_candidates), sinh lần lượt các tư thế đi thẳng tới được
    ROBOT7DOF_ELBOW=fold                           ưu tiên tư thế gập sâu, J3 lớn (mặc định: gần dáng hiện tại nhất), xem elbow_fold
    prefetch / Prefetch                        chạy trước access_options ở luồng nền trong lúc robot đang làm bước trước"""
from __future__ import annotations

import builtins
import itertools
import math
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
from moveit_msgs.msg import MoveItErrorCodes

from robot7dof_bridge import kin
from robot7dof_bridge.cbf_qp import back_deg
from robot7dof_bridge.grasp_candidates import KIND_NAME
from robot7dof_bridge.move_pose import ARM_JOINTS, ERR
from robot7dof_bridge.pick_const import J1, FINGER, FINGER_MAX_MM, FINGER_MIMIC, FINGER_MIN_MM, FRAME
from robot7dof_bridge.pick_log import _TL, print  # noqa: A004
from robot7dof_bridge.pick_safety import Fail

EVAL_FIRST = 5
EVAL_CAP = 24                       # --grasp auto: vòng chấm điểm đầu xét tối đa chừng này hướng của một kiểu gắp
EVAL_TRIES = 3                      # --grasp auto: số lần gieo IK mỗi hướng ở vòng đầu (một kiểu gắp: 6)
RANK_TOP = 2
BACK_GAIN_DEG = 0.3                 # đoạn hạ: đổi từ khoá J1 sang J1 một chiều khi bớt được chừng này độ quay đi quay lại
DEFER_TIME_S = 15.0
SCORE_S = 1.5                       # chấm điểm các hướng: đã có hướng tốt thì không xét thêm quá chừng này
TURN_S = 2.5                        # đã có tư thế dùng được, chỉ kém ở chỗ J1 phải đổi chiều khi hạ (~2 mm): tìm tư thế hơn tối đa tới đây
GIVE_UP_M = 0.005                   # khoá J1 / J1 một chiều mà tụt sau đường thẳng quá 5 mm: hỏng, khỏi chạy nốt
SEARCH_S = 5.0                     # tìm quá chừng này mà đã có tư thế để dành còn cách giới hạn khớp >= WEAK_OK_DEG thì dùng luôn. 26/12: hộp đặt
WEAK_OK_DEG = 5.0                   # sát vật làm robot đứng yên 55 s để thử hết 54 tư thế rồi mới lấy tư thế để dành từ trước
OUT_OF_REACH = "chạm giới hạn khớp"
DRAFT_NOTE = "chưa tính đủ"
TURN_NOTE = "J1 phải đổi chiều khi hạ"
FOLD_DEG = (-12.0, 80.0, 94.0, -35.0, -84.0, 9.0, 0.0)       # hạt giống IK của dáng gập sâu; J1 tính từ hướng đế -> đích
PREFETCH_TOL = np.radians([2.0] * 6 + [4.0])


class PlanFail(Fail):
    """Có tư thế hợp lệ nhưng bộ lập đường đi xa không lập được đường tới."""


def elbow_fold():
    """Người dùng có chọn dáng gập sâu ở chỗ gắp không (biến môi trường ROBOT7DOF_ELBOW: fold; trống hoặc auto: không).

    Đo 01/01/2027, tay đang mang vật. loop_sim (test/exp_elbow.py, seed 403, 404): khối lao vào khuỷu, sâu như nhau, chạm 45/70 -> 10/70; vật đi theo đường cố định
    từ bên phải 6/26 -> 12/26. Robot ảo: charge_phai 4/8 -> 0/8, vật cắt ngang từ bên phải ở x = 300 mm 0/8 -> 8/8, vì thân tay chìa sang phải.
    Được mặt này mất mặt kia nên không làm mặc định."""
    v = os.environ.get("ROBOT7DOF_ELBOW", "").strip().lower()
    if v not in ("", "auto", "fold"):
        raise Fail(f"ROBOT7DOF_ELBOW = '{v}' không hợp lệ (chọn fold | auto)")
    return v == "fold"


def new_count():
    """Bộ đếm của một lần chọn tư thế; by_kind = số lần lập đường xa hỏng theo kiểu gắp."""
    return SimpleNamespace(tried=0, n_ik=0, plan_fail=0, last_err=None, by_kind={})


class Prefetch:
    """Tính trước phương án tới điểm chờ trong luồng nền với bộ tham số bất biến (không race condition)."""

    def __init__(self, pp, cands, what, after_mm, q, joints=None, excl=None, grasp=None, ghost_ids=()):
        self.pp, self.what = pp, what
        self.excl = tuple(pp.excl if excl is None else excl)
        self.grasp = grasp
        self.ghost_ids = tuple(ghost_ids)
        self.cnt = new_count()
        self.gen = pp.access_options(
            cands, what, after_mm, self.cnt, excl=self.excl, grasp=self.grasp
        )
        self.q = np.asarray(q, float)
        self.joints = dict(joints or {})
        self.first, self.err, self.buf, self.version = None, None, [], None
        self.t0, self.t_used = time.time(), 0.0
        self.done = threading.Event()
        self.mp = pp.mp
        threading.Thread(target=self._run, daemon=True, name="prefetch").start()

    def _run(self):
        _TL.buf = self.buf
        try:
            with self.mp.assume(self.q, self.joints):
                if self.mp.geom_mode == "inproc":
                    self.mp.mirror.refresh()
                self.version = self.mp.mirror.geom.version
                self.first = next(self.gen, None)
                if self.first is not None:
                    self.pp.prepare_global(self.first[6], excl=self.excl, ghost_ids=self.ghost_ids)
                    self.pp._note_plans(self.what, self.first, self.q)
        except BaseException as e:  # noqa: BLE001
            self.err = e
        finally:
            _TL.buf = None
            self.t_used = time.time() - self.t0
            self.done.set()

    def _still_good(self, pp):
        """Cảnh đã đổi: tư thế đã chọn có còn dùng được không. Cảnh hay đổi vặt (khối camera nhích vài mm, vật vừa gắn vào tay) mà bỏ hết đi thì robot
        đứng tìm lại từ đầu. Đường đi xa vẫn được kiểm lại với cảnh mới ngay trước khi chạy như mọi khi."""
        path, lift = self.first[7], self.first[11][0]
        if pp.line != "cbf" or not path:
            return False
        try:
            for qs in (path, lift) if lift else (path,):
                d, coll, _ = self.mp.path_risk(np.asarray(qs, float), pp.excl)
                if coll or (d is not None and d < self.mp.cbf_params.d_safe):
                    return False
        except (RuntimeError, TimeoutError):
            return False
        return True

    def take(self, pp):
        t_w = time.time()
        self.done.wait()
        waited = time.time() - t_w
        for line in self.buf:
            builtins.print(line)
        why = ""
        if self.err is not None:
            why = f"lỗi khi lập trước ({type(self.err).__name__}: {self.err})"
        elif self.first is None:
            why = "lập trước không ra phương án"
        else:
            if self.mp.geom_mode == "inproc":
                self.mp.mirror.refresh()
            if self.mp.mirror.geom.version != self.version and not self._still_good(pp):
                why = "Planning Scene đã đổi trong lúc lập trước"
            dq = np.abs(self.mp.arm_q() - self.q)
            if not why and np.any(dq > PREFETCH_TOL):
                why = f"tư thế thật lệch tư thế giả định {np.degrees(dq.max()):.1f}°"
        if why:
            builtins.print(f"  (bỏ kết quả lập trước: {why}; lập lại)")
            return None
        builtins.print(f"  (dùng kết quả lập trước: tính {self.t_used:.1f} s, chờ thêm {waited:.1f} s)")
        return self.gen, self.first, self.cnt


class PickAccess:
    """Mixin của PickPlace."""

    # ------------------------------------------------ độ rơ hộp số J1
    # Trục J1 thẳng đứng nên trọng lực không ép bánh răng về phía nào; encoder nằm ở motor nên không thấy độ rơ. Đầu công cụ
    # lệch ~2 mm (0.27°) tuỳ J1 vào đích theo chiều nào, mà null-space lại làm J1 đổi chiều ngay trong đoạn hạ. Cách khử:
    # đoạn đi xa dừng ở J1 = đích − j1_takeup, quay chậm nốt j1_takeup (luôn cùng chiều), rồi hạ xuống với J1 đứng yên
    # (gần tư thế duỗi không khoá được thì J1 chỉ được quay tiếp theo chiều đó).
    def j1_step(self):
        """Góc lấy rơ (rad, có dấu = chiều vào đích); 0 = tắt. Chỉ luật đi thẳng "cbf" khoá được khớp."""
        return math.radians(float(self.p.get("j1_takeup") or 0.0)) if self.line == "cbf" else 0.0

    @staticmethod
    def j1_sweep(q_to, step, n=5):
        """Các tư thế từ J1 = q_to − step tới q_to (gồm hai đầu), khớp khác giữ nguyên."""
        out = np.repeat(np.asarray(q_to, float)[None], n + 1, axis=0)
        out[:, J1] -= step * np.linspace(1.0, 0.0, n + 1)
        return list(out)

    def j1_sweep_ok(self, qs, excl):
        """Quãng lấy rơ nằm trong giới hạn khớp và cách vật cản >= d_s (đoạn đi xa phải tới được đầu quãng này)."""
        lim = math.radians(1.0)
        if not all(kin.Q_MIN[J1] + lim <= q[J1] <= kin.Q_MAX[J1] - lim for q in (qs[0], qs[-1])):
            return False
        d, coll, _ = self.mp.path_risk(np.asarray(qs), excl)
        return not coll and (d is None or d >= self.mp.cbf_params.d_safe)

    def precise_line(self, p, R, excl, start_q=None, partial=False, up=False, draft=False):
        """line_own giữ phía ăn khớp của J1: khoá J1; không được thì J1 chỉ quay theo chiều lấy rơ; không được nữa thì J1 tự do.
        draft: chỉ đang chọn tư thế; J1 phải tự do thì trả luôn đường nháp, ai chọn tư thế đó sẽ gọi line_own để có đường êm.
        up: đường lập ngược từ đích lên (lúc chạy thật sẽ đi ngược lại). Trả về (kết quả, có giữ được phía ăn khớp)."""
        step = self.j1_step()
        free = self.mp.line_own(FRAME, p, R, start_q=start_q, exclude=excl, partial=partial, quiet=not step)
        if not step or not free.ok:              # J1 tự do còn không đi được: khỏi tốn thời gian thử hai kiểu chặt hơn
            return free, False
        if draft and free.min_margin_deg < kin.M_HARD_DEG:
            return free, False                   # đã sát giới hạn khớp: khoá thêm J1 không cứu được, bên gọi để dành tư thế này
        sgn = (1 if step > 0 else -1) * (-1 if up else 1)
        best = None                              # khoá J1 đôi khi bắt J2, J7 đi vòng: khi đó J1 quay một chiều êm hơn
        for kw in ({"lock": (J1,)}, {"one_way": {J1: sgn}}):
            r = self.mp.line_own(FRAME, p, R, start_q=start_q, exclude=excl, give_up=GIVE_UP_M, **kw)
            if r.ok:
                back = float(back_deg(r.qs)[:6].sum())
                if best is None or back < best[0] - BACK_GAIN_DEG:
                    best = (back, r)
                if back <= BACK_GAIN_DEG:
                    break
        if best is not None:
            return best[1], True
        if draft:
            return free, False
        r = self.mp.line_own(FRAME, p, R, start_q=start_q, exclude=excl, partial=partial)
        return (r if r.ok else free), False

    def _cand_sols(self, cands, excl, grasp=None):
        tries = 6 if len(cands) > 3 else 16
        ghosts = self.low_ghosts(excl)
        fold = elbow_fold() and grasp is not None                # chỉ ở chỗ gắp: chỗ thả sát đế, dáng gập sâu vướng khâu 1

        def solve(c, n=None):
            dn = np.asarray(c[3], float) / 1000.0
            if fold:                         # TRAC-IK trả nghiệm gần hạt giống: phải gieo thêm quanh dáng gập, không thì hiếm khi gặp
                bx, by = self.base_xy_mm()
                sd = np.radians(FOLD_DEG)
                sd[0] += math.atan2(c[3][1] - by, c[3][0] - bx)
                a = self.mp.solve_ik(FRAME, dn, c[1], tries=max((n or tries) // 2, 2), seed=np.clip(sd, kin.Q_MIN, kin.Q_MAX), perturb=0.5, all_solutions=True,
                                     ghosts=ghosts) or []
                b = self.mp.solve_ik(FRAME, dn, c[1], tries=max((n or tries) // 2, 2), perturb=1.0, all_solutions=True, ghosts=ghosts) or []
                return [q for p in itertools.zip_longest(a, b) for q in p if q is not None]
            return self.mp.solve_ik(FRAME, dn, c[1], tries=n or tries, perturb=1.0, all_solutions=True, ghosts=ghosts) or []

        if self.line == "moveit":
            for c in cands:
                yield c, solve(c)
            return
        t_end = time.time() + DEFER_TIME_S
        n_rank = 6 if tries > 6 else 4

        def score(c, n=None):
            sols = solve(c, n)
            if not sols:
                return None
            ranked = self.mp.rank_solutions(
                sols[: max(n_rank, 6) if n == 16 else n_rank], exclude=excl, with_score=True, top=RANK_TOP,
                **(dict(extra=kin.fold_penalty) if fold else {})
            )
            _, tier, pen, info = ranked[0]
            if fold:
                info = dict(info, j3_deg=math.degrees(ranked[0][0][2]))
            if grasp is not None:
                info = dict(info, lever_mm=grasp.lever_mm(c[1], c[3]))
                if grasp.axes is not None:
                    info["grasp_deg"] = kin.grasp_misalignment_deg(c[1], grasp.axes)
                    pen += kin.grasp_penalty(info["grasp_deg"])
                if grasp.auto:
                    pen += kin.com_penalty(info["lever_mm"])
            return tier, pen, c, [r[0] for r in ranked], info

        kind = grasp.kind if grasp is not None else (lambda _R: "")
        n_ok, n_seen = {}, {}
        for c in cands:
            n_ok[kind(c[1])] = n_seen[kind(c[1])] = 0

        def enough(k):                       # nhiều kiểu gắp: không sa lầy ở một kiểu không với tới
            return n_ok[k] >= EVAL_FIRST or (len(n_ok) > 1 and n_seen[k] >= EVAL_CAP)

        scored, rest, missed, good, any0 = [], list(cands), [], False, False
        t_score = time.time() + SCORE_S
        while rest:
            if good and len(n_ok) == 1 and time.time() > t_score:
                break
            short = {k for k in n_ok if not enough(k)}
            i = next((i for i, c in enumerate(rest) if kind(c[1]) in short), None)
            if i is None:                    # mọi kiểu đã đủ: chỉ xét thêm khi chưa có hướng nào tốt
                if good or time.time() >= t_end:
                    break
                i = 0
            c = rest.pop(i)
            n_seen[kind(c[1])] += 1
            sc = score(c, EVAL_TRIES if len(n_ok) > 1 else None)
            if sc is not None:
                n_ok[kind(c[1])] += 1
                scored.append(sc)
                good |= sc[0] == 0 and sc[4]["margin_deg"] >= kin.M_GOOD_DEG
            elif len(n_ok) > 1:
                missed.append(c)             # vòng đầu gieo IK ít lần: còn cơ hội ở lượt sau, với đủ số lần gieo
        rest += missed
        scored.sort(key=lambda s: s[:2])
        if len(scored) > 1:
            b = scored[0][4]
            print(
                f"  (chấm điểm {len(scored)} hướng; tốt nhất: khớp cách giới hạn {b['margin_deg']:.0f}°, "
                f"đổi dáng {math.degrees(b['shape_rad']):.0f}°, khâu cách nhau ≥ {b['self_mm']:.0f} mm, "
                + (
                    f"thân tay cách vật cản {b['obst_mm']:.0f} mm"
                    if b["obst_mm"] < 59.5
                    else "thân tay cách vật cản ≥ 60 mm"
                )
                + (f", gập J3 {b['j3_deg']:.0f}°" if "j3_deg" in b else "")
                + (f", kẹp lệch mặt vật {b['grasp_deg']:.0f}°" if "grasp_deg" in b else "")
                + (f", đòn trọng tâm {b['lever_mm']:.0f} mm)" if "lever_mm" in b else ")")
            )
        if grasp is not None and grasp.auto:
            for k in n_ok:
                s = next((s for s in scored if kind(s[2][1]) == k), None)
                print(f"    gắp từ {KIND_NAME[k]}: xét {n_seen[k]} hướng, {n_ok[k]} có nghiệm" + (
                    f", tốt nhất {s[1]:.2f} điểm phạt{' (sát giới hạn khớp)' if s[0] else ''}: khớp {s[4]['margin_deg']:.0f}°, "
                    f"đổi dáng {math.degrees(s[4]['shape_rad']):.0f}°, vật cản {s[4]['obst_mm']:.0f} mm, đòn {s[4]['lever_mm']:.0f} mm"
                    if s else ""))
        deferred = [s for s in scored if s[0] > 0]
        for s in scored:
            if s[0] == 0:
                any0 = True
                yield s[2], s[3]
        for c in rest:
            sc = score(c)
            if sc is None:
                continue
            if sc[0] == 0 or time.time() > t_end:
                any0 |= sc[0] == 0
                yield sc[2], sc[3]
            else:
                deferred.append(sc)
        if not any0 and tries < 16 and deferred:
            print("  (chưa có hướng nào có mọi khớp cách giới hạn >= 8°: tìm lại nghiệm IK kỹ hơn)")
            for c in cands:
                sc = score(c, 16)
                if sc is not None and sc[0] == 0:
                    yield sc[2], sc[3]
        if deferred:
            print(
                f"  (không còn hướng nào có mọi khớp cách giới hạn >= {kin.M_HARD_DEG:.0f}°; thử {len(deferred)} "
                "hướng còn lại, điểm tốt trước)"
            )
            for s in sorted(deferred, key=lambda s: s[:2]):
                yield s[2], s[3]

    def prefetch(self, cands, what, after_mm, q, finger_mm, excl=None, grasp=None, ghost_ids=()):
        if not self.use_prefetch or self.line == "moveit":
            return None
        v = max(FINGER_MIN_MM, min(finger_mm, FINGER_MAX_MM)) / 1000.0
        names = set(self.mp.joint_values())
        joints = {n: v for n in (FINGER, FINGER_MIMIC) if n in names}
        return Prefetch(
            self, cands, what, after_mm, q, joints,
            excl=excl, grasp=grasp, ghost_ids=ghost_ids,
        )

    def access_options(self, cands, what, after_mm, cnt, excl=None, grasp=None):
        excl = tuple(self.excl if excl is None else excl)
        weak = []
        lazy, siblings, final = [], [], [False]
        t_turn = time.time() + TURN_S
        t_open = [time.time() + SEARCH_S]    # hết giờ tìm tư thế tốt hẳn; không tính lúc bên gọi đang chạy robot
        fn_goal = self.mp.dist_fn(excl) if self.line == "cbf" else None
        auto = grasp is not None and grasp.auto

        def stop(R):                         # kiểu gắp này đã hỏng đủ số lần lập đường xa
            return cnt.by_kind.get(grasp.kind(R) if auto else "", 0) >= self.max_plan_fail


        def cand_iter():
            flat, skew = grasp.split_flat(cands) if grasp is not None else (cands, [])
            if flat:
                yield from self._cand_sols(flat, excl, grasp=grasp)
            if skew:
                if flat:
                    print("  CẢNH BÁO: không hướng kẹp phẳng nào dùng được, xét các hướng kẹp LỆCH mặt vật (ngón tì lên cạnh)")
                yield from self._cand_sols(skew, excl, grasp=grasp)
            final[0] = True
            if lazy:
                print(f"  (xét {len(lazy)} hướng đã hoãn vì điểm đích cách vật cản < d_s)")
                yield from lazy
            yield from siblings

        for c_, sols in cand_iter():
            label, Rc, p_up_mm, p_dn_mm, data = c_
            cnt.n_ik += bool(len(sols)) and not final[0]
            if stop(Rc):
                if all(stop(c[1]) for c in cands):
                    break                    # mọi kiểu đã hết lượt: không giải IK thêm cho các hướng còn lại
                continue
            up = np.asarray(p_up_mm, float) / 1000.0
            dn = np.asarray(p_dn_mm, float) / 1000.0
            queue = [(q, False) for q in sols[: 3 if len(cands) > 3 else 6]]
            qi = 0

            def polish(q_dn, polished):
                if self.line != "cbf" or polished:
                    return
                r = self.mp.polish_clearance(q_dn, exclude=excl)
                if r is not None:
                    print(
                        f"    -> nắn tư thế dư: khoảng cách tại {what} {r[1] * 1000:.0f} -> "
                        f"{r[2] * 1000:.0f} mm, xét lại"
                    )
                    queue.append((r[0], True))

            ready = max((w for w in weak if w[0] >= WEAK_OK_DEG and not stop(w[1][2])), key=lambda w: w[0], default=None)
            if ready is not None and time.time() > t_open[0]:
                print(f"  (đã tìm {SEARCH_S:.0f} s: dùng tư thế để dành, khớp cách giới hạn {ready[0]:.0f}°)")
                weak.remove(ready)
                opt = self._complete(ready[1], after_mm, excl, weak)
                if opt is not None:
                    t = time.time()
                    yield opt
                    t_open[0] += time.time() - t
            deferred_here, turning = [], []      # turning: J1 phải đổi chiều khi hạ -> nhường các nghiệm khác của CÙNG hướng kẹp
            while qi < len(queue):
                q_dn, polished = queue[qi]
                qi += 1
                if fn_goal is not None and not final[0] and not polished:
                    d_goal = min((x.d for x in fn_goal(q_dn)), default=1.0)
                    if d_goal < self.mp.cbf_params.d_safe:
                        deferred_here.append(q_dn)
                        continue
                after_ok, approach_path, approach_info, approach_goal, j1_note = None, None, None, None, ""
                lift = (None, None)
                if self.line != "moveit":
                    r_up, kept = self.precise_line(up, Rc, excl, start_q=q_dn, up=True, draft=True)
                    cnt.tried += 1
                    if r_up.ok and r_up.min_margin_deg < kin.M_HARD_DEG:
                        # loại ngay, khỏi tính đường nhấc và các kiểu giữ J1 (30/12: ~4 s một tư thế, CPU bận ~15 s); thật sự phải dùng thì _complete tính đủ
                        pm, why_w = r_up.min_margin_deg, ""
                        ok_r, why_r = self.mp.robust_valid(q_dn, ignore=excl, ghosts=self.low_ghosts(excl))
                        d_up = (r_up.info or {}).get("d_min")
                        print(f"  tư thế thứ {cnt.tried} ({label}): sát giới hạn khớp ({pm:.0f}°) -> để dành")
                        if not ok_r:                         # cùng thứ bậc với các tư thế để dành khác ở dưới
                            pm, why_w = pm - 1000.0, why_r
                        elif d_up is not None and d_up < self.mp.cbf_params.d_safe - 1e-4:
                            pm = d_up * 1000 - 500.0
                        weak.append((pm, (cnt.tried, label, Rc, p_up_mm, p_dn_mm, data, r_up.qs[-1], list(reversed(r_up.qs)), r_up,
                                          (dn, Rc), None, (None, None), DRAFT_NOTE), why_w))
                        left = [q for q, done in queue[qi:] if not done]
                        if left and not final[0]:
                            siblings.append((c_, left))      # nghiệm khác của cùng hướng kẹp thường cũng sát giới hạn: xét sau các hướng khác
                            break
                        continue
                    if not r_up.ok:
                        print(
                            f"  tư thế thứ {cnt.tried} ({label}): đi thẳng tới {what} chỉ được "
                            f"{r_up.fraction * 100:.0f} % ({r_up.reason})"
                        )
                        rest = [q for q, done in queue[qi:] if not done]
                        if rest and not final[0] and r_up.reason.startswith(OUT_OF_REACH):
                            siblings.append((c_, rest))      # nghiệm khác của cùng hướng kẹp chỉ cứu được 9 % số lần: xét sau các hướng khác
                            break
                        continue
                    ok_r, why_r = self.mp.robust_valid(q_dn, ignore=excl, ghosts=self.low_ghosts(excl))
                    q_up = r_up.qs[-1]
                    approach_path = list(reversed(r_up.qs))
                    approach_info = r_up
                    approach_goal = (dn, Rc)
                    if kept:
                        sweep = self.j1_sweep(q_up, self.j1_step())
                        if self.j1_sweep_ok(sweep, excl):
                            q_up, approach_path = sweep[0], sweep[:-1] + approach_path
                            j1_note = ""
                        else:
                            j1_note = "không đủ chỗ quay lấy rơ J1"
                    else:
                        j1_note = TURN_NOTE if self.j1_step() else ""
                    f_dn = 1.0
                else:
                    q_up = self.mp.solve_ik(FRAME, up, Rc, tries=3, seed=q_dn, perturb=0.1)
                    if q_up is None:
                        continue
                    cnt.tried += 1
                    f_dn = self.mp.cartesian_fraction(FRAME, dn, Rc, q_up)
                if f_dn >= 0.999 and after_mm is not None:
                    a_v = np.asarray(after_mm, float)
                    if self.line != "moveit":
                        r_af = self.mp.line_own(FRAME, dn + a_v / 1000.0, Rc, start_q=q_dn, exclude=excl)
                        f_af = r_af.fraction if not r_af.ok else 1.0
                        lift = (list(r_af.qs), r_af) if r_af.ok else (None, None)
                    else:
                        f_af = self.mp.cartesian_fraction(FRAME, dn + a_v / 1000.0, Rc, q_dn)
                    a_ok = (
                        np.linalg.norm(a_v)
                        if f_af >= 0.999
                        else f_af * np.linalg.norm(a_v) - 5.0
                    )
                    if a_ok < self.p["min_lift"]:
                        print(
                            f"  tư thế thứ {cnt.tried} ({label}): tới {what} được nhưng nhấc thẳng chỉ "
                            f"{max(a_ok, 0):.0f} mm (cần >= {self.p['min_lift']} mm)"
                        )
                        continue
                    after_ok = min(a_ok, np.linalg.norm(a_v))
                if f_dn >= 0.999:
                    opt = (
                        cnt.tried, label, Rc, p_up_mm, p_dn_mm, data, q_up,
                        approach_path, approach_info, approach_goal, after_ok, lift, j1_note,
                    )
                    if self.line != "moveit":
                        pm = min(r_up.min_margin_deg, r_af.min_margin_deg if after_mm is not None else 180.0)
                        if not ok_r:
                            print(f"  tư thế thứ {cnt.tried} ({label}): sát mép va chạm tại {what} ({why_r}) -> để dành")
                            weak.append((pm - 1000.0, opt, why_r))
                            polish(q_dn, polished)
                            continue
                        if pm < kin.M_HARD_DEG:
                            print(f"  tư thế thứ {cnt.tried} ({label}): sát giới hạn khớp ({pm:.0f}°) -> để dành")
                            weak.append((pm, opt, ""))
                            continue
                        mm = [
                            r.min_manip
                            for r in (r_up, r_af if after_mm is not None else None)
                            if r is not None and r.min_manip > 0
                        ]
                        mr = min(mm, default=math.inf) / kin.W_HOME
                        if mr < kin.MANIP_MIN_REL:
                            print(f"  tư thế thứ {cnt.tried} ({label}): gần kỳ dị (w={mr * 100:.0f}%) -> để dành")
                            weak.append((pm - 200.0, opt, ""))
                            continue
                        if self.line == "cbf":
                            ds = self.mp.cbf_params.d_safe
                            dm = [
                                r.info.get("d_min")
                                for r in (r_up, r_af if after_mm is not None else None)
                                if r is not None and r.info
                            ]
                            dm = min([d for d in dm if d is not None], default=None)
                            if dm is not None and dm < ds - 1e-4:
                                print(
                                    f"  tư thế thứ {cnt.tried} ({label}): cách vật cản {dm * 1000:.0f} mm "
                                    f"< d_s {ds * 1000:.0f} mm -> để dành"
                                )
                                weak.append((dm * 1000 - 500.0, opt, ""))
                                polish(q_dn, polished)
                                continue
                    if grasp is not None and grasp.place_ok is not None and not grasp.place_ok(Rc, p_dn_mm):
                        print(f"  tư thế thứ {cnt.tried} ({label}): cầm kiểu này không với tới chỗ thả -> để dành")
                        weak.append((-2000.0, opt, ""))
                        break
                    if j1_note:
                        turning.append(opt)
                        if time.time() > t_turn:
                            left = [q for q, done in queue[qi:] if not done]
                            if left and not final[0]:
                                siblings.append((c_, left))      # chưa xét, để dành phòng khi tư thế này không tới được
                            break
                        continue
                    t = time.time()
                    yield opt
                    t_open[0] += time.time() - t
                    if stop(Rc):
                        break
                    continue
                print(f"  tư thế thứ {cnt.tried} ({label}): đi thẳng tới {what} chỉ được {f_dn * 100:.0f} %")
            for opt in turning:
                if stop(Rc):
                    break
                t = time.time()
                yield self._quiet_approach(opt, excl)
                t_open[0] += time.time() - t
                t_turn += time.time() - t
            if deferred_here:
                lazy.append((c_, deferred_here))
        for pm, opt, why in sorted(weak, key=lambda w: -w[0]):
            if stop(opt[2]):
                continue
            opt = self._complete(opt, after_mm, excl)
            if opt is None:
                continue
            if pm < -1900:
                print("  CẢNH BÁO: dùng kiểu cầm chưa tìm được nghiệm IK ở chỗ thả")
            elif pm < -700:
                print(f"  CẢNH BÁO: dùng tư thế sát mép va chạm ({why})")
            elif pm < -400:
                print(f"  CẢNH BÁO: dùng tư thế đoạn thẳng cách vật cản < d_s ({pm + 500:.0f} mm)")
            yield opt

    def _complete(self, opt, after_mm, excl, weak=None):
        """Tư thế để dành sớm vì sát giới hạn khớp: tính nốt đường hạ giữ J1 và đường nhấc. None = không dùng được
        (weak: còn đang tìm, tư thế hoá ra quá sát vật cản thì trả lại danh sách để dành)."""
        if opt[12] != DRAFT_NOTE:
            return opt
        n, label, Rc, p_up_mm, p_dn_mm, data, path = opt[:6] + (opt[7],)
        q_dn, up, dn = path[-1], np.asarray(p_up_mm, float) / 1000.0, np.asarray(p_dn_mm, float) / 1000.0
        r_up, kept = self.precise_line(up, Rc, excl, start_q=q_dn, up=True)
        if not r_up.ok:
            return None
        ds, dists = self.mp.cbf_params.d_safe, [(r_up.info or {}).get("d_min")]
        q_up, path, note = r_up.qs[-1], list(reversed(r_up.qs)), TURN_NOTE if self.j1_step() else ""
        if kept:
            sweep = self.j1_sweep(q_up, self.j1_step())
            note = "không đủ chỗ quay lấy rơ J1"
            if self.j1_sweep_ok(sweep, excl):
                q_up, path, note = sweep[0], sweep[:-1] + path, ""
        after_ok, lift = None, (None, None)
        if after_mm is not None:
            a_v = np.asarray(after_mm, float)
            r_af = self.mp.line_own(FRAME, dn + a_v / 1000.0, Rc, start_q=q_dn, exclude=excl)
            full = float(np.linalg.norm(a_v))
            after_ok = full if r_af.ok else min(full, r_af.fraction * full - 5.0)
            if after_ok < self.p["min_lift"]:
                print(f"  tư thế thứ {n} ({label}): nhấc thẳng chỉ {max(after_ok, 0):.0f} mm (cần >= {self.p['min_lift']} mm), bỏ")
                return None
            if r_af.ok:
                lift = (list(r_af.qs), r_af)
                dists.append((r_af.info or {}).get("d_min"))
        out = (n, label, Rc, p_up_mm, p_dn_mm, data, q_up, path, r_up, opt[9], after_ok, lift, note)
        d = min([x for x in dists if x is not None], default=None)
        if self.line == "cbf" and d is not None and d < ds - 1e-4:
            if weak is not None:
                weak.append((d * 1000 - 500.0, out, ""))
                return None
            print(f"  CẢNH BÁO: dùng tư thế đoạn thẳng cách vật cản < d_s ({d * 1000:.0f} mm)")
        return out

    def _quiet_approach(self, opt, excl):
        """Tư thế được chọn đang mang đường nháp (precise_line draft): lập lại đường ít đổi chiều khớp để chạy thật. Không được thì giữ đường nháp."""
        Rc, p_up, path = opt[2], np.asarray(opt[3], float) / 1000.0, opt[7]
        if self.line == "moveit" or not path or opt[12] != TURN_NOTE:
            return opt
        r = self.mp.line_own(FRAME, p_up, Rc, start_q=path[-1], exclude=excl)
        d = (r.info or {}).get("d_min")
        if (not r.ok or r.min_margin_deg < kin.M_HARD_DEG or 0 < r.min_manip < kin.MANIP_MIN_REL * kin.W_HOME
                or (self.line == "cbf" and d is not None and d < self.mp.cbf_params.d_safe - 1e-4)):
            return opt
        return opt[:6] + (r.qs[-1], list(reversed(r.qs)), r) + opt[9:]

    def access(self, cands, speed, what, after_mm=None, pre=None, grasp=None):
        """Chọn tư thế rồi đưa tay tới điểm chờ. Robot đứng yên suốt lúc tìm tư thế (0.7 s tới hơn 10 s) nên phần đó chạy ở luồng nền, luồng này canh vật động.
        Trước lượt 3 (31/12/2026) chỉ canh lúc lập đường và lúc chờ: vật lao vào lúc đang tìm tư thế là chạm (robot ảo 3/3 lần, test/exp_search.sh)."""
        self.vision.require(f"tới {what}")
        seen = self.mp.mark()
        stay = self._global_excl(self.excl, self._ghost_ids)                 # né tại chỗ thì vật sắp gắp vẫn là vật cản
        taken = self.mp.guarded(lambda: pre.take(self), stay)[0] if pre is not None else None
        if taken is not None:
            gen, first, cnt = taken
            options = itertools.chain([first] if first is not None else [], gen)
        else:
            cnt = new_count()
            options = self.access_options(cands, what, after_mm, cnt, excl=self.excl, grasp=grasp)

        while True:
            opt = self.mp.guarded(lambda: next(options, None), stay)[0]
            if opt is None:
                break
            n, label, Rc, p_up_mm, p_dn_mm, data, q_up, path, r_up, goal, a_ok, lift, j1_note = opt
            self.approach_path, self.approach_info, self.approach_goal, self.after_ok_mm = path, r_up, goal, a_ok
            self.lift_path, self.lift_info = lift
            print(f"  chọn tư thế thứ {n} ({label}): đi thẳng tới {what} hợp lệ 100 %")
            if j1_note:
                print(f"    ({j1_note}: đầu công cụ có thể lệch thêm khoảng 2 mm do độ rơ)")
            self._note_plans(what, opt, self.mp.arm_q())
            code = self.go_retry(q_up, speed)
            if code == MoveItErrorCodes.SUCCESS:
                return Rc, np.asarray(p_up_mm, float), np.asarray(p_dn_mm, float), data
            cnt.last_err = ERR.get(code, code)
            cnt.plan_fail += 1
            k = grasp.kind(Rc) if grasp is not None else ""
            cnt.by_kind[k] = cnt.by_kind.get(k, 0) + 1
            print(f"    -> {self.glob_name()} không đưa được tay tới tư thế này ({cnt.last_err}), thử tư thế kế tiếp")
        self.mp.mark(seen)                                                   # hỏng thì chờ cảnh khác cảnh lúc BẮT ĐẦU tìm
        tried, plan_fail, last_err, n_ik = cnt.tried, cnt.plan_fail, cnt.last_err, cnt.n_ik
        if plan_fail:
            raise PlanFail(
                f"có tư thế đi thẳng tới {what} được, nhưng {self.glob_name()} không đưa được tay tới điểm chờ "
                f"({plan_fail} tư thế, lỗi cuối: {last_err})"
            )
        if n_ik == 0:
            raise Fail(
                f"không có nghiệm IK không va chạm tại {what} cho {len(cands)} hướng đã thử (chạm vật cản/bàn hoặc ngoài tầm với)"
            )
        if tried == 0:
            raise Fail(f"có nghiệm IK tại {what} nhưng không suy ra được tư thế điểm chờ cùng nhánh")
        raise Fail(f"không có tư thế nào đi thẳng tới {what} mà không va chạm (đã thử {tried})")

    def _far_s(self, q_from, q_to):
        """Thời lượng (s) đoạn đi xa: đường đã lập trước nếu đúng đích này, chưa có thì đường khớp thẳng (ngắn nhất có thể)."""
        p = self.mp._prepared
        ok = p is not None and np.allclose(p["q"], q_to, atol=1e-6) and np.max(np.abs(np.asarray(p["q0"]) - q_from)) < 0.05
        return self.mp.path_s(p["r"].qs if ok else np.array([q_from, q_to], float), self.p["speed"])

    def _note_plans(self, what, opt, q_from):
        """Đã chọn tư thế gắp / thả: báo đồng hồ thời lượng các đoạn sắp chạy. Chỉ để hiển thị, lỗi ở đây không được chặn robot."""
        try:
            q_up, path, lift, v = opt[6], opt[7], opt[11][0], self.p["speed_slow"]
            t = self.timer
            t.plan_ahead("approach" if what == "vật" else "carry", self._far_s(q_from, q_up))
            t.plan_ahead("descend" if what == "vật" else "lower", self.mp.path_s(path, v))
            if what == "vật":
                t.plan_ahead("lift", self.mp.path_s(lift, v))
            else:
                t.plan_ahead("retreat", self.mp.path_s(path, v))       # rút ngược lại đúng đoạn vừa hạ
                t.plan_ahead("home", self.mp.path_s(np.array([q_up, np.zeros(len(ARM_JOINTS))], float), self.p["speed"]))
        except Exception:  # noqa: BLE001
            pass
