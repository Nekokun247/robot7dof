"""Khoảng cách và kiểm tra va chạm NGAY TRONG CHƯƠNG TRÌNH (thư viện coal, kế thừa hpp-fcl), thay cho hai dịch vụ
/scene_tools/compute_distances và /scene_tools/check_states.

Vì sao: mỗi lần gọi dịch vụ ROS tốn ~2.5 ms (phần lớn là đường đi của tin nhắn), một lần gắp–thả gọi ~4000 lần.
Tính tại chỗ: ~0.1–0.3 ms một trạng thái.

Mô hình hình học lấy đúng nguồn mà MoveIt dùng, nên kết quả trùng với scene_tools (kiểm chứng: test/geom_xcheck.py):
  - robot: robot_description của move_group (URDF, mesh va chạm, giới hạn khớp);
  - vật cản, vật đang cầm, ma trận va chạm cho phép (ACM, gồm các cặp SRDF đã tắt): dịch vụ /get_planning_scene,
    đọc lại khi có tin trên /monitored_planning_scene (vật cản thêm / dời / xoá, gắn / tháo vật) hoặc khi gọi invalidate();
  - khớp ngoài nhóm arm (ngón kẹp): lấy từ /joint_states hiện tại.
Quy tắc giống scene_tools.cpp:
  - robot–vật cản: chỉ các khâu do nhóm arm làm chuyển động (+ vật gắn trên chúng), lọc theo ACM;
  - khâu–khâu: các cặp SRDF không tắt + luôn xét SELF_PAIRS; vật đang cầm được chạm touch_links;
  - ignore: "id" bỏ mọi cặp dính tới id; "a:b" chỉ bỏ cặp a–b.
Tăng tốc: lọc cặp bằng mặt cầu bao (numpy), rồi bằng khoảng cách hai bao lồi (GJK, ~3 µs, luôn <= khoảng cách thật
vì bao lồi chứa mesh); chỉ tính mesh–mesh chính xác cho cặp có bao lồi nằm trong ngưỡng.
Lõi C++ (gói robot7dof_geom_cpp, 17/12): nếu có, mọi truy vấn (distances, clear_of, valid, check, khoảng cách tới vật
cản động) chạy trong C++ và nhả GIL; Python chỉ còn dựng mô hình / danh sách cặp (một lần mỗi phiên bản cảnh) và FK.
ROBOT7DOF_GEOM_CPP=0 dùng bản Python (cùng quy tắc, dùng làm chuẩn kiểm chéo: test/test_geom.py).
"""
import math
import os
import threading
import time
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import numpy as np

try:
    import coal
    HAVE_COAL = True
except ImportError:          # pragma: no cover - báo ở MovePose, quay về dịch vụ scene_tools
    coal = None
    HAVE_COAL = False

try:                         # lõi C++ (robot7dof_geom_cpp); import coal TRƯỚC để libcoal.so đã nạp
    from robot7dof_geom_cpp import Kernel as _CoreKernel
except ImportError:          # pragma: no cover - chưa build gói C++: chạy bản Python
    _CoreKernel = None


def cpp_enabled():
    return _CoreKernel is not None and os.environ.get("ROBOT7DOF_GEOM_CPP", "1") != "0"

# giống tham số mặc định self_pairs của scene_tools.cpp
SELF_PAIRS = [
    ("link5", "link0"), ("link5", "link1"), ("link5", "link2"), ("link5", "base_link"), ("link6", "link0"),
    ("link6", "link1"), ("link6", "link2"), ("link6", "base_link"), ("tool_link", "link0"), ("tool_link", "link1"),
    ("tool_link", "link2"), ("tool_link", "base_link"), ("left_link", "link0"), ("left_link", "link1"),
    ("left_link", "link2"), ("right_link", "link0"), ("right_link", "link1"), ("right_link", "link2"),
    ("link4", "link0"), ("link4", "link1"), ("link4", "base_link"), ("link3", "base_link")]

BIG = 1e9


# ------------------------------------------------------------------ toán nhỏ
def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_mat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axis_rot(a, q):
    a = a / (np.linalg.norm(a) or 1.0)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * (K @ K)


def T_of(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def pose_T(pose):
    o, p = pose.orientation, pose.position
    if o.x == 0 and o.y == 0 and o.z == 0 and o.w == 0:
        return T_of(np.eye(3), [p.x, p.y, p.z])
    return T_of(quat_mat(o.x, o.y, o.z, o.w), [p.x, p.y, p.z])


def resolve(uri):
    if uri.startswith("package://"):
        from ament_index_python.packages import get_package_share_directory
        pkg, rel = uri[len("package://"):].split("/", 1)
        return os.path.join(get_package_share_directory(pkg), rel)
    if uri.startswith("file://"):
        return uri[len("file://"):]
    return uri


# ------------------------------------------------------------------ hình học một vật thể
class Body:
    """Một hình va chạm: hình chính xác (shape) + bao lồi (hull) + mặt cầu bao (c, r trong hệ của hình)."""
    __slots__ = ("shape", "hull", "c", "r", "T", "owner", "name", "kind", "spec")

    def __init__(self, shape, T_local, owner, name, kind, hull=None, spec=None):
        self.shape, self.T, self.owner, self.name, self.kind = shape, T_local, owner, name, kind
        self.spec = spec             # mô tả để dựng lại hình trong lõi C++: ("box", [x,y,z]) / ("mesh_file", path, scale) ...
        self.hull = hull if hull is not None else shape
        shape.computeLocalAABB()
        self.c = np.array(shape.aabb_center, float)
        self.r = float(shape.aabb_radius)


_MESH_CACHE = {}


def mesh_shape(path, scale=(1.0, 1.0, 1.0)):
    key = (path, tuple(scale))
    if key not in _MESH_CACHE:
        m = coal.MeshLoader().load(path, np.asarray(scale, float))
        _MESH_CACHE[key] = _as_convex_if_possible(m)
    return _MESH_CACHE[key]


def _as_convex_if_possible(m):
    """(hình chính xác, bao lồi). Mesh đã lồi (thể tích = thể tích bao lồi, như các mesh va chạm đã giản lược của
    robot) -> dùng luôn bao lồi làm hình chính xác: GJK ~3–8 µs thay cho duyệt cây tam giác 100–400 µs, và đo
    đúng cả khi một hình nằm lọt trong hình kia (mesh rỗng chỉ đo mặt -> báo khoảng cách dương)."""
    m.buildConvexRepresentation(True)
    vm, vh = abs(m.computeVolume()), abs(m.convex.computeVolume())
    c = m.convex                         # (mỗi lần đọc thuộc tính convex là một đối tượng Python mới: giữ một bản)
    if vh > 0 and abs(vm - vh) <= 1e-3 * vh:
        return c, c
    return m, c


def mesh_from_msg(msh):
    v = np.array([[p.x, p.y, p.z] for p in msh.vertices], float)
    t = np.array([list(tr.vertex_indices) for tr in msh.triangles], int)
    m = coal.BVHModelOBBRSS()
    m.beginModel(len(t), len(v))
    m.addVertices(v)
    m.addTriangles(t)
    m.endModel()
    return _as_convex_if_possible(m)


def _spec_key(b):
    """Khoá so sánh hình của một thân (hình cơ bản: loại + kích thước; mesh: nội dung)."""
    s = b.spec
    if s is None:
        return None
    if s[0] == "mesh":
        return s[0], hash(np.asarray(s[1], float).round(5).tobytes()), hash(np.asarray(s[2]).tobytes())
    if s[0] == "mesh_file":
        return s[0], s[1], tuple(float(v) for v in s[2])
    return s[0], tuple(round(float(v), 5) for v in s[1])


def primitive_spec(kind, dims):
    """SolidPrimitive -> mô tả cho lõi C++ (cùng tham số như primitive_shape)."""
    if kind == 1:
        return ("box", [float(d) for d in dims[:3]])
    if kind == 2:
        return ("sphere", [float(dims[0])])
    if kind in (3, 4):
        return ("cylinder" if kind == 3 else "cone", [float(dims[1]), float(dims[0])])
    return None


def primitive_shape(kind, dims):
    """SolidPrimitive -> hình coal. BOX=1 [x,y,z], SPHERE=2 [r], CYLINDER=3 [h,r], CONE=4 [h,r]."""
    if kind == 1:
        return coal.Box(*[float(d) for d in dims[:3]])
    if kind == 2:
        return coal.Sphere(float(dims[0]))
    if kind == 3:
        return coal.Cylinder(float(dims[1]), float(dims[0]))
    if kind == 4:
        return coal.Cone(float(dims[1]), float(dims[0]))
    return None


def object_bodies(co, owner, kind):
    """CollisionObject -> [Body] với T là tư thế hình trong hệ header.frame_id của vật."""
    T_obj = pose_T(co.pose)
    out = []
    for i, pr in enumerate(co.primitives):
        s = primitive_shape(pr.type, pr.dimensions)
        if s is None:
            continue
        Tp = pose_T(co.primitive_poses[i]) if i < len(co.primitive_poses) else np.eye(4)
        out.append(Body(s, T_obj @ Tp, owner, co.id, kind, spec=primitive_spec(pr.type, pr.dimensions)))
    for i, msh in enumerate(co.meshes):
        m, h = mesh_from_msg(msh)
        Tp = pose_T(co.mesh_poses[i]) if i < len(co.mesh_poses) else np.eye(4)
        V = np.array([[p.x, p.y, p.z] for p in msh.vertices], float).reshape(-1, 3)
        F = np.array([list(tr.vertex_indices) for tr in msh.triangles], np.int64).reshape(-1, 3)
        out.append(Body(m, T_obj @ Tp, owner, co.id, kind, hull=h, spec=("mesh", V, F)))
    return out


# ------------------------------------------------------------------ robot (URDF)
class RobotModel:
    def __init__(self, urdf_xml, arm_joints, resolver=None):
        resolver = resolver or resolve
        root = ET.fromstring(urdf_xml)
        self.arm = list(arm_joints)
        self.joints = []                   # theo thứ tự cây (cha trước con)
        children = {}
        parent_of = {}
        jinfo = {}
        for j in root.findall("joint"):
            name, typ = j.get("name"), j.get("type")
            par, ch = j.find("parent").get("link"), j.find("child").get("link")
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else [0, 0, 0])]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else [0, 0, 0])]
            ax = j.find("axis")
            axis = np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else np.array([1.0, 0, 0])
            mim = j.find("mimic")
            lim = j.find("limit")
            jinfo[name] = dict(name=name, type=typ, parent=par, child=ch, T0=T_of(rpy_mat(*rpy), xyz), axis=axis,
                               mimic=None if mim is None else (mim.get("joint"), float(mim.get("multiplier", 1)),
                                                               float(mim.get("offset", 0))),
                               lo=float(lim.get("lower", -BIG)) if lim is not None else -BIG,
                               hi=float(lim.get("upper", BIG)) if lim is not None else BIG)
            children.setdefault(par, []).append(name)
            parent_of[ch] = name
        links = [ln.get("name") for ln in root.findall("link")]
        roots = [ln for ln in links if ln not in parent_of]
        self.root = roots[0]
        stack = list(reversed(children.get(self.root, [])))
        while stack:
            jn = stack.pop()
            self.joints.append(jinfo[jn])
            stack.extend(reversed(children.get(jinfo[jn]["child"], [])))
        self.jinfo = jinfo
        self._dh = None
        self.lo = np.array([jinfo[j]["lo"] for j in self.arm])
        self.hi = np.array([jinfo[j]["hi"] for j in self.arm])
        # chain(link): 1 + chỉ số lớn nhất của khớp arm trên đường từ gốc tới khâu (0 = khâu đứng yên)
        self.chain = {self.root: 0}
        for J in self.joints:
            k = self.chain[J["parent"]]
            if J["name"] in self.arm:
                k = max(k, self.arm.index(J["name"]) + 1)
            self.chain[J["child"]] = k
        # hình va chạm
        self.bodies = []
        for ln in root.findall("link"):
            name = ln.get("name")
            for col in ln.findall("collision"):
                o = col.find("origin")
                xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else [0, 0, 0])]
                rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else [0, 0, 0])]
                T = T_of(rpy_mat(*rpy), xyz)
                g = col.find("geometry")
                s = hull = spec = None
                if g.find("mesh") is not None:
                    m = g.find("mesh")
                    sc = [float(v) for v in m.get("scale", "1 1 1").split()]
                    path = resolver(m.get("filename"))
                    s, hull = mesh_shape(path, sc)
                    spec = ("mesh_file", path, sc)
                elif g.find("box") is not None:
                    dims = [float(v) for v in g.find("box").get("size").split()]
                    s, spec = coal.Box(*dims), ("box", dims)
                elif g.find("cylinder") is not None:
                    c = g.find("cylinder")
                    rl = [float(c.get("radius")), float(c.get("length"))]
                    s, spec = coal.Cylinder(*rl), ("cylinder", rl)
                elif g.find("sphere") is not None:
                    r = float(g.find("sphere").get("radius"))
                    s, spec = coal.Sphere(r), ("sphere", [r])
                if s is not None:
                    self.bodies.append(Body(s, T, name, name, "link", hull=hull, spec=spec))

    def use_dh(self, fk_frames, base):
        """Tăng tốc FK: khâu do khớp arm thứ i dẫn được gắn cứng với hệ DH {i} của fk_frames(q) (kin.fk_frames, hệ
        {0} = base). Hằng số Cᵢ = (⁰Tᵢ)⁻¹ · (base→link_i) đo một lần và kiểm ở 3 bộ góc ngẫu nhiên; lệch thì không dùng."""
        rng = np.random.default_rng(0)
        Cs = None
        for _ in range(3):
            q = rng.uniform(np.maximum(self.lo, -3), np.minimum(self.hi, 3))
            X = self._urdf_poses(q, None)
            F = fk_frames(q)
            Xb_inv = np.linalg.inv(X[base])
            C = {}
            for i, jn in enumerate(self.arm):
                ch = self.jinfo[jn]["child"]
                C[ch] = (i + 1, np.linalg.inv(F[i + 1]) @ Xb_inv @ X[ch])
            if Cs is not None and any(np.abs(C[k][1] - Cs[k][1]).max() > 1e-9 for k in C):
                return False
            Cs = C
        self._dh = (fk_frames, base, Cs)
        return True

    def link_poses(self, q_arm, other=None):
        if self._dh is None:
            return self._urdf_poses(q_arm, other)
        fkf, base, C = self._dh
        F = fkf(q_arm)
        val = dict(other) if other else {}
        for n, v in zip(self.arm, q_arm):
            val[n] = float(v)
        X = {self.root: np.eye(4)}
        for J in self.joints:
            ch = J["child"]
            if ch in C:
                k, Ck = C[ch]
                X[ch] = X[base] @ F[k] @ Ck
                continue
            X[ch] = self._joint_step(X[J["parent"]], J, val)
        return X

    def _joint_step(self, Tp, J, val):
        T = Tp @ J["T0"]
        typ = J["type"]
        if typ in ("revolute", "continuous", "prismatic"):
            m = J["mimic"]
            q = m[1] * val.get(m[0], 0.0) + m[2] if m is not None else val.get(J["name"], 0.0)
            ax = J["axis"]
            if typ == "prismatic":
                T[:3, 3] += T[:3, :3] @ (ax / (np.linalg.norm(ax) or 1.0) * q)
            elif ax[0] == 0.0 and ax[1] == 0.0:
                c, s_ = math.cos(q), math.sin(q) * (1.0 if ax[2] > 0 else -1.0)
                c0, c1 = T[:3, 0].copy(), T[:3, 1].copy()
                T[:3, 0] = c * c0 + s_ * c1
                T[:3, 1] = -s_ * c0 + c * c1
            else:
                T[:3, :3] = T[:3, :3] @ axis_rot(ax, q)
        return T

    def _urdf_poses(self, q_arm, other=None):
        """Tư thế mọi khâu trong hệ gốc URDF (world). other: {tên khớp: giá trị} cho khớp ngoài arm."""
        val = dict(other) if other else {}
        for n, v in zip(self.arm, q_arm):
            val[n] = float(v)
        X = {self.root: np.eye(4)}
        for J in self.joints:
            T = X[J["parent"]] @ J["T0"]
            typ = J["type"]
            if typ in ("revolute", "continuous", "prismatic"):
                m = J["mimic"]
                q = m[1] * val.get(m[0], 0.0) + m[2] if m is not None else val.get(J["name"], 0.0)
                ax = J["axis"]
                if typ == "prismatic":
                    T[:3, 3] += T[:3, :3] @ (ax / (np.linalg.norm(ax) or 1.0) * q)
                elif ax[0] == 0.0 and ax[1] == 0.0:          # quay quanh ±z (mọi khớp của robot này): nhanh
                    c, s_ = math.cos(q), math.sin(q) * (1.0 if ax[2] > 0 else -1.0)
                    c0, c1 = T[:3, 0].copy(), T[:3, 1].copy()
                    T[:3, 0] = c * c0 + s_ * c1
                    T[:3, 1] = -s_ * c0 + c * c1
                else:
                    T[:3, :3] = T[:3, :3] @ axis_rot(ax, q)
            X[J["child"]] = T
        return X


# ------------------------------------------------------------------ ma trận va chạm cho phép
class ACM:
    """Như collision_detection::AllowedCollisionMatrix của MoveIt (đã kiểm trên move_group Jazzy): MỤC CẶP được xét trước,
    không có mục cặp mới dùng mục mặc định (SRDF <disable_default_collisions> + <enable_collisions>). Riêng danh sách
    bỏ qua của truy vấn (ignore "id") là bỏ HẲN mọi cặp dính tới id, bất kể mục cặp."""

    def __init__(self, entries=None, defaults=None, forced=None):
        self.e = dict(entries or {})
        self.d = dict(defaults or {})
        self.f = set(forced or ())

    @classmethod
    def from_msg(cls, m):
        e = {}
        for i, a in enumerate(m.entry_names):
            for j, b in enumerate(m.entry_names):
                if j < len(m.entry_values[i].enabled):
                    e[(a, b)] = bool(m.entry_values[i].enabled[j])
        return cls(e, dict(zip(m.default_entry_names, m.default_entry_values)))

    @classmethod
    def from_srdf(cls, srdf_xml):
        """ACM mà MoveIt dựng từ SRDF lúc khởi động (cảnh chưa có vật): mặc định -> bật lại cặp -> tắt cặp."""
        r = ET.fromstring(srdf_xml)
        e, d = {}, {}
        for x in r.findall("disable_default_collisions"):
            d[x.get("link")] = True
        for tag, val in (("enable_collisions", False), ("disable_collisions", True)):
            for x in r.findall(tag):
                a, b = x.get("link1"), x.get("link2")
                e[(a, b)] = e[(b, a)] = val
        return cls(e, d)

    def copy(self):
        return ACM(self.e, self.d, self.f)

    def entry(self, a, b):
        return self.e.get((a, b), self.e.get((b, a)))

    def allowed(self, a, b):
        """True: cho phép (bỏ qua cặp). False: phải kiểm. None: không có mục nào."""
        if a in self.f or b in self.f:
            return True
        en = self.entry(a, b)
        if en is not None:
            return en
        da, db = self.d.get(a), self.d.get(b)
        if da is not None or db is not None:
            if da is not None and db is not None:      # MoveIt: cả hai có mục mặc định -> chỉ cho phép khi cả hai cho phép
                return bool(da) and bool(db)
            return bool(da if da is not None else db)
        return None

    def with_ignore(self, ignore):
        if not ignore:
            return self
        acm = self.copy()
        for s in ignore:
            if ":" in s:
                a, b = s.split(":", 1)
                acm.e[(a, b)] = acm.e[(b, a)] = True
            else:
                acm.f.add(s)
        return acm


# ------------------------------------------------------------------ cảnh
class SceneGeom:
    """Robot + vật cản + vật đang cầm + ACM; tính khoảng cách / va chạm cho một bộ góc arm."""

    def __init__(self, robot: RobotModel, self_pairs=SELF_PAIRS, use_srdf_pairs=True):
        self.robot = robot
        self.self_pairs = [(a, b) for a, b in self_pairs]
        self.use_srdf_pairs = use_srdf_pairs
        self.world = []          # [Body] (T trong world)
        self.attached = []       # [Body] (T trong hệ khâu mang), owner = khâu mang
        self.touch = {}          # id vật đang cầm -> set(touch_links)
        self.acm = ACM()
        self.other = {}          # giá trị khớp ngoài arm (ngón kẹp)
        self.version = 0         # tăng mỗi lần nội dung cảnh đổi (xoá đệm danh sách cặp)
        self.sig = None
        self._pcache = {}
        self.dreq = coal.DistanceRequest()
        self.dreq.enable_signed_distance = True
        self.creq = coal.CollisionRequest()
        self.creq.security_margin = -1e-6        # hai mặt chỉ chạm nhau (vật đặt trên ván) không tính là va chạm, như FCL
        geo_links = {b.owner for b in robot.bodies}
        self.self_pairs = [(a, b) for a, b in self.self_pairs if a in geo_links and b in geo_links]
        self._st0 = None             # (phiên bản, trạng thái không phụ thuộc q: bodies, k, n_moving) cho _pairs
        self.core = None
        if cpp_enabled():
            try:
                self._core_init()
            except Exception as e:                          # noqa: BLE001 - hình không dựng được: dùng bản Python
                print(f"[geom] không dùng được lõi C++ ({type(e).__name__}: {e}); chạy bản Python", flush=True)
                self.core = None

    # ---------------- lõi C++
    @staticmethod
    def _add_geom(core, spec):
        kind = spec[0]
        if kind == "mesh_file":
            return core.add_mesh_file(spec[1], [float(v) for v in spec[2]])
        if kind == "mesh":
            return core.add_mesh(np.ascontiguousarray(spec[1], float), np.ascontiguousarray(spec[2], np.int64))
        return core.add_primitive(kind, [float(v) for v in spec[1]])

    def _core_init(self):
        core = _CoreKernel()
        if any(b.spec is None for b in self.robot.bodies):
            raise ValueError("thân robot thiếu mô tả hình")
        self._robot_gid = [self._add_geom(core, b.spec) for b in self.robot.bodies]
        for b, g in zip(self.robot.bodies, self._robot_gid):   # cầu bao phải trùng bản Python (cùng coal)
            c, r, _ = core.geom_info(g)
            if abs(r - b.r) > 1e-9 or np.abs(np.asarray(c) - b.c).max() > 1e-9:
                raise ValueError(f"cầu bao của {b.name} lệch giữa C++ và Python")
        self._n_robot_geoms = core.n_geoms()
        X = self.robot.link_poses(np.zeros(len(self.robot.arm)), self.other)
        self._link_order = list(X.keys())
        self._link_idx = {n: i for i, n in enumerate(self._link_order)}
        self.core = core
        self._core_ver = None

    def _core_sync(self):
        """Đưa thân của cảnh hiện tại (theo thứ tự place: khâu + vật cầm, rồi vật cản) vào lõi C++ khi cảnh đổi."""
        if self._core_ver == self.version:
            return
        core = self.core
        core.truncate_geoms(self._n_robot_geoms)
        moving = self.robot.bodies + self.attached
        gid = list(self._robot_gid) + [self._add_geom(core, b.spec) for b in self.attached]
        gid += [self._add_geom(core, b.spec) for b in self.world]
        Ts = [np.ascontiguousarray(b.T, float) for b in moving] + [np.ascontiguousarray(b.T, float) for b in self.world]
        links = [self._link_idx[b.owner] for b in moving] + [-1] * len(self.world)
        core.set_bodies(gid, Ts, links)
        self._core_ver = self.version

    def _L(self, q):
        X = self.robot.link_poses(np.asarray(q, float), self.other)
        return np.stack([X[n] for n in self._link_order])

    def _static_st(self):
        """Phần của place() không phụ thuộc q (cho _pairs và tên thân)."""
        if self._st0 is None or self._st0[0] != self.version:
            moving = self.robot.bodies + self.attached
            bodies = moving + self.world
            ks = [self.robot.chain.get(b.owner, 0) for b in moving] + [-1] * len(self.world)
            self._st0 = (self.version, SimpleNamespace(bodies=bodies, k=ks, n_moving=len(moving)))
        return self._st0[1]

    def _xcheck(self, what, fn_cpp, fn_py, same):
        """ROBOT7DOF_GEOM_XCHECK=1: chạy cả hai bản, ghi lệch (chẩn đoán trên hệ đang chạy thật)."""
        a = fn_cpp()
        if os.environ.get("ROBOT7DOF_GEOM_XCHECK") == "1":
            core, self.core = self.core, None
            try:
                b = fn_py()
            finally:
                self.core = core
            if not same(a, b):
                print(f"[geom XCHECK] {what} LỆCH: C++ {a!r:.300} | Python {b!r:.300}", flush=True)
        return a

    def _core_ready(self):
        if self.core is None:
            return False
        if any(b.spec is None for b in self.attached) or any(b.spec is None for b in self.world):
            return False                                    # vật dựng tay không qua object_bodies: bản Python
        self._core_sync()
        return True

    # ---------------- nạp cảnh từ moveit_msgs/PlanningScene (đầy đủ, không phải diff)
    def load_scene(self, sc):
        world = []
        for co in sc.world.collision_objects:
            world += object_bodies(co, co.id, "world")
        att, touch = [], {}
        for aco in sc.robot_state.attached_collision_objects:
            co = aco.object
            link = aco.link_name
            bs = object_bodies(co, link, "attached")
            fr = co.header.frame_id
            if fr and fr != link:            # tư thế cho trong hệ khác khâu mang: đổi về hệ khâu (ở trạng thái 0)
                X = self.robot.link_poses(np.zeros(len(self.robot.arm)), self.other)
                if fr in X and link in X:
                    Tl = np.linalg.inv(X[link]) @ X[fr]
                    for b in bs:
                        b.T = Tl @ b.T
            att += bs
            touch[co.id] = set(aco.touch_links) | {link}
        acm = ACM.from_msg(sc.allowed_collision_matrix)
        sig = self._signature(world, att, touch, acm)
        self.world, self.attached, self.touch, self.acm = world, att, touch, acm
        if sig != self.sig:                  # phiên bản chỉ tăng khi NỘI DUNG cảnh đổi (đọc lại mà không đổi: giữ nguyên)
            self.sig = sig
            self.version += 1
            self._pcache = {}
        js = sc.robot_state.joint_state
        for n, v in zip(js.name, js.position):
            if n not in self.robot.arm:
                self.other.setdefault(n, float(v))

    @staticmethod
    def _half(b):
        """Nửa cạnh hộp bao của một thân, theo trục riêng (tâm hộp là b.c)."""
        return (np.array(b.shape.aabb_local.max_, float) - np.array(b.shape.aabb_local.min_, float)) / 2

    def world_boxes(self):
        """[(tên, tâm, trục 3x3, nửa cạnh)] hộp bao theo trục riêng của từng vật cản, hệ gốc của robot_description."""
        return [(b.name, b.T[:3, :3] @ b.c + b.T[:3, 3], b.T[:3, :3].copy(), self._half(b)) for b in self.world]

    def hang_below(self, q, p_tool, T_base):
        """Ở tư thế q, điểm thấp nhất của tay kẹp và vật đang cầm nằm dưới đầu công cụ p_tool (hệ base) bao nhiêu mét."""
        st = self.place(q)
        z = []
        for i in range(st.n_moving):
            if st.k[i] == len(self.robot.arm):
                T, b = T_base @ st.T[i], st.bodies[i]
                z.append(T[2, :3] @ b.c + T[2, 3] - np.abs(T[2, :3]) @ self._half(b))
        return max(0.0, float(p_tool[2] - min(z))) if z else 0.0

    def world_centers(self):
        """{vật cản: tâm (m)}; vật nhiều hình: trung bình các tâm."""
        out = {}
        for b in self.world:
            out.setdefault(b.name, []).append(b.T[:3, :3] @ b.c + b.T[:3, 3])
        return {k: np.mean(v, axis=0) for k, v in out.items()}

    @staticmethod
    def _signature(world, att, touch, acm):
        def body(b):
            # b.spec = hình và kích thước. Trước 31/12/2026 chỉ có bán kính bao: đổi hộp 300x40 thành 40x300 (cùng tâm) thì bán kính không đổi,
            # lõi C++ giữ hộp cũ và báo cách -5 mm thay vì 48 mm (hoặc ngược lại)
            return (b.name, b.owner, b.kind, tuple(np.round(b.T[:3, :], 5).ravel()), round(b.r, 5), _spec_key(b))
        return (tuple(body(b) for b in world), tuple(body(b) for b in att),
                tuple(sorted((k, tuple(sorted(v))) for k, v in touch.items())),
                tuple(sorted(acm.e.items())), tuple(sorted(acm.d.items())))

    # ---------------- tư thế mọi hình ở bộ góc q
    def place(self, q):
        """Trạng thái hình học ở q: danh sách thân (robot + vật cầm + vật cản), ma trận và biến đổi coal, tâm cầu."""
        X = self.robot.link_poses(q, self.other)
        moving = self.robot.bodies + self.attached
        bodies = moving + self.world
        Ts = [X[b.owner] @ b.T for b in moving] + [b.T for b in self.world]
        ks = [self.robot.chain.get(b.owner, 0) for b in moving] + [-1] * len(self.world)
        C = np.array([T[:3, :3] @ b.c + T[:3, 3] for b, T in zip(bodies, Ts)]) if bodies else np.zeros((0, 3))
        return SimpleNamespace(bodies=bodies, T=Ts, k=ks, C=C, n_moving=len(moving),
                               tf=[None] * len(bodies))

    @staticmethod
    def _tf(st, i):
        t = st.tf[i]
        if t is None:
            T = st.T[i]
            t = st.tf[i] = coal.Transform3s(T[:3, :3], T[:3, 3])
        return t

    def _allowed(self, acm, a, b):
        """Cặp (Body a phía robot, Body b) có được bỏ qua không."""
        al = acm.allowed(a.name, b.name)
        if al and (a.kind == "attached") != (b.kind == "attached"):
            # vật đang cầm – khâu đứng yên chỉ "tắt mặc định" (khung camera): vẫn kiểm (MoveIt bỏ cặp này vì vật cầm
            # không có mục cặp với khung) — trừ khi truy vấn bỏ hẳn hoặc có mục cặp tắt rõ ràng
            att, lk = (a, b) if a.kind == "attached" else (b, a)
            if (lk.kind == "link" and acm.d.get(lk.name) and acm.entry(att.name, lk.name) is None
                    and att.name not in acm.f and lk.name not in acm.f):
                al = None
        if al:
            return True
        if al is None:                       # không có mục ACM: vật đang cầm được chạm touch_links
            if a.kind == "attached" and b.kind == "link" and b.owner in self.touch.get(a.name, ()):
                return True
            if b.kind == "attached" and a.kind == "link" and a.owner in self.touch.get(b.name, ()):
                return True
            if a.kind == "attached" and b.kind == "attached" and a.owner == b.owner:
                return True
        return False

    def _self_acm(self, acm):
        s = acm.copy()
        if not self.use_srdf_pairs:
            names = sorted({b.owner for b in self.robot.bodies})
            for i, x in enumerate(names):
                for y in names[i + 1:]:
                    s.e[(x, y)] = s.e[(y, x)] = True
        for x, y in self.self_pairs:
            s.e[(x, y)] = s.e[(y, x)] = False
        return s

    def _pairs(self, st, ignore, active_only, with_world, with_self):
        """Chỉ số các cặp cần xét (mảng ia, ib), lưu đệm theo phiên bản cảnh + ignore + kiểu (không phụ thuộc q)."""
        key = (self.version, tuple(ignore), active_only, with_world, with_self)
        hit = self._pcache.get(key)
        if hit is not None:
            return hit
        acm = self.acm.with_ignore(ignore)
        acm_self = self._self_acm(acm)
        B, K, nm = st.bodies, st.k, st.n_moving
        ia, ib = [], []
        if with_world:
            for i in range(nm):
                if active_only and K[i] == 0:
                    continue
                for j in range(nm, len(B)):
                    if not self._allowed(acm, B[i], B[j]):
                        ia.append(i)
                        ib.append(j)
        if with_self:
            for i in range(nm):
                for j in range(i + 1, nm):
                    a, b = B[i], B[j]
                    if a.name == b.name or (K[i] == 0 and K[j] == 0):
                        continue           # hai khâu cùng đứng yên: không bao giờ đổi
                    if not self._allowed(acm_self, a, b):
                        ia.append(i)
                        ib.append(j)
        out = (np.array(ia, int), np.array(ib, int))
        if len(self._pcache) > 64:
            self._pcache.clear()
        self._pcache[key] = out
        return out

    @staticmethod
    def _lb(st, ia, ib):
        if len(ia) == 0:
            return np.zeros(0)
        R = np.array([b.r for b in st.bodies])
        return np.linalg.norm(st.C[ia] - st.C[ib], axis=1) - R[ia] - R[ib]

    def _dist(self, st, i, j, hull=False):
        a, b = st.bodies[i], st.bodies[j]
        rs = coal.DistanceResult()
        d = coal.distance(a.hull if hull else a.shape, self._tf(st, i), b.hull if hull else b.shape, self._tf(st, j),
                          self.dreq, rs)
        return d, rs

    @staticmethod
    def _exact_is_hull(st, i, j):
        a, b = st.bodies[i], st.bodies[j]
        return a.hull is a.shape and b.hull is b.shape

    # ---------------- như ~/compute_distances
    def distances(self, q, max_distance=BIG, include_self=True, ignore=()):
        """[(d, body, link, chain, other, other_chain, p, p_other, n)] trong hệ world; n từ other sang body."""
        if self.core is not None and os.environ.get("ROBOT7DOF_GEOM_XCHECK") == "1" and self._core_ready():
            def key(r):
                return sorted((x[1], x[4], round(x[0], 7)) for x in r)
            return self._xcheck("distances", lambda: self._distances(q, max_distance, include_self, ignore),
                                lambda: self._distances(q, max_distance, include_self, ignore),
                                lambda a, b: key(a) == key(b))
        return self._distances(q, max_distance, include_self, ignore)

    def _distances(self, q, max_distance=BIG, include_self=True, ignore=()):
        if self._core_ready():
            st = self._static_st()
            ia, ib = self._pairs(st, ignore, True, True, include_self)
            thr = max_distance if max_distance and max_distance > 0 else BIG
            idx, d, P, PO, N = self.core.distances(self._L(q), ia, ib, float(thr))
            out = []
            for k, dd, p, po, n in zip(idx, d, P, PO, N):
                i, j = ia[k], ib[k]
                a, b = st.bodies[i], st.bodies[j]
                out.append((float(dd), a.name, a.owner if a.kind != "world" else a.name, st.k[i], b.name,
                            st.k[j] if b.kind != "world" else -1, p, po, n))
            return out
        st = self.place(q)
        ia, ib = self._pairs(st, ignore, True, True, include_self)
        thr = max_distance if max_distance and max_distance > 0 else BIG
        lb = self._lb(st, ia, ib)
        out = []
        for i, j, l in zip(ia, ib, lb):
            if l >= thr:
                continue
            if not self._exact_is_hull(st, i, j):
                dh, _ = self._dist(st, i, j, hull=True)
                if dh >= thr:
                    continue
            d, rs = self._dist(st, i, j)
            if d >= thr:
                continue
            a, b = st.bodies[i], st.bodies[j]
            p, po = np.array(rs.getNearestPoint1()), np.array(rs.getNearestPoint2())
            v = p - po
            nv = np.linalg.norm(v)
            if d > 1e-5 and nv > 1e-9:
                n = v / nv
            else:                                   # chạm / lún: pháp tuyến của coal (từ a sang b) đổi chiều
                n = -np.array(rs.normal, float)
                n = n / (np.linalg.norm(n) or 1.0)
            out.append((float(d), a.name, a.owner if a.kind != "world" else a.name, st.k[i], b.name,
                        st.k[j] if b.kind != "world" else -1, p, po, n))
        return out

    # ---------------- kiểm nhanh một tư thế có giữ đủ khoảng cách không (dùng khi làm mượt đường)
    @staticmethod
    def _tight(st, ia, ib, thr, tight):
        """Hạ ngưỡng của riêng các cặp có tên trong tight (kin.Proximity.name)."""
        for n, (i, j) in enumerate(zip(ia, ib)):
            d = tight.get(f"{st.bodies[i].name}–{st.bodies[j].name}")
            if d is not None:
                thr[n] = min(thr[n], d)
        return thr

    def clear_of(self, q, d_world, d_self, ignore=(), tight=None):
        """True nếu ở q: không cặp khâu–vật cản nào gần hơn d_world và không cặp khâu–khâu nào gần hơn d_self
        (va chạm = khoảng cách ≤ 0 cũng bị loại). Chỉ xét các khâu do nhóm arm làm chuyển động (như distances).
        tight: {tên cặp: ngưỡng riêng} (cbf_qp.CBFParams.tight)."""
        if self._core_ready():
            st = self._static_st()
            ia, ib = self._pairs(st, ignore, True, True, True)
            if len(ia) == 0:
                return True
            thr = np.where(np.array(st.k)[ib] < 0, d_world, d_self).astype(float)
            if tight:
                thr = self._tight(st, ia, ib, thr, tight)
            return bool(self.core.clear_of(self._L(q), ia, ib, thr))
        st = self.place(q)
        ia, ib = self._pairs(st, ignore, True, True, True)
        if len(ia) == 0:
            return True
        thr = np.where(np.array(st.k)[ib] < 0, d_world, d_self).astype(float)
        if tight:
            thr = self._tight(st, ia, ib, thr, tight)
        lb = self._lb(st, ia, ib)
        for i, j, l, t in zip(ia, ib, lb, thr):
            if l >= t:
                continue
            if not self._exact_is_hull(st, i, j) and self._dist(st, i, j, hull=True)[0] >= t:
                continue
            if self._dist(st, i, j)[0] < t:
                return False
        return True

    def valid(self, q, ignore=()):
        """Hợp lệ như check_states (một tư thế): trong giới hạn khớp và không va chạm (mọi khâu, vật cản + tự va chạm)."""
        if self.core is not None and os.environ.get("ROBOT7DOF_GEOM_XCHECK") == "1" and self._core_ready():
            return self._xcheck("valid", lambda: self._valid(q, ignore), lambda: self._valid(q, ignore),
                                lambda a, b: a == b)
        return self._valid(q, ignore)

    def _valid(self, q, ignore=()):
        q = np.asarray(q, float)
        if np.any(q < self.robot.lo) or np.any(q > self.robot.hi):
            return False
        if self._core_ready():
            ia, ib = self._pairs(self._static_st(), ignore, False, True, True)
            return self.core.first_collision(self._L(q), ia, ib) < 0
        st = self.place(q)
        ia, ib = self._pairs(st, ignore, False, True, True)
        lb = self._lb(st, ia, ib)
        for i, j, l in zip(ia, ib, lb):
            if l <= 0 and self._collide(st, i, j):
                return False
        return True

    # ---------------- như ~/check_states
    def _collide(self, st, i, j):
        if not self._exact_is_hull(st, i, j):
            dh, _ = self._dist(st, i, j, hull=True)
            if dh > 0:
                return False
        a, b = st.bodies[i], st.bodies[j]
        r = coal.CollisionResult()
        coal.collide(a.shape, self._tf(st, i), b.shape, self._tf(st, j), self.creq, r)
        return r.isCollision()

    def _min_dist(self, st, ia, ib):
        """Khoảng cách nhỏ nhất chính xác trên các cặp (nhánh-cận theo cầu bao rồi bao lồi). (d, 'A–B') / (inf, '')."""
        if len(ia) == 0:
            return math.inf, ""
        lb = self._lb(st, ia, ib)
        best, name = math.inf, ""
        hd = []
        for o in np.argsort(lb):
            if lb[o] >= best:
                break
            i, j = ia[o], ib[o]
            if self._exact_is_hull(st, i, j):
                d, _ = self._dist(st, i, j)
                if d < best:
                    best, name = d, f"{st.bodies[i].name}–{st.bodies[j].name}"
            else:
                hd.append((self._dist(st, i, j, hull=True)[0], i, j))
        for h, i, j in sorted(hd, key=lambda t: t[0]):
            if h >= best:
                break
            d, _ = self._dist(st, i, j)
            if d < best:
                best, name = d, f"{st.bodies[i].name}–{st.bodies[j].name}"
        return best, name

    def check(self, qs, ignore=(), stop_at_first=True, compute_distance=False):
        if self._core_ready():
            if os.environ.get("ROBOT7DOF_GEOM_XCHECK") == "1":
                qs = list(qs)
                return self._xcheck("check", lambda: self._check_core(qs, ignore, stop_at_first, compute_distance),
                                    lambda: self.check(qs, ignore, stop_at_first, compute_distance),
                                    lambda a, b: a.valid == b.valid and np.allclose(a.min_distance, b.min_distance,
                                                                                  atol=1e-7))
            return self._check_core(qs, ignore, stop_at_first, compute_distance)
        lo, hi = self.robot.lo, self.robot.hi
        rs = SimpleNamespace(valid=[], contact=[], first_invalid=-1, min_distance=[], min_pair=[],
                             min_self_distance=[], min_self_pair=[])
        for n_q, q in enumerate(qs):
            q = np.asarray(q, float)
            why = ""
            if np.any(q < lo) or np.any(q > hi):
                why = "vượt giới hạn khớp"
            st = self.place(q)
            if not why:
                ia, ib = self._pairs(st, ignore, False, True, True)
                lb = self._lb(st, ia, ib)
                for i, j, l in zip(ia, ib, lb):
                    if l > 0:
                        continue
                    if self._collide(st, i, j):
                        why = f"{st.bodies[i].name} chạm {st.bodies[j].name}"
                        break
            rs.valid.append(not why)
            rs.contact.append(why)
            if why and rs.first_invalid < 0:
                rs.first_invalid = n_q
            if compute_distance:
                d1, p1 = self._min_dist(st, *self._pairs(st, ignore, True, True, False))
                d2, p2 = self._min_dist(st, *self._pairs(st, ignore, True, False, True))
                rs.min_distance.append(d1)
                rs.min_pair.append(p1)
                rs.min_self_distance.append(d2)
                rs.min_self_pair.append(p2)
            if why and stop_at_first:
                break
        return rs


    def _check_core(self, qs, ignore, stop_at_first, compute_distance):
        lo, hi = self.robot.lo, self.robot.hi
        st = self._static_st()
        P_all = self._pairs(st, ignore, False, True, True)
        P_w = self._pairs(st, ignore, True, True, False) if compute_distance else None
        P_s = self._pairs(st, ignore, True, False, True) if compute_distance else None
        rs = SimpleNamespace(valid=[], contact=[], first_invalid=-1, min_distance=[], min_pair=[],
                             min_self_distance=[], min_self_pair=[])
        core = self.core

        def pair_name(P, k):
            return "" if k < 0 else f"{st.bodies[P[0][k]].name}–{st.bodies[P[1][k]].name}"
        for n_q, q in enumerate(qs):
            q = np.asarray(q, float)
            why = ""
            L = self._L(q)
            if np.any(q < lo) or np.any(q > hi):
                why = "vượt giới hạn khớp"
            else:
                k = core.first_collision(L, *P_all)
                if k >= 0:
                    why = f"{st.bodies[P_all[0][k]].name} chạm {st.bodies[P_all[1][k]].name}"
            rs.valid.append(not why)
            rs.contact.append(why)
            if why and rs.first_invalid < 0:
                rs.first_invalid = n_q
            if compute_distance:
                d1, k1 = core.min_dist(L, *P_w)
                d2, k2 = core.min_dist(L, *P_s)
                rs.min_distance.append(d1)
                rs.min_pair.append(pair_name(P_w, k1))
                rs.min_self_distance.append(d2)
                rs.min_self_pair.append(pair_name(P_s, k2))
            if why and stop_at_first:
                break
        return rs


# ------------------------------------------------------------------ gắn vào node ROS
class SceneMirror:
    """Bản sao Planning Scene trong tiến trình. node: MovePose (có ps_cli, js, wait)."""

    REFRESH_MAX_AGE_S = 2.0      # dự phòng: đọc lại cảnh ít nhất mỗi ngần này giây khi đang dùng
    # MoveIt có lúc ngừng phát /monitored_planning_scene dù vẫn nhận vật cản (27/12/2026, robot ảo; không rõ vì sao). Khi đó bản sao cũ tới 2 s,
    # vật đang cầm đã chạm hộp mới đặt rồi robot mới dừng. Topic im quá SILENT_S thì tự hỏi lại cảnh dày hơn (nội dung không đổi: chỉ tốn vài ms).
    SILENT_S, SILENT_AGE_S = 0.5, 0.2
    LOST_S = 1.0

    def __init__(self, node, arm_joints):
        self.node = node
        self.lock = threading.RLock()
        self._rlock = threading.Lock()
        self.dirty = True
        self.t_load = 0.0
        self.t_msg = 0.0             # lúc nhận tin gần nhất trên topic, kể cả tin chỉ có góc khớp
        self.n_load = 0
        self.t_ask = None            # lúc gửi câu hỏi cảnh chưa được trả lời; None = không có câu nào đang chờ
        self.timeout = 5.0           # s: chờ /get_planning_scene; tầng canh lúc robot đang chạy hạ xuống (motion_exec.WATCH_TIMEOUT_S)
        urdf = self._param("robot_description")
        robot = RobotModel(urdf, arm_joints)
        try:                                       # FK nhanh qua bảng DH (kin) nếu khớp với URDF
            from robot7dof_bridge import kin
            robot.use_dh(kin.fk_frames, "base_link")
        except Exception:                          # noqa: BLE001 - không khớp: dùng FK theo URDF
            pass
        self.geom = SceneGeom(robot)

    def _param(self, name):
        from rcl_interfaces.srv import GetParameters
        cli = self.node.create_client(GetParameters, "/move_group/get_parameters")
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("không thấy /move_group/get_parameters để lấy robot_description")
        rq = GetParameters.Request()
        rq.names = [name]
        r = self.node.wait(cli.call_async(rq), timeout=10.0)
        self.node.destroy_client(cli)
        s = r.values[0].string_value if r.values else ""
        if not s:
            raise RuntimeError(f"move_group không có tham số {name}")
        return s

    def invalidate(self):
        self.dirty = True

    t_ask = None
    _asking = False              # một luồng đang chờ MoveIt trả lời: bản sao CHƯA phải cảnh mới

    def lost(self, sec=LOST_S):
        """move_group không trả lời câu hỏi cảnh quá sec giây: bản sao này có thể đã cũ."""
        return self.t_ask is not None and time.time() - self.t_ask > sec

    def silent(self, sec=SILENT_S):
        return time.time() - self.t_msg > sec

    def stale(self):
        return self.dirty or self._asking or time.time() - self.t_load > (self.SILENT_AGE_S if self.silent() else self.REFRESH_MAX_AGE_S)

    def on_scene_msg(self, msg):
        """Gọi từ callback /monitored_planning_scene: chỉ tin có đổi vật cản / vật cầm / ACM mới đánh dấu."""
        self.t_msg = time.time()
        if (not msg.is_diff or msg.world.collision_objects or msg.robot_state.attached_collision_objects
                or msg.allowed_collision_matrix.entry_names):
            self.dirty = True

    def refresh(self, force=False):
        # Hỏi dịch vụ NGOÀI khoá self.lock (giai đoạn 3: vòng điều khiển 100 Hz đọc self.geom dưới khoá này, không
        # được đứng chờ một lần hỏi Planning Scene); chỉ giữ khoá lúc nạp cảnh mới. _rlock: một lần hỏi tại một thời điểm.
        # Luồng khác đang hỏi thì CHỜ nó nạp xong rồi mới dùng bản sao. Trước lượt 3 (31/12/2026) dirty đã tắt từ lúc gửi câu hỏi nên luồng thứ hai
        # tưởng cảnh còn mới: hộp đặt lên đường đúng lúc sắp chạy được kiểm trên cảnh cũ, robot chạy thẳng qua (loop_suite dat_dung_luc).
        if not (force or self.stale()):
            return
        if not self._rlock.acquire(timeout=self.timeout):       # có hạn: người hỏi trước đang chờ một move_group treo
            raise TimeoutError(f"move_group không trả lời cảnh quá {self.timeout:.1f} s")
        try:
            if not (force or self.stale()):
                return                          # luồng khác vừa nạp xong
            self._asking = True
            from moveit_msgs.msg import PlanningSceneComponents as C
            from moveit_msgs.srv import GetPlanningScene
            self.dirty = False                  # đặt trước khi hỏi: tin đến trong lúc hỏi sẽ đánh dấu lại
            rq = GetPlanningScene.Request()
            rq.components.components = (C.WORLD_OBJECT_NAMES | C.WORLD_OBJECT_GEOMETRY | C.ROBOT_STATE
                                         | C.ROBOT_STATE_ATTACHED_OBJECTS | C.ALLOWED_COLLISION_MATRIX)
            self.t_ask = self.t_ask or time.time()
            try:
                sc = self.node.wait(self.node.ps_cli.call_async(rq), timeout=self.timeout).scene
            except BaseException:
                self.dirty = True               # chưa đọc được: lần sau phải hỏi lại, không dùng bản sao cũ như thể còn mới
                raise
            with self.lock:
                self.geom.load_scene(sc)
                self.t_load, self.n_load, self.t_ask = time.time(), self.n_load + 1, None
        finally:
            self._asking = False
            self._rlock.release()

    def _sync_fingers(self):
        if self.node.js is None:
            return
        arm = set(self.geom.robot.arm)
        for n, v in self.node.joint_values().items():          # gồm trạng thái giả định của luồng lập trước
            if n not in arm:
                self.geom.other[n] = float(v)

    def distances(self, q, max_distance, include_self=True, ignore=()):
        self.refresh()
        with self.lock:
            self._sync_fingers()
            return self.geom.distances(q, max_distance, include_self, ignore)

    def clear_fn(self, d_world, d_self, ignore=(), tight=None):
        """Hàm q -> bool (geom.SceneGeom.clear_of) với cảnh và ngón kẹp đã đồng bộ, dùng cho smooth.py."""
        self.refresh()
        with self.lock:
            self._sync_fingers()
        g = self.geom

        def ok(q):
            with self.lock:
                return g.clear_of(q, d_world, d_self, ignore, tight)
        return ok

    def valid_fn(self, ignore=()):
        """Hàm q -> bool (SceneGeom.valid) cho bộ lập kế hoạch trong tiến trình (ompl_plan.py)."""
        self.refresh()
        with self.lock:
            self._sync_fingers()
        g = self.geom

        def ok(q):
            with self.lock:
                return g.valid(q, ignore)
        return ok

    CHECK_CHUNK = 4              # số trạng thái mỗi lần giữ khoá (~1–2 ms): vòng CBF-QP 100 Hz không phải chờ cả lô

    def check(self, qs, ignore=(), stop_at_first=True, compute_distance=False):
        """Như SceneGeom.check nhưng nhả khoá sau mỗi CHECK_CHUNK trạng thái. Trước đây giữ khoá cả lô (kiểm đường
        lập trước 60–130 ms) -> vòng điều khiển trực tuyến đứng chờ, bộ đệm MCU cạn. Cảnh nạp lại giữa hai nhóm thì
        các nhóm sau kiểm trên cảnh mới (an toàn hơn, không kém)."""
        self.refresh()
        qs = list(qs)
        out = None
        for k in range(0, max(len(qs), 1), self.CHECK_CHUNK):
            with self.lock:
                self._sync_fingers()
                r = self.geom.check(qs[k:k + self.CHECK_CHUNK], ignore, stop_at_first, compute_distance)
            if out is None:
                out = r
            else:
                for f in ("valid", "contact", "min_distance", "min_pair", "min_self_distance", "min_self_pair"):
                    getattr(out, f).extend(getattr(r, f))
            if r.first_invalid >= 0 and out.first_invalid < 0:
                out.first_invalid = k + r.first_invalid
            if out.first_invalid >= 0 and stop_at_first:
                break
        return out
