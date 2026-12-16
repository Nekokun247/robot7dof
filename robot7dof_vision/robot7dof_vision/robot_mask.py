"""Chiếu mô hình 3D (URDF + lưới STL collision) của cánh tay robot 7-DOF lên ảnh độ sâu để tạo mặt nạ loại trừ.

Phần lõi thuần numpy/OpenCV, không phụ thuộc ROS (dễ kiểm thử bằng pytest) và không cần trimesh/scipy.

Nguyên lý & tối ưu (~1.5 ms khi 10 khâu STL thật đang chạy, < 0.3 ms khi đứng yên ở 1280x720):
  1. Đọc trực tiếp file STL (nhị phân & ASCII) hoặc khối cơ bản từ URDF; bỏ qua `base_link` (ván gỗ).
  2. Lúc nạp (chạy 1 lần): kiểm tra độ lồi trên 3 mặt chiếu chính (_is_convex_enough); khâu đã lồi giữ gọn
     1–2 bao lồi, chỉ phân rã đệ quy khâu lõm (như khâu chữ L link5) thành các bao lồi con nhỏ gọn và nới 3D.
  3. Mỗi khung: biến đổi 10 khâu, quét tiên đoán cạnh dẫn theo vận tốc thực tế (lead_s, chỉ kích hoạt khi
     khâu dịch > 1.5 mm), chiếu gộp 1 lần bằng numpy float32 (_project_safe), vẽ từng bao lồi con bằng
     cv2.fillConvexPoly theo thứ tự xa -> gần (100% hợp nhất, không đục lỗ XOR) trên lưới uint8 thu gọn.
  4. Tách riêng đường viền hiển thị khung hiện tại (không kéo đuôi trail) và mặt nạ loại trừ có vết trượt
     `trail_frames` (triệt bóng ma TemporalFilterMM); tái sử dụng toàn bộ bộ đệm tạm với `dst=` của OpenCV.
"""
from collections import deque
from dataclasses import dataclass
import math
import os
import struct
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from .geometry import make_T, rot_x, rot_y, rot_z

DEFAULT_ROBOT7DOF_LINKS = (
    "link0", "link1", "link2", "link3", "link4",
    "link5", "link6", "tool_link", "left_link", "right_link",
)
DEFAULT_SKIP_LINKS = frozenset(("world", "base_link", "cam_frame", "cam_design_link"))

# Mã hóa độ sâu uint8: 0 = trống; 1..254 = (254 - floor(z_mm / 16)) -> mã lớn hơn = gần camera hơn
_Z_STEP_MM = 16
_CODE_TO_Z_MM = np.empty(256, dtype=np.uint16)
_CODE_TO_Z_MM[0] = 65535
for _c in range(1, 255):
    _CODE_TO_Z_MM[_c] = max(1, (254 - _c) * _Z_STEP_MM)
_CODE_TO_Z_MM[255] = 1


def _z_mm_to_code(z_mm):
    """Đổi khoảng cách (mm) sang mã uint8 [1..254] (làm tròn xuống để an toàn che thân robot)."""
    band = max(0, min(253, int(math.floor(float(z_mm) / float(_Z_STEP_MM)))))
    return 254 - band


def _fibonacci_dirs(n):
    """Phân bố đều n vector đơn vị trên mặt cầu (Fibonacci lattice)."""
    i = np.arange(n, dtype=np.float32) + 0.5
    phi = np.arccos(1.0 - 2.0 * i / float(n))
    theta = math.pi * (1.0 + math.sqrt(5.0)) * i
    s = np.sin(phi)
    return np.column_stack([s * np.cos(theta), s * np.sin(theta), np.cos(phi)]).astype(np.float32)


def _pad_directions():
    """14 vector đơn vị (6 trục chính + 8 góc lập phương chuẩn hóa) để nới đều bao lồi 3D theo mọi phương."""
    axes = np.array([
        [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1],
    ], dtype=np.float32)
    diag = np.array([
        [sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)
    ], dtype=np.float32) / math.sqrt(3.0)
    return np.vstack([axes, diag])


_PAD_DIRS = _pad_directions()
_PART_HULL_DIRS = np.vstack([_PAD_DIRS, _fibonacci_dirs(20)])   # 34 hướng: mượt cho trụ tròn, chỉ ~24 đỉnh/phần
_HULL_DIRS = np.vstack([_PAD_DIRS, _fibonacci_dirs(114)])       # 128 hướng: cho khối lồi lớn không phân rã
_STL_DTYPE = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])
_DILATE_KERS = {}


def _dilate_kernel(px):
    k = _DILATE_KERS.get(px)
    if k is None:
        d = 2 * int(px) + 1
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (d, d))
        _DILATE_KERS[px] = k
    return k


def _reduce_hull_vertices(verts, dirs=_HULL_DIRS):
    """Rút gọn đám mây đỉnh (N, 3) về tập đỉnh cực trị của bao lồi 3D theo tập hướng `dirs`."""
    v = np.asarray(verts, dtype=np.float32).reshape(-1, 3)
    if v.shape[0] <= 12:
        return np.ascontiguousarray(v, dtype=np.float32)
    n = v.shape[0]
    m = dirs.shape[0]
    if n <= 16384:
        idx = np.argmax(v @ dirs.T, axis=0)
    else:
        best_val = np.full(m, -np.inf, dtype=np.float32)
        idx = np.zeros(m, dtype=np.int64)
        for s in range(0, n, 16384):
            blk = v[s:s + 16384]
            proj = blk @ dirs.T
            b_idx = np.argmax(proj, axis=0)
            b_val = proj[b_idx, np.arange(m)]
            better = b_val > best_val
            best_val[better] = b_val[better]
            idx[better] = s + b_idx[better]
    return np.ascontiguousarray(v[np.unique(idx)], dtype=np.float32)


def _pad_hull_3d(base_verts, pad_m, dirs=_PART_HULL_DIRS):
    """Nới đều tập đỉnh bao lồi 3D thêm `pad_m` (m) theo 14 hướng (chính xác, không nhọn góc)."""
    if pad_m <= 1e-6 or base_verts.shape[0] == 0:
        return np.ascontiguousarray(base_verts, dtype=np.float32)
    expanded = (base_verts[:, None, :] + (_PAD_DIRS[None, :, :] * np.float32(pad_m))).reshape(-1, 3)
    return _reduce_hull_vertices(expanded, dirs)


def load_stl_vertices(path):
    """Đọc toàn bộ đỉnh tam giác (3*T, 3) float32 từ file STL (hỗ trợ cả nhị phân SolidWorks và ASCII)."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n_tri = struct.unpack_from("<I", data, 80)[0]
        if n_tri > 0 and 84 + 50 * n_tri == len(data):
            tris = np.frombuffer(data, dtype=_STL_DTYPE, count=n_tri, offset=84)
            return np.ascontiguousarray(tris["v"].reshape(-1, 3), dtype=np.float32)
    pts = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            if len(parts) >= 4:
                try:
                    pts.append((float(parts[1]), float(parts[2]), float(parts[3])))
                except ValueError:
                    pass
    if not pts:
        raise ValueError(f"file STL không có đỉnh hợp lệ: {path}")
    return np.asarray(pts, dtype=np.float32)


def _primitive_vertices(geom_el):
    """Tạo tập đỉnh cho hình học lồi cơ bản trong URDF (<box>, <cylinder>, <sphere>)."""
    box = geom_el.find("box")
    if box is not None and "size" in box.attrib:
        sx, sy, sz = (0.5 * float(x) for x in box.attrib["size"].split()[:3])
        return np.array(
            [[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)],
            dtype=np.float32,
        )
    cyl = geom_el.find("cylinder")
    if cyl is not None:
        r = float(cyl.attrib.get("radius", 0.0))
        hz = 0.5 * float(cyl.attrib.get("length", 0.0))
        ang = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False, dtype=np.float32)
        cx, cy = r * np.cos(ang), r * np.sin(ang)
        top = np.column_stack([cx, cy, np.full_like(cx, hz)])
        bot = np.column_stack([cx, cy, np.full_like(cx, -hz)])
        return np.vstack([top, bot]).astype(np.float32)
    sph = geom_el.find("sphere")
    if sph is not None:
        r = float(sph.attrib.get("radius", 0.0))
        return (_fibonacci_dirs(64) * np.float32(r)).astype(np.float32)
    return None


def resolve_mesh_uri(uri, package_roots=None):
    """Giải mã đường dẫn `package://<pkg>/<rel>`, `file://...` hoặc đường dẫn tuyệt đối."""
    if not uri:
        return None
    if uri.startswith("file://"):
        p = uri[7:]
        return p if os.path.isfile(p) else None
    if uri.startswith("package://"):
        rest = uri[len("package://"):]
        if "/" not in rest:
            return None
        pkg, rel = rest.split("/", 1)
        if package_roots and pkg in package_roots:
            cand = os.path.join(package_roots[pkg], rel)
            if os.path.isfile(cand):
                return cand
        try:
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(get_package_share_directory(pkg), rel)
            if os.path.isfile(cand):
                return cand
        except Exception:  # noqa: BLE001
            pass
        here = os.path.abspath(os.path.dirname(__file__))
        for up in ("..", "../..", "../../.."):
            cand = os.path.normpath(os.path.join(here, up, pkg, rel))
            if os.path.isfile(cand):
                return cand
        return None
    return uri if os.path.isfile(uri) else None


def _parse_origin(el):
    if el is None:
        return np.eye(4, dtype=np.float64)
    xyz = [float(x) for x in el.attrib.get("xyz", "0 0 0").split()[:3]]
    rpy = [float(x) for x in el.attrib.get("rpy", "0 0 0").split()[:3]]
    R = rot_z(rpy[2]) @ rot_y(rpy[1]) @ rot_x(rpy[0])
    return make_T(R, xyz)


def _is_convex_enough(tris, lo, hi, min_solidity=0.85, grid_n=24):
    """Kiểm tra lưới tam giác đã đủ lồi chưa qua độ đặc (area / hull_area) trên 3 mặt chiếu chính."""
    span = hi - lo
    g = int(grid_n)
    grid = np.empty((g, g), dtype=np.uint8)
    hgrid = np.empty((g, g), dtype=np.uint8)
    pts = tris.reshape(-1, 3)
    for a, b in ((0, 1), (0, 2), (1, 2)):
        sa, sb = float(span[a]), float(span[b])
        if sa < 0.015 or sb < 0.015:
            continue
        grid.fill(0)
        u = np.rint((pts[:, a] - lo[a]) * ((g - 3) / sa) + 1.0).astype(np.int32)
        v = np.rint((pts[:, b] - lo[b]) * ((g - 3) / sb) + 1.0).astype(np.int32)
        t2 = np.stack([u, v], axis=1).reshape(-1, 3, 2)
        t2_key = np.ascontiguousarray(t2.reshape(-1, 6))
        _, uidx = np.unique(
            t2_key.view(np.dtype((np.void, t2_key.dtype.itemsize * 6))).ravel(),
            return_index=True,
        )
        for tri in t2[uidx]:
            cv2.fillConvexPoly(grid, tri, 1)
        area = int(cv2.countNonZero(grid))
        if area < 9:
            continue
        ys, xs = np.nonzero(grid)
        hull = cv2.convexHull(np.column_stack([xs, ys]).astype(np.int32))
        hgrid.fill(0)
        cv2.fillConvexPoly(hgrid, hull, 1)
        hull_area = int(cv2.countNonZero(hgrid))
        if hull_area > 0 and (area / float(hull_area)) < min_solidity:
            return False
    return True


def _subdivide_long_triangles(tris, max_edge=0.028, max_iters=4, max_tris=12000):
    """Chia nhỏ tam giác có cạnh dài > max_edge (1->4 theo trung điểm) để phân rã không bắc cầu qua góc lõm."""
    thr2 = float(max_edge) ** 2
    for _ in range(max_iters):
        if tris.shape[0] >= max_tris:
            break
        d01 = np.sum((tris[:, 1] - tris[:, 0]) ** 2, axis=1)
        d12 = np.sum((tris[:, 2] - tris[:, 1]) ** 2, axis=1)
        d20 = np.sum((tris[:, 0] - tris[:, 2]) ** 2, axis=1)
        big = (d01 > thr2) | (d12 > thr2) | (d20 > thr2)
        if not np.any(big):
            break
        tb = tris[big]
        v0, v1, v2 = tb[:, 0], tb[:, 1], tb[:, 2]
        m01 = 0.5 * (v0 + v1)
        m12 = 0.5 * (v1 + v2)
        m20 = 0.5 * (v2 + v0)
        sub = np.concatenate([
            np.stack([v0, m01, m20], axis=1),
            np.stack([v1, m12, m01], axis=1),
            np.stack([v2, m20, m12], axis=1),
            np.stack([m01, m12, m20], axis=1),
        ], axis=0)
        small = tris[~big]
        tris = np.concatenate([small, sub], axis=0) if small.shape[0] else sub
    return tris


def _decompose_to_convex_parts(tris, max_span_convex=0.15, min_span=0.045, max_depth=4):
    """Phân rã theo độ lõm: khâu đã lồi giữ gọn 1–2 phần, chỉ tách nhỏ vùng lõm (như khâu chữ L link5)."""
    v_all = tris.reshape(-1, 3)
    lo0, hi0 = v_all.min(axis=0), v_all.max(axis=0)
    if float((hi0 - lo0).max()) <= max_span_convex and _is_convex_enough(tris, lo0, hi0):
        return [_reduce_hull_vertices(v_all, _PART_HULL_DIRS)]

    tris = _subdivide_long_triangles(tris, max_edge=0.028, max_iters=4, max_tris=12000)
    centroids = tris.mean(axis=1)
    parts = []

    def split(idx, depth):
        t_sub = tris[idx]
        v_sub = t_sub.reshape(-1, 3)
        lo = v_sub.min(axis=0)
        hi = v_sub.max(axis=0)
        span = hi - lo
        max_s = float(span.max())
        if depth >= max_depth or idx.size <= 4 or max_s <= min_span:
            parts.append(_reduce_hull_vertices(v_sub, _PART_HULL_DIRS))
            return
        if max_s <= max_span_convex and _is_convex_enough(t_sub, lo, hi):
            parts.append(_reduce_hull_vertices(v_sub, _PART_HULL_DIRS))
            return
        ax = int(np.argmax(span))
        c_ax = centroids[idx, ax]
        mid = 0.5 * float(lo[ax] + hi[ax])
        left_m = c_ax <= mid
        if not np.any(left_m) or np.all(left_m):
            mid = float(np.median(c_ax))
            left_m = c_ax <= mid
        if not np.any(left_m) or np.all(left_m):
            parts.append(_reduce_hull_vertices(v_sub, _PART_HULL_DIRS))
            return
        split(idx[left_m], depth + 1)
        split(idx[~left_m], depth + 1)

    split(np.arange(tris.shape[0], dtype=np.int32), 0)
    return parts


@dataclass
class LinkGeometry:
    """Hình học 3D của 1 thành phần collision thuộc 1 khâu robot (gồm 1 hoặc nhiều bao lồi con)."""
    link_name: str
    base_verts: np.ndarray            # (V, 3) float32, hợp nhất đỉnh gốc các phần con (đã áp <origin>)
    padded_verts: np.ndarray          # (V', 3) float32, hợp nhất đỉnh đã nới 3D theo pad_m
    part_base_verts: list = None      # list[ndarray (Vi, 3) float32] từng bao lồi con trước khi nới
    part_spans: list = None           # list[(s0, s1)] lát cắt tương ứng trong padded_verts

    def repad(self, pad_m):
        pm = max(0.0, float(pad_m))
        if self.part_base_verts:
            blocks = []
            spans = []
            off = 0
            for bv in self.part_base_verts:
                pv = _pad_hull_3d(bv, pm, _PART_HULL_DIRS)
                if pv.shape[0] < 3:
                    continue
                blocks.append(pv)
                spans.append((off, off + pv.shape[0]))
                off += pv.shape[0]
            self.padded_verts = (
                np.ascontiguousarray(np.vstack(blocks), dtype=np.float32)
                if blocks else np.zeros((0, 3), dtype=np.float32)
            )
            self.part_spans = spans
        else:
            self.padded_verts = _pad_hull_3d(self.base_verts, pm, _HULL_DIRS)
            self.part_spans = [(0, self.padded_verts.shape[0])] if self.padded_verts.shape[0] else []


def _build_mesh_geometry(link_name, raw_verts, pad_m=0.012):
    """Dựng LinkGeometry từ lưới tam giác STL bằng phân rã bao lồi con theo độ lõm."""
    n_tri = raw_verts.shape[0] // 3
    if n_tri < 1:
        return None
    tris = np.asarray(raw_verts[:3 * n_tri], dtype=np.float32).reshape(n_tri, 3, 3)
    parts = _decompose_to_convex_parts(tris)
    if not parts:
        return None
    base_all = np.ascontiguousarray(np.vstack(parts), dtype=np.float32)
    g = LinkGeometry(link_name=link_name, base_verts=base_all, padded_verts=base_all, part_base_verts=parts)
    g.repad(pad_m)
    return g


def parse_urdf_geometries(urdf_xml, skip_links=DEFAULT_SKIP_LINKS, pad_m=0.012, package_roots=None):
    """Đọc toàn bộ hình học `<collision>` từ chuỗi XML URDF -> list[LinkGeometry]."""
    root = ET.fromstring(urdf_xml)
    skip = set(skip_links or ())
    geoms = []
    for link in root.findall("link"):
        name = link.attrib.get("name", "").strip()
        if not name or name in skip:
            continue
        for col in link.findall("collision"):
            geom_el = col.find("geometry")
            if geom_el is None:
                continue
            T_lo = _parse_origin(col.find("origin"))
            R_lo = T_lo[:3, :3].astype(np.float32)
            t_lo = T_lo[:3, 3].astype(np.float32)

            mesh_el = geom_el.find("mesh")
            if mesh_el is not None:
                path = resolve_mesh_uri(mesh_el.attrib.get("filename", ""), package_roots=package_roots)
                if path is None:
                    continue
                try:
                    verts = load_stl_vertices(path)
                except Exception:  # noqa: BLE001
                    continue
                scale_str = mesh_el.attrib.get("scale", "")
                if scale_str:
                    sc = np.array([float(x) for x in scale_str.split()[:3]], dtype=np.float32)
                    if sc.size == 3:
                        verts = verts * sc[None, :]
                if verts.shape[0] < 3:
                    continue
                g = _build_mesh_geometry(name, verts @ R_lo.T + t_lo, pad_m=pad_m)
                if g is not None:
                    geoms.append(g)
            else:
                verts = _primitive_vertices(geom_el)
                if verts is None or verts.shape[0] < 4:
                    continue
                base = _reduce_hull_vertices(verts @ R_lo.T + t_lo, _PART_HULL_DIRS)
                g = LinkGeometry(name, base, base, part_base_verts=[base])
                g.repad(pad_m)
                geoms.append(g)
    return geoms


def load_package_geometries(package="robot7dof_description", links=DEFAULT_ROBOT7DOF_LINKS,
                            subdir="meshes/collision", pad_m=0.012, package_roots=None):
    """Nạp trực tiếp các file `<link>.STL` từ thư mục collision của gói mô tả robot (dự phòng khi chưa có URDF)."""
    geoms = []
    for name in links:
        path = None
        for ext in (".STL", ".stl"):
            path = resolve_mesh_uri(f"package://{package}/{subdir}/{name}{ext}", package_roots=package_roots)
            if path is not None:
                break
        if path is None:
            continue
        try:
            g = _build_mesh_geometry(name, load_stl_vertices(path), pad_m=pad_m)
            if g is not None:
                geoms.append(g)
        except Exception:  # noqa: BLE001
            continue
    return geoms


def _clip_to_near_plane(P, z_near=0.05):
    """Cắt tập đỉnh lồi của 1 phần con qua mặt phẳng gần z = z_near để tránh lật hình chiếu."""
    front = P[:, 2] >= z_near
    if not np.any(front):
        return None
    if np.all(front):
        return P
    pf = P[front]
    pb = P[~front]
    anchors = pf if pf.shape[0] <= 16 else pf[np.linspace(0, pf.shape[0] - 1, 16, dtype=int)]
    diff = anchors[None, :, :] - pb[:, None, :]
    t = (z_near - pb[:, None, 2:3]) / np.maximum(diff[:, :, 2:3], 1e-6)
    clipped = (pb[:, None, :] + t * diff).reshape(-1, 3)
    return np.vstack([pf, clipped]).astype(np.float32, copy=False)


class RobotMasker:
    """Chiếu các khâu robot 3D (phân rã bao lồi con theo độ lõm + quét tiên đoán vận tốc) lên ảnh camera."""

    def __init__(self, K, D, geometries, pad_m=0.012, dilate_px=4,
                 front_clear=True, z_front_margin_m=0.04, trail_frames=1,
                 lead_s=0.04, max_lead_m=0.035):
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        self.D = np.asarray(D, dtype=np.float64).ravel() if D is not None else np.zeros(5, dtype=np.float64)
        self._fx = np.float32(self.K[0, 0])
        self._fy = np.float32(self.K[1, 1])
        self._cx = np.float32(self.K[0, 2])
        self._cy = np.float32(self.K[1, 2])
        d5 = np.zeros(5, dtype=np.float32)
        d5[:min(5, self.D.size)] = self.D[:min(5, self.D.size)]
        self._k1, self._k2, self._p1, self._p2, self._k3 = d5
        self._has_rational_d = bool(self.D.size > 5 and np.any(self.D[5:] != 0.0))

        self.geometries = list(geometries)
        self.pad_m = max(0.0, float(pad_m))
        self.dilate_px = max(0, int(dilate_px))
        self.front_clear = bool(front_clear)
        self.z_front_margin_m = max(0.0, float(z_front_margin_m))
        self.trail_frames = max(0, int(trail_frames))
        self.lead_s = max(0.0, float(lead_s))
        self.max_lead_m = max(0.0, float(max_lead_m))
        self._zero = np.zeros(3, dtype=np.float64)
        # Bộ đệm vòng uint8 thu gọn gồm các cặp (c_buf_uint8, bbox_r_hoac_None)
        self._trail = deque(maxlen=self.trail_frames + 1)
        self._trail_shape = None
        # Bộ đệm tạm tái sử dụng nội bộ (triệt tiêu mmap/page-fault mỗi khung)
        self._scratch_key = None
        self._patch_a = self._patch_b = self._ceff_flat = None
        self._zr_flat = self._z_flat = None
        self._u8_a = self._u8_b = self._u8_c = None
        # Bộ đệm lưu trạng thái tĩnh & mốc trước đó để tính tiên đoán vận tốc
        self._prev_tfs = None
        self._prev_stamp = None
        self._same_pose_streak = 0
        self._static_key = None
        self._static_cache = None  # (sl_r, c_eff, polys_px, render_div)
        self.link_names = tuple(dict.fromkeys(g.link_name for g in self.geometries))

    @classmethod
    def from_urdf(cls, urdf_xml, K, D, skip_links=DEFAULT_SKIP_LINKS, pad_m=0.012,
                  package_roots=None, **kwargs):
        geoms = parse_urdf_geometries(urdf_xml, skip_links=skip_links, pad_m=pad_m, package_roots=package_roots)
        return cls(K, D, geoms, pad_m=pad_m, **kwargs)

    @classmethod
    def from_package(cls, K, D, package="robot7dof_description", links=DEFAULT_ROBOT7DOF_LINKS,
                     pad_m=0.012, package_roots=None, **kwargs):
        geoms = load_package_geometries(package=package, links=links, pad_m=pad_m, package_roots=package_roots)
        return cls(K, D, geoms, pad_m=pad_m, **kwargs)

    def set_pad(self, pad_m):
        val = max(0.0, float(pad_m))
        if abs(val - self.pad_m) < 1e-6:
            return
        self.pad_m = val
        for g in self.geometries:
            g.repad(val)
        self.reset()

    def set_trail(self, trail_frames):
        val = max(0, int(trail_frames))
        if val != self.trail_frames:
            self.trail_frames = val
            self._trail = deque(self._trail, maxlen=val + 1)
            self._same_pose_streak = 0
            self._static_cache = None

    def reset(self):
        self._trail.clear()
        self._prev_tfs = None
        self._prev_stamp = None
        self._same_pose_streak = 0
        self._static_key = None
        self._static_cache = None

    def _ensure_scratch(self, h, w, render_div):
        hr = (h + render_div - 1) // render_div
        wr = (w + render_div - 1) // render_div
        if self._scratch_key == (h, w, render_div):
            return hr, wr
        n_r = hr * wr
        n_hd_pad = (hr * render_div) * (wr * render_div)
        self._patch_a = np.empty(n_r, dtype=np.uint8)
        self._patch_b = np.empty(n_r, dtype=np.uint8)
        self._ceff_flat = np.empty(n_r, dtype=np.uint8)
        self._zr_flat = np.empty(n_r, dtype=np.uint16)
        self._z_flat = np.empty(n_hd_pad, dtype=np.uint16)
        self._u8_a = np.empty(n_hd_pad, dtype=np.uint8)
        self._u8_b = np.empty(n_hd_pad, dtype=np.uint8)
        self._u8_c = np.empty(n_hd_pad, dtype=np.uint8)
        self._scratch_key = (h, w, render_div)
        return hr, wr

    def _acquire_slot(self, hr, wr):
        """Lấy 1 mảng uint8 (hr, wr) đã xóa sạch về 0 (tái sử dụng ô cũ nhất khi bộ đệm vòng đã đầy)."""
        if self._trail_shape != (hr, wr):
            self._trail.clear()
            self._trail_shape = (hr, wr)
        if len(self._trail) == self._trail.maxlen:
            c_buf, old_bbox = self._trail.popleft()
            if old_bbox is not None:
                oy0, oy1, ox0, ox1 = old_bbox
                c_buf[oy0:oy1, ox0:ox1] = 0
            return c_buf
        return np.zeros((hr, wr), dtype=np.uint8)

    def _poses_unchanged(self, T_cam_links):
        if self._prev_tfs is None or len(T_cam_links) != len(self._prev_tfs):
            return False
        for k, T in T_cam_links.items():
            Tp = self._prev_tfs.get(k)
            if Tp is None or float(np.max(np.abs(T - Tp))) > 5e-4:
                return False
        return True

    def _project_safe(self, pts_3d):
        """Chiếu 3D -> 2D thuần numpy float32 (~0.04 ms), chặn đảo dấu k2*r^4 khi khâu sát camera."""
        if self._has_rational_d:
            uv, _ = cv2.projectPoints(
                pts_3d.reshape(-1, 1, 3).astype(np.float64), self._zero, self._zero, self.K, self.D
            )
            return uv.reshape(-1, 2).astype(np.float32)
        z = np.maximum(pts_3d[:, 2], np.float32(1e-4))
        x = pts_3d[:, 0] / z
        y = pts_3d[:, 1] / z
        r2 = x * x + y * y
        r2c = np.minimum(r2, np.float32(1.44))
        rad = np.maximum(
            np.float32(1.0) + r2c * (self._k1 + r2c * (self._k2 + r2c * self._k3)),
            np.float32(0.2),
        )
        if float(r2.max()) > 1.44:
            sc = np.where(r2 > 1.44, np.float32(1.2) / np.sqrt(np.maximum(r2, np.float32(1e-12))), np.float32(1.0))
            xc, yc = x * sc, y * sc
        else:
            xc, yc = x, y
        xy2 = np.float32(2.0) * xc * yc
        xd = x * rad + self._p1 * xy2 + self._p2 * (r2c + np.float32(2.0) * xc * xc)
        yd = y * rad + self._p1 * (r2c + np.float32(2.0) * yc * yc) + self._p2 * xy2
        out = np.empty((pts_3d.shape[0], 2), dtype=np.float32)
        out[:, 0] = self._fx * xd + self._cx
        out[:, 1] = self._fy * yd + self._cy
        return out

    @staticmethod
    def _extract_contours(mask_r, ux0_r, uy0_r, render_div):
        """Trích đường bao lõm chính xác từ mặt nạ khung hiện tại (có dịch tâm pixel render_div // 2)."""
        cnts, _ = cv2.findContours(mask_r, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        eps = 2.0 / float(render_div)
        off = np.array([ux0_r, uy0_r], dtype=np.int32)
        half = render_div // 2 if render_div > 1 else 0
        polys = []
        for c in cnts:
            if c.shape[0] < 3:
                continue
            approx = cv2.approxPolyDP(c, eps, True).reshape(-1, 2)
            if approx.shape[0] < 3:
                continue
            polys.append(((approx + off) * render_div + half).tolist())
        return polys

    def _finalize_mask(self, h, w, sl_r, c_eff, polys_px, render_div, depth16):
        """Chuyển mặt nạ độ sâu từ lưới thu gọn sang độ phân giải gốc (bội 2x2 chuẩn cả khi kích thước lẻ)."""
        uy0_r, uy1_r, ux0_r, ux1_r = sl_r
        uy0, uy1 = uy0_r * render_div, min(h, uy1_r * render_div)
        ux0, ux1 = ux0_r * render_div, min(w, ux1_r * render_div)
        hd_h, hd_w = uy1 - uy0, ux1 - ux0
        full_h, full_w = c_eff.shape[0] * render_div, c_eff.shape[1] * render_div
        out = np.zeros((h, w), dtype=bool)

        if depth16 is not None and self.front_clear:
            z_r = self._zr_flat[:c_eff.size].reshape(c_eff.shape)
            np.take(_CODE_TO_Z_MM, c_eff, out=z_r)
            if render_div == 1:
                z_eff = z_r
            else:
                z_full = self._z_flat[:full_h * full_w].reshape(full_h, full_w)
                cv2.resize(z_r, (full_w, full_h), dst=z_full, interpolation=cv2.INTER_NEAREST)
                z_eff = z_full[:hd_h, :hd_w]
            n_px = hd_h * hd_w
            buf_a = self._u8_a[:n_px].reshape(hd_h, hd_w)
            buf_b = self._u8_b[:n_px].reshape(hd_h, hd_w)
            buf_c = self._u8_c[:n_px].reshape(hd_h, hd_w)
            d_sub = np.asarray(depth16, dtype=np.uint16)[uy0:uy1, ux0:ux1]
            cv2.compare(z_eff, 65535, cv2.CMP_LT, dst=buf_c)
            cv2.compare(d_sub, z_eff, cv2.CMP_GE, dst=buf_a)
            cv2.compare(d_sub, 0, cv2.CMP_EQ, dst=buf_b)
            cv2.bitwise_or(buf_a, buf_b, dst=buf_a)
            cv2.bitwise_and(buf_c, buf_a, dst=buf_a)
            mask_sub = buf_a
        else:
            if render_div == 1:
                mask_sub = c_eff
            else:
                m_full = self._u8_a[:full_h * full_w].reshape(full_h, full_w)
                cv2.resize(c_eff, (full_w, full_h), dst=m_full, interpolation=cv2.INTER_NEAREST)
                mask_sub = m_full[:hd_h, :hd_w]

        np.not_equal(mask_sub, 0, out=out[uy0:uy1, ux0:ux1])
        return out, polys_px

    def mask(self, shape, T_cam_links, depth16=None, stamp=None):
        """Trả về `(exclude_bool, polys_px)`:
          - exclude_bool: mảng (H, W) bool (True = bỏ qua vì thuộc thân robot), gồm cả vết trượt `trail_frames`.
          - polys_px: list đa giác 2D [[u, v], ...] bám sát khung hiện tại (có bù cạnh dẫn, không kéo đuôi cũ).
        """
        h, w = int(shape[0]), int(shape[1])
        if not self.geometries or not T_cam_links:
            self.reset()
            return None, []

        render_div = 2 if max(h, w) >= 960 else 1
        hr, wr = self._ensure_scratch(h, w, render_div)

        param_key = (
            h, w, self.pad_m, self.dilate_px, self.z_front_margin_m,
            self.trail_frames, self.lead_s, self.max_lead_m,
        )
        if param_key != self._static_key:
            self._static_key = param_key
            self._trail.clear()
            self._same_pose_streak = 0
            self._static_cache = None

        # Số khung tĩnh cần đợi để cả vết cũ lẫn khung có tiên đoán cạnh dẫn xả hết khỏi _trail
        settle_frames = self.trail_frames + (1 if self.lead_s > 0.0 else 0)

        prev_tfs_for_vel = None
        dt_vel = 0.0
        if self._poses_unchanged(T_cam_links):
            self._same_pose_streak += 1
            if stamp is not None:
                self._prev_stamp = float(stamp)
            if self._static_cache is not None and self._same_pose_streak > settle_frames:
                sl_r, c_eff, polys_px, rdiv = self._static_cache
                return self._finalize_mask(h, w, sl_r, c_eff, polys_px, rdiv, depth16)
        else:
            if (self.lead_s > 0.0 and self.max_lead_m > 0.0 and stamp is not None
                    and self._prev_stamp is not None and self._prev_tfs is not None):
                dt = float(stamp) - self._prev_stamp
                if 0.005 <= dt <= 0.25:
                    prev_tfs_for_vel = self._prev_tfs
                    dt_vel = dt
            self._prev_tfs = {k: np.array(v, dtype=np.float32, copy=True) for k, v in T_cam_links.items()}
            self._prev_stamp = None if stamp is None else float(stamp)
            self._same_pose_streak = 0
            self._static_cache = None

        # 1. Biến đổi 3D theo từng khâu + quét tiên đoán cạnh dẫn khi khâu thực sự chuyển động
        vis_blocks = []
        part_jobs = []
        offset = 0
        z_margin = self.z_front_margin_m

        for g in self.geometries:
            T = T_cam_links.get(g.link_name)
            if T is None or g.padded_verts.shape[0] == 0:
                continue
            R = np.asarray(T[:3, :3], dtype=np.float32)
            t = np.asarray(T[:3, 3], dtype=np.float32)
            P = g.padded_verts @ R.T + t
            spans = g.part_spans if g.part_spans is not None else [(0, P.shape[0])]

            P_lead = None
            if prev_tfs_for_vel is not None:
                Tp = prev_tfs_for_vel.get(g.link_name)
                if Tp is not None and float(np.max(np.abs(T - Tp))) > 1e-3:
                    P_prev = g.padded_verts @ Tp[:3, :3].T + Tp[:3, 3]
                    dP = P - P_prev
                    max_d = math.sqrt(float(np.max(np.einsum("ij,ij->i", dP, dP))))
                    if max_d > 0.0015:
                        alpha = min(self.lead_s / dt_vel, self.max_lead_m / max_d)
                        P_lead = P + np.float32(alpha) * dP

            if P_lead is None and float(P[:, 2].min()) >= 0.05:
                vis_blocks.append(P)
                pz = P[:, 2]
                for a, b in spans:
                    if b - a < 3:
                        continue
                    z_code = _z_mm_to_code((float(pz[a:b].min()) - z_margin) * 1000.0)
                    part_jobs.append((offset + a, offset + b, z_code))
                offset += P.shape[0]
            else:
                for a, b in spans:
                    if b - a < 3:
                        continue
                    Pa = P[a:b] if P_lead is None else np.vstack([P[a:b], P_lead[a:b]])
                    Ps = Pa if float(Pa[:, 2].min()) >= 0.05 else _clip_to_near_plane(Pa, z_near=0.05)
                    if Ps is None or Ps.shape[0] < 3:
                        continue
                    z_code = _z_mm_to_code((float(Ps[:, 2].min()) - z_margin) * 1000.0)
                    vis_blocks.append(Ps)
                    part_jobs.append((offset, offset + Ps.shape[0], z_code))
                    offset += Ps.shape[0]

        # 2. Chiếu gộp và tô từng bao lồi con bằng cv2.fillConvexPoly (100% hợp nhất, không đục lỗ XOR)
        dpx_r = int(math.ceil(self.dilate_px / float(render_div))) if self.dilate_px > 0 else 0
        ker = _dilate_kernel(dpx_r) if dpx_r > 0 else None
        cur_polys = []

        if vis_blocks or self._trail:
            c_buf = self._acquire_slot(hr, wr)
            cur_bbox = None

            if vis_blocks and part_jobs:
                uv_all = self._project_safe(np.vstack(vis_blocks))
                if render_div > 1:
                    uv_all *= np.float32(1.0 / render_div)
                all_fin = bool(np.all(np.isfinite(uv_all)))

                hull_polys = []
                gx0, gy0, gx1, gy1 = wr, hr, 0, 0
                for s0, s1, z_code in part_jobs:
                    uv2 = uv_all[s0:s1]
                    if not all_fin:
                        uv2 = uv2[np.all(np.isfinite(uv2), axis=1)]
                        if uv2.shape[0] < 3:
                            continue
                    u_min = float(uv2[:, 0].min())
                    u_max = float(uv2[:, 0].max())
                    v_min = float(uv2[:, 1].min())
                    v_max = float(uv2[:, 1].max())
                    if u_max < -dpx_r or u_min >= wr + dpx_r or v_max < -dpx_r or v_min >= hr + dpx_r:
                        continue
                    hull = cv2.convexHull(uv2).reshape(-1, 2)
                    if hull.shape[0] < 3:
                        continue
                    hi = np.clip(np.rint(hull), -16384.0, 16384.0).astype(np.int32)
                    hull_polys.append((z_code, hi))
                    lo_u, hi_u = int(hi[:, 0].min()), int(hi[:, 0].max())
                    lo_v, hi_v = int(hi[:, 1].min()), int(hi[:, 1].max())
                    if lo_u < gx0:
                        gx0 = lo_u
                    if hi_u > gx1:
                        gx1 = hi_u
                    if lo_v < gy0:
                        gy0 = lo_v
                    if hi_v > gy1:
                        gy1 = hi_v

                if hull_polys:
                    fx0 = max(0, gx0 - dpx_r - 1)
                    fy0 = max(0, gy0 - dpx_r - 1)
                    fx1 = min(wr, gx1 + dpx_r + 2)
                    fy1 = min(hr, gy1 + dpx_r + 2)
                    if fx1 > fx0 and fy1 > fy0:
                        ph, pw = fy1 - fy0, fx1 - fx0
                        patch = self._patch_a[:ph * pw].reshape(ph, pw)
                        patch.fill(0)
                        off_xy = np.array([fx0, fy0], dtype=np.int32)
                        hull_polys.sort(key=lambda item: item[0])  # tăng dần: xa -> gần
                        for c_val, hi in hull_polys:
                            cv2.fillConvexPoly(patch, hi - off_xy, int(c_val))
                        if ker is not None:
                            patch_cur = self._patch_b[:ph * pw].reshape(ph, pw)
                            cv2.dilate(patch, ker, dst=patch_cur)
                        else:
                            patch_cur = patch
                        c_buf[fy0:fy1, fx0:fx1] = patch_cur
                        cur_bbox = (fy0, fy1, fx0, fx1)
                        # Trích đường viền hiển thị trực tiếp từ khung hiện tại (không kéo đuôi vết cũ)
                        cur_polys = self._extract_contours(patch_cur, fx0, fy0, render_div)

            self._trail.append((c_buf, cur_bbox))

        # 3. Hợp vết trượt bằng cv2.max uint8 trên bộ đệm tái sử dụng (triệt bóng ma TemporalFilterMM)
        active_bboxes = [bb for _, bb in self._trail if bb is not None]
        if not active_bboxes:
            self._trail.clear()
            self._static_cache = None
            return None, []

        uy0_r = min(b[0] for b in active_bboxes)
        uy1_r = max(b[1] for b in active_bboxes)
        ux0_r = min(b[2] for b in active_bboxes)
        ux1_r = max(b[3] for b in active_bboxes)
        sl_r = (uy0_r, uy1_r, ux0_r, ux1_r)

        ch, cw = uy1_r - uy0_r, ux1_r - ux0_r
        c_eff = self._ceff_flat[:ch * cw].reshape(ch, cw)
        if len(self._trail) == 1:
            np.copyto(c_eff, self._trail[0][0][uy0_r:uy1_r, ux0_r:ux1_r])
        else:
            it = iter(self._trail)
            b0 = next(it)[0][uy0_r:uy1_r, ux0_r:ux1_r]
            b1 = next(it)[0][uy0_r:uy1_r, ux0_r:ux1_r]
            cv2.max(b0, b1, dst=c_eff)
            for cb, _ in it:
                cv2.max(c_eff, cb[uy0_r:uy1_r, ux0_r:ux1_r], dst=c_eff)

        if not cv2.countNonZero(c_eff):
            self._static_cache = None
            return None, []

        if self._same_pose_streak >= settle_frames:
            self._static_cache = (sl_r, c_eff.copy(), cur_polys, render_div)
        return self._finalize_mask(h, w, sl_r, c_eff, cur_polys, render_div, depth16)