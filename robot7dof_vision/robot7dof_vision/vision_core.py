"""Phần tính toán thuần (không cần ROS): ước lượng tư thế bảng, marker đơn, độ sâu."""
import cv2
import numpy as np

from .geometry import make_T


def estimate_board_pose(det, spec, K, D, min_markers=3):
    """det: {id: (4,2)} -> dict(T=T_opt_board (m), rms px, n, ids) hoặc None.

    T_opt_board đổi điểm trong hệ board (m) sang hệ quang học của camera màu.
    """
    ids = [i for i in sorted(det) if i in spec.ids]
    if len(ids) < min_markers:
        return None
    obj = np.vstack([spec.corners_mm(i) / 1000.0 for i in ids])
    img = np.vstack([det[i] for i in ids])
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    if hasattr(cv2, "solvePnPRefineLM"):
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, D, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    err = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
    R, _ = cv2.Rodrigues(rvec)
    T = make_T(R, tvec.reshape(3))
    # bảng phải quay mặt về camera: trục z của bảng (trong hệ quang học) hướng ngược trục nhìn
    if R[2, 2] > 0:
        return None
    return {"T": T, "rms": float(np.sqrt(np.mean(err ** 2))), "max_err": float(err.max()),
            "n": len(ids), "ids": ids}


def estimate_marker_center(corners, size_m, K, D):
    """Một marker vuông: -> (tâm trong hệ quang học (m), sai số chiếu lại px) hoặc None."""
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=float)
    ok, rvec, tvec = cv2.solvePnP(obj, corners, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - corners) ** 2, axis=1))))
    return tvec.reshape(3), rms


def depth_at(depth_m, u, v, win=2):
    """Trung vị độ sâu (m) trong ô (2win+1)^2 quanh pixel (u, v); NaN nếu không có điểm hợp lệ."""
    h, w = depth_m.shape
    u, v = int(round(u)), int(round(v))
    if not (0 <= u < w and 0 <= v < h):
        return float("nan")
    patch = depth_m[max(0, v - win):v + win + 1, max(0, u - win):u + win + 1]
    vals = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(vals)) if vals.size else float("nan")


def deproject(u, v, z, K, D):
    """Pixel (u, v) + độ sâu z (m) -> điểm 3D trong hệ quang học (bỏ méo ống kính trước)."""
    p = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), K, D).reshape(2)
    return np.array([p[0] * z, p[1] * z, z])


def depth_to_meters(arr, encoding):
    if encoding in ("16UC1", "mono16"):
        return arr.astype(np.float32) / 1000.0
    if encoding == "32FC1":
        out = arr.astype(np.float32)
        out[~np.isfinite(out)] = 0.0
        return out
    raise ValueError(f"không hỗ trợ encoding độ sâu {encoding}")


def quad_center(c):
    """Tâm ảnh của hình vuông = giao 2 đường chéo (đúng cả khi bị phối cảnh)."""
    p1, p2, p3, p4 = (np.append(v, 1.0) for v in c)
    x = np.cross(np.cross(p1, p3), np.cross(p2, p4))
    return x[:2] / x[2] if abs(x[2]) > 1e-12 else c.mean(axis=0)


def ray_plane_world(u, v, K, D, T_world_opt, z_plane):
    """Tia qua pixel (u, v) cắt mặt phẳng z = z_plane (world, m) -> điểm world hoặc None."""
    p = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), K, D).reshape(2)
    d = T_world_opt[:3, :3] @ np.array([p[0], p[1], 1.0])
    o = T_world_opt[:3, 3]
    if abs(d[2]) < 1e-9:
        return None
    s = (z_plane - o[2]) / d[2]
    return o + s * d if s > 0 else None
