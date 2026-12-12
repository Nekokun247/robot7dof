"""Suy thông số nội ảnh màu 1280x720 từ thông số nội 640x480 bằng cách so hai ảnh cùng một cảnh.

    ros2 run robot7dof_vision derive_intrinsics <ảnh_640x480.png> <ảnh_1280x720.png> \
        [--k 453.8,453.8,322.9,243.2] [--d 0.0497,-0.0662,0.00028,0.00074,0]

Hai ảnh chụp cùng một cảnh đứng yên, camera không xê dịch (chụp bằng phím s của camera_view, lần lượt với
profile:=vga và profile:=hd; dùng ảnh color.png). Hai chế độ ảnh của cùng một cảm biến chỉ khác nhau phép
phóng/thu và phép cắt, nên quan hệ giữa hai ảnh là u_hd = s·u_vga + tx, v_hd = s·v_vga + ty. Công cụ tìm s, tx,
ty bằng cách khớp đặc trưng (AKAZE + RANSAC), rồi suy ra:
    fx_hd = s·fx, fy_hd = s·fy, cx_hd = s·cx + tx, cy_hd = s·cy + ty, hệ số méo giữ nguyên.
Kết quả ghi ra ~/.ros/robot7dof_vision/color_intrinsics_1280x720.yaml (được các node ưu tiên dùng).
Ảnh nên có nhiều chi tiết (vân gỗ, giấy in, đồ vật); góc xoay tìm được phải gần 0 và sai số khớp < 1 px.
"""
import argparse
import os
import sys

import cv2
import numpy as np

DEFAULT_K = "453.8,453.8,322.9,243.2"
DEFAULT_D = "0.04968640208244324,-0.06624918431043625,0.0002756044559646398,0.0007387892692349851,0.0"


def estimate_similarity(img_a, img_b):
    """Phép đồng dạng (s, góc, tx, ty) biến tọa độ ảnh a sang ảnh b; trả thêm sai số và số cặp khớp."""
    ga = cv2.cvtColor(img_a, cv2.COLOR_BGR2GRAY) if img_a.ndim == 3 else img_a
    gb = cv2.cvtColor(img_b, cv2.COLOR_BGR2GRAY) if img_b.ndim == 3 else img_b
    if hasattr(cv2, "AKAZE_create"):
        det = cv2.AKAZE_create(threshold=0.0005)
    else:                                               # OpenCV 5: AKAZE nằm trong gói contrib
        det = cv2.ORB_create(nfeatures=4000)
    ka, da = det.detectAndCompute(ga, None)
    kb, db = det.detectAndCompute(gb, None)
    if da is None or db is None or len(ka) < 10 or len(kb) < 10:
        raise RuntimeError("quá ít đặc trưng: chụp cảnh có nhiều chi tiết hơn")
    m = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(da, db, k=2)
    good = [p[0] for p in m if len(p) == 2 and p[0].distance < 0.8 * p[1].distance]
    if len(good) < 10:
        raise RuntimeError(f"chỉ {len(good)} cặp khớp: hai ảnh có đúng cùng một cảnh không?")
    pa = np.float32([ka[g.queryIdx].pt for g in good])
    pb = np.float32([kb[g.trainIdx].pt for g in good])
    M, inl = cv2.estimateAffinePartial2D(pa, pb, method=cv2.RANSAC, ransacReprojThreshold=1.5,
                                         maxIters=5000, confidence=0.999)
    if M is None:
        raise RuntimeError("không tìm được phép biến đổi")
    inl = inl.ravel().astype(bool)
    pa, pb = pa[inl], pb[inl]
    # tinh chỉnh bình phương tối thiểu trên các cặp đúng
    M, _ = cv2.estimateAffinePartial2D(pa, pb, method=cv2.LMEDS)
    s = float(np.hypot(M[0, 0], M[1, 0]))
    ang = float(np.degrees(np.arctan2(M[1, 0], M[0, 0])))
    pred = pa @ M[:, :2].T + M[:, 2]
    rms = float(np.sqrt(np.mean(np.sum((pred - pb) ** 2, axis=1))))
    return s, ang, float(M[0, 2]), float(M[1, 2]), rms, int(inl.sum())


def derive(K, s, tx, ty):
    Kh = K.copy().astype(float)
    Kh[0, 0] *= s
    Kh[1, 1] *= s
    Kh[0, 2] = s * K[0, 2] + tx
    Kh[1, 2] = s * K[1, 2] + ty
    return Kh


def write_yaml(path, K, D, w, h, note):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# {note}\n")
        f.write(f"image_width: {w}\nimage_height: {h}\ncamera_name: gemini_max_color\n")
        f.write("camera_matrix:\n  rows: 3\n  cols: 3\n")
        f.write(f"  data: [{', '.join(f'{v:.4f}' for v in K.ravel())}]\n")
        f.write("distortion_model: plumb_bob\ndistortion_coefficients:\n  rows: 1\n")
        f.write(f"  cols: {len(D)}\n  data: [{', '.join(repr(float(v)) for v in D)}]\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("vga")
    ap.add_argument("hd")
    ap.add_argument("--k", default=DEFAULT_K, help="fx,fy,cx,cy của ảnh 640x480")
    ap.add_argument("--d", default=DEFAULT_D, help="hệ số méo của ảnh 640x480")
    ap.add_argument("--out", default=os.path.expanduser("~/.ros/robot7dof_vision/color_intrinsics_1280x720.yaml"))
    a = ap.parse_args(argv)
    va, hd = cv2.imread(a.vga), cv2.imread(a.hd)
    if va is None or hd is None:
        print("không đọc được ảnh")
        return 1
    fx, fy, cx, cy = (float(x) for x in a.k.split(","))
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    D = np.array([float(x) for x in a.d.split(",")])
    s, ang, tx, ty, rms, n = estimate_similarity(va, hd)
    Kh = derive(K, s, tx, ty)
    print(f"ảnh {va.shape[1]}x{va.shape[0]} -> {hd.shape[1]}x{hd.shape[0]}: tỉ lệ s = {s:.4f}, góc xoay {ang:+.3f}°, "
          f"dịch tx = {tx:.1f} px, ty = {ty:.1f} px; sai số khớp {rms:.2f} px trên {n} cặp")
    print(f"fx fy cx cy (1280x720) = {Kh[0, 0]:.1f} {Kh[1, 1]:.1f} {Kh[0, 2]:.1f} {Kh[1, 2]:.1f}")
    print("(giả thiết phóng x2, cắt 120 px trên/dưới cho: 907.6 907.6 645.8 366.4)")
    ok = abs(ang) < 0.2 and rms < 1.0 and n >= 30
    print("✓ tin cậy" if ok else "✗ chưa tin cậy (góc xoay hoặc sai số lớn, ít cặp khớp): chụp lại cảnh nhiều chi tiết")
    if ok:
        write_yaml(a.out, Kh, D, hd.shape[1], hd.shape[0],
                   f"suy từ ảnh 640x480 bằng derive_intrinsics: s={s:.4f}, tx={tx:.1f}, ty={ty:.1f}, rms={rms:.2f} px")
        print(f"đã ghi {a.out}; chạy lại camera.launch.py để các node dùng")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
