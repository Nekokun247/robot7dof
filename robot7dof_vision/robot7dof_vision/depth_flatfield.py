"""Đo bản đồ hiệu chỉnh độ sâu theo vị trí từ mặt ván trống (làm phẳng, flat-field).

    ros2 run robot7dof_vision depth_flatfield                      # khi camera.launch.py đang chạy (profile hd)
    ros2 run robot7dof_vision depth_flatfield --ros-args -p frames:=60 -p degree:=3

ĐIỀU KIỆN: mặt ván phải phẳng thật (kiểm tra bằng thước thép đặt nghiêng qua giữa vùng đo, khe hở < 1 mm).
Công cụ coi mọi độ cong còn lại trong ảnh độ sâu là sai số của camera và bù nó.

Cách làm, trên ảnh độ sâu GỐC của cảm biến (trước khi căn theo ảnh màu):
  1. thu N khung, lấy trung vị theo thời gian; áp hệ số inv_offset chung hiện tại;
  2. khoanh vùng ván trống bằng chuột (tránh đế robot, cột gá, dây);
  3. khớp mặt phẳng (bỏ điểm lệch > 10 mm như vật lạ);
  4. phần dư tính trong miền nghịch đảo độ sâu: c(u, v) = 1/z_đo − 1/z_mặt phẳng (đúng miền sinh ra sai số của
     camera stereo: lệch độ lệch ảnh), khớp bằng đa thức theo tọa độ ảnh chuẩn hóa (bậc tự chọn 2..6
     theo kiểm tra chéo, hoặc -p degree:=n);
  5. kiểm tra chéo: khớp trên một nửa số điểm (bàn cờ ô 40 px), đánh giá trên nửa kia;
  6. lưu ~/.ros/robot7dof_vision/depth_bias_<w>x<h>.yaml và ảnh phần dư trước/sau.
depth_filter đọc file này khi khởi động (align:=sw) và áp: 1/z_đúng = 1/z_đo − c(u, v) − inv_offset.
Chỉ bù phần cong; độ xa tuyệt đối vẫn do inv_offset quyết định (A7).
"""
import datetime
import os
import sys
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .preprocess import poly_terms
from .ros_utils import DATA_DIR, camera_info_KD, depth16_view, spin_in_thread, stop_spin


def fit_bias(z_m, K, D, mask, degree=3, outlier_mm=10.0):
    """z_m: ảnh độ sâu (m) đã áp inv_offset chung; mask: vùng ván. Trả về dict kết quả."""
    h, w = z_m.shape
    vv, uu = np.mgrid[0:h, 0:w]
    m = mask & (z_m > 0)
    pts = np.stack([uu[m], vv[m]], 1).astype(np.float32).reshape(-1, 1, 2)
    nrm = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    z = z_m[m].astype(np.float64)
    X, Y = nrm[:, 0] * z, nrm[:, 1] * z
    keep = np.ones(z.size, bool)
    for _ in range(4):                                     # mặt phẳng bền vững
        A = np.column_stack([X, Y, np.ones_like(X)])
        coef, *_ = np.linalg.lstsq(A[keep], z[keep], rcond=None)
        r = z - A @ coef
        keep = np.abs(r) < outlier_mm / 1000.0
    # độ sâu của mặt phẳng dọc theo tia từng pixel: z = a·x·z + b·y·z + c -> z = c / (1 − a·x − b·y)
    a, b, c0 = coef
    zp = c0 / (1.0 - a * nrm[:, 0] - b * nrm[:, 1])
    cres = 1.0 / z - 1.0 / zp                              # 1/m
    xn, yn = (uu[m] - K[0, 2]) / K[0, 0], (vv[m] - K[1, 2]) / K[1, 1]
    T = poly_terms(xn, yn, degree)
    # kiểm tra chéo: bàn cờ ô 40 px
    chk = (((uu[m] // 40) + (vv[m] // 40)) % 2 == 0)
    tr, te = keep & chk, keep & ~chk
    pc, *_ = np.linalg.lstsq(T[tr], cres[tr], rcond=None)
    pred = T @ pc

    def mm_err(cr, sel):                                   # sai số độ sâu (mm) tương ứng với phần dư 1/z
        zz = 1.0 / (1.0 / zp[sel] + cr[sel])
        return (zz - zp[sel]) * 1000.0

    before = mm_err(cres, te)
    after = mm_err(cres - pred, te)
    pc_all, *_ = np.linalg.lstsq(T[keep], cres[keep], rcond=None)   # hệ số cuối: dùng hết điểm
    # độ lõm (giống image_quality): phần bậc hai của độ sâu quanh tâm vùng
    rho2 = (X - X[keep].mean()) ** 2 + (Y - Y[keep].mean()) ** 2
    A2 = np.column_stack([X, Y, np.ones_like(X), rho2])
    c2, *_ = np.linalg.lstsq(A2[keep], z[keep], rcond=None)
    bowl = float(-c2[3] * rho2[keep].max() * 1000)
    res_img_b = np.full((h, w), np.nan, np.float32)
    res_img_a = np.full((h, w), np.nan, np.float32)
    idx = np.flatnonzero(m.ravel())
    eb = mm_err(cres, np.ones_like(keep))
    ea = mm_err(cres - T @ pc_all, np.ones_like(keep))
    eb[~keep] = np.nan
    ea[~keep] = np.nan
    res_img_b.ravel()[idx] = eb
    res_img_a.ravel()[idx] = ea
    bounds = [float(xn[keep].min()), float(xn[keep].max()), float(yn[keep].min()), float(yn[keep].max())]
    return {"coef": pc_all, "degree": degree, "n": int(keep.sum()), "bowl_mm": bowl, "bounds": bounds,
            "rms_before_mm": float(np.sqrt(np.mean(before ** 2))), "rms_after_mm": float(np.sqrt(np.mean(after ** 2))),
            "p99_before_mm": float(np.percentile(np.abs(before), 99)),
            "p99_after_mm": float(np.percentile(np.abs(after), 99)),
            "plane_dist_mm": float(c0 * 1000), "resid_before": res_img_b, "resid_after": res_img_a}


def resid_png(res, rng_mm=6.0):
    g = np.clip((np.nan_to_num(-res) + rng_mm) / (2 * rng_mm) * 255, 0, 255).astype(np.uint8)
    img = cv2.applyColorMap(g, cv2.COLORMAP_JET)
    img[np.isnan(res)] = 0
    return img


class Collect(Node):
    def __init__(self):
        super().__init__("depth_flatfield")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("info_topic", "/camera/depth/camera_info")
        self.declare_parameter("frames", 60)
        self.declare_parameter("degree", 0)                # 0 = tự chọn bậc 2..6 theo kiểm tra chéo
        self.declare_parameter("inv_offset", 0.0)          # 0 = lấy từ node /depth_filter đang chạy
        self.declare_parameter("force", False)             # lưu kể cả khi cải thiện ít (khi chắc chắn ván phẳng)
        self.declare_parameter("roi", [0, 0, 0, 0])          # u0 v0 u1 v1 trên ảnh độ sâu; 0 = khoanh bằng chuột
        # (khoanh được nhiều vùng: Enter sau mỗi vùng, Esc khi xong; vật nhỏ trong vùng tự bị loại)
        self.frames, self.info = [], None
        self.n = int(self.get_parameter("frames").value)
        self.create_subscription(Image, self.get_parameter("depth_topic").value, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self.on_info,
                                 qos_profile_sensor_data)

    def on_info(self, m):
        self.info = m

    def inv_offset_from_filter(self, timeout=3.0):
        """Đọc inv_offset của node depth_filter đang chạy (để đo cùng hệ số mà ảnh đang dùng)."""
        from rcl_interfaces.srv import GetParameters
        cli = self.create_client(GetParameters, "/depth_filter/get_parameters")
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        req = GetParameters.Request()
        req.names = ["inv_offset"]
        fut = cli.call_async(req)
        t_end = time.time() + timeout
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        try:
            return float(fut.result().values[0].double_value)
        except Exception:  # noqa: BLE001
            return None

    def on_depth(self, m):
        if len(self.frames) < self.n:
            self.frames.append(depth16_view(m).copy())


def main(args=None):
    rclpy.init(args=args)
    node = Collect()
    ex, th = spin_in_thread(node)
    print(f"thu {node.n} khung ảnh độ sâu gốc, để ván trống và cảnh đứng yên ...", flush=True)
    t_end = time.time() + 30
    while (len(node.frames) < node.n or node.info is None) and time.time() < t_end:
        time.sleep(0.1)
    frames, info = node.frames, node.info
    g = lambda k: node.get_parameter(k).value  # noqa: E731
    deg, inv, roi, force = int(g("degree")), float(g("inv_offset")), [int(v) for v in g("roi")], bool(g("force"))
    if inv == 0.0:
        inv = node.inv_offset_from_filter()
        if inv is None:
            print("không đọc được inv_offset từ /depth_filter: truyền -p inv_offset:=<số>")
            stop_spin(ex, th)
            node.destroy_node()
            rclpy.try_shutdown()
            return 1
    print(f"inv_offset đang dùng: {inv}")
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    if len(frames) < 5 or info is None:
        print("không đủ khung hoặc chưa có camera_info: camera đã chạy chưa?")
        return 1
    if (info.width, info.height) != (frames[0].shape[1], frames[0].shape[0]):
        print("camera_info khác cỡ ảnh độ sâu: hãy chạy camera.launch.py với align:=sw (ảnh độ sâu gốc)")
        return 1
    K, D = camera_info_KD(info)
    st = np.stack(frames).astype(np.float32)
    st[st == 0] = np.nan
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            med = np.nan_to_num(np.nanmedian(st, axis=0))
    z = np.where(med > 0, 1.0 / (1.0 / np.maximum(med / 1000.0, 1e-6) - inv), 0.0)
    h, w = z.shape
    rois = []
    if len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]:
        rois = [roi]
    else:
        v = z > 0
        lo, hi = np.percentile(z[v], [2, 98])
        vis = cv2.applyColorMap(np.clip((hi - z) / max(hi - lo, 1e-3) * 255, 0, 255).astype(np.uint8),
                                cv2.COLORMAP_TURBO)
        vis[~v] = 0
        try:
            win = "Khoanh cac vung van trong: Enter sau moi vung, Esc khi xong"
            boxes = cv2.selectROIs(win, vis, showCrosshair=True)
            cv2.destroyAllWindows()
        except cv2.error:
            boxes = []
        rois = [[int(x), int(y), int(x + ww), int(y + hh)] for x, y, ww, hh in boxes if ww >= 50 and hh >= 50]
        if not rois:
            print("chưa khoanh vùng nào đủ lớn (>= 50 px) hoặc không mở được cửa sổ; truyền -p roi:=\"[u0,v0,u1,v1]\"")
            return 1
    mask = np.zeros((h, w), bool)
    for r0 in rois:
        mask[r0[1]:r0[3], r0[0]:r0[2]] = True
    roi = rois
    if deg > 0:
        r = fit_bias(z, K, D, mask, deg)
    else:                                                  # chọn bậc theo sai số trên nửa điểm không dùng để khớp
        print("chọn bậc đa thức (RMS sau hiệu chỉnh, kiểm tra chéo):")
        best = None
        for dg in (2, 3, 4, 5, 6):
            rr = fit_bias(z, K, D, mask, dg)
            print(f"  bậc {dg}: {rr['rms_after_mm']:.3f} mm")
            if best is None or rr["rms_after_mm"] < best["rms_after_mm"] - 0.02:   # bậc cao chỉ khi tốt hơn rõ
                best = rr
        r, deg = best, best["degree"]
        print(f"  -> dùng bậc {deg}")
    out_dir = os.path.join(DATA_DIR, f"flatfield_{datetime.datetime.now():%Y%m%d_%H%M%S}")
    os.makedirs(out_dir, exist_ok=True)
    cv2.imwrite(os.path.join(out_dir, "resid_before.png"), resid_png(r["resid_before"]))
    cv2.imwrite(os.path.join(out_dir, "resid_after.png"), resid_png(r["resid_after"]))
    cover = 100.0 * mask.sum() / mask.size
    print(f"\nvùng (ảnh độ sâu {w}x{h}) = {roi}, phủ {cover:.0f} % ảnh, {r['n']} điểm, "
          f"mặt phẳng cách camera {r['plane_dist_mm']:.0f} mm")
    print("  lưu ý: lần chạy sau GHI ĐÈ lần trước; ngoài vùng khoanh, bản đồ giữ giá trị ở biên (không ngoại suy)")
    print(f"độ lõm (+) / lồi (−) tâm → mép vùng: {r['bowl_mm']:+.1f} mm")
    print("sai lệch so với mặt phẳng, trên nửa điểm KHÔNG dùng để khớp (kiểm tra chéo):")
    print(f"  trước hiệu chỉnh: RMS {r['rms_before_mm']:.2f} mm, p99 {r['p99_before_mm']:.2f} mm")
    print(f"  sau hiệu chỉnh  : RMS {r['rms_after_mm']:.2f} mm, p99 {r['p99_after_mm']:.2f} mm")
    gain = 1.0 - r["rms_after_mm"] / max(r["rms_before_mm"], 1e-9)
    smooth = float(np.sqrt(max(r["rms_before_mm"] ** 2 - r["rms_after_mm"] ** 2, 0.0)))
    print(f"phần cong trơn (bù được): RMS {smooth:.2f} mm; phần lồi lõm cục bộ còn lại: RMS {r['rms_after_mm']:.2f} mm "
          f"(giảm {100 * gain:.0f} %)")
    # Phần còn lại sau khi bù (khoảng 1.4–1.7 mm ở camera này) chủ yếu là nhiễu cố định theo vị trí của lưới chấm
    # hồng ngoại: không bù được bằng hàm trơn và cũng không trung bình theo thời gian mất. Đáng lưu khi phần cong trơn
    # đủ lớn và kiểm tra chéo giảm rõ.
    good = (gain >= 0.15 and smooth >= 0.8 and r["rms_after_mm"] < 2.0) or (force and gain > 0.05)
    path = os.path.join(DATA_DIR, f"depth_bias_{w}x{h}.yaml")
    if good:
        with open(path, "w", encoding="utf-8") as f:
            f.write(f"# depth_flatfield {datetime.datetime.now():%Y-%m-%d %H:%M}; inv_offset lúc đo {inv}\n")
            f.write(f"image_width: {w}\nimage_height: {h}\ndegree: {deg}\n")
            f.write(f"K: [{', '.join(f'{v:.6f}' for v in K.ravel())}]\n")
            f.write(f"coef: [{', '.join(repr(float(v)) for v in r['coef'])}]\n")
            f.write(f"roi: {roi}\nbounds: [{', '.join(f'{b:.5f}' for b in r['bounds'])}]\n")
            f.write(f"bowl_before_mm: {r['bowl_mm']:.2f}\n")
            f.write(f"rms_before_mm: {r['rms_before_mm']:.3f}\nrms_after_mm: {r['rms_after_mm']:.3f}\n")
        print(f"✓ đã lưu {path}; chạy lại camera.launch.py để depth_filter dùng")
    else:
        print("✗ phần cong trơn nhỏ hoặc bù không giảm rõ: không lưu.\n"
              "  Xem ảnh resid_before.png: sọc theo thanh gỗ / vệt đèn -> do bề mặt ván, đừng bù;\n"
              "  một lòng chảo trơn -> do camera, chạy lại với -p force:=true để lưu")
    print(f"ảnh phần dư (xanh = thấp hơn mặt phẳng, đỏ = cao hơn, thang ±6 mm): {out_dir}")
    return 0 if good else 2


if __name__ == "__main__":
    sys.exit(main())
