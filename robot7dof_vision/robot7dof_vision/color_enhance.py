"""Node chuẩn hóa màu, nâng sáng gamma cố định và khử nhiễu không gian cho ảnh màu.

ros2 run robot7dof_vision color_enhance --ros-args --params-file config/color_enhance_hd.yaml
# Chỉnh nóng lúc đang chạy:
ros2 param set /color_enhance gamma 1.25
ros2 param set /color_enhance denoise_mode ycrcb
ros2 param set /color_enhance denoise_luma_sigma 15.0
"""

import time

import cv2
import numpy as np

from . import scheduler_probe
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image

from .preprocess import (
    AutoGamma,
    ReferenceNormalizer,
    WHITE_CARD_SRGB,
    denoise_color,
    enhance_color,
)
from .ros_utils import array_to_msg, color_view, protect_startup_profile


from .perf_probe import PerfProbe
from .depth_budget import ColorBudget
from .capture_guard import CaptureGuard
from .frame_schedule import CaptureRateGate


class ColorEnhance(Node):
    def __init__(self):
        super().__init__("color_enhance")
        # Số luồng OpenCV của node này (chuẩn hóa màu + khử nhiễu ~5–7 ms/khung). Mặc định OpenCV dùng mọi nhân ở MỖI node, các node cùng giành
        # 12 nhân làm từng bước chậm đi 3–4 lần khi chạy chung (log 16/12). 0 = để OpenCV tự chọn.
        self.declare_parameter("cv_threads", 2)
        if int(self.get_parameter("cv_threads").value) > 0:
            cv2.setNumThreads(int(self.get_parameter("cv_threads").value))
        self.declare_parameter("input", "/camera/color/image_raw")
        self.declare_parameter("output", "/camera/color_enhanced/image_raw")
        self.declare_parameter("input_max_age_s", 0.0)
        self.declare_parameter("output_max_age_s", 0.0)
        self.declare_parameter("max_hz", 0.0)  # startup A/B, no cap by default
        self.guard = CaptureGuard(self.get_parameter("input_max_age_s").value,
                                  self.get_parameter("output_max_age_s").value)
        self.max_hz = float(self.get_parameter("max_hz").value)
        if not np.isfinite(self.max_hz) or self.max_hz < 0:
            raise ValueError("max_hz must be finite and nonnegative")
        self.v049 = self.declare_parameter("vision_v049", False).value
        self.v0410 = self.declare_parameter("vision_v0410", False).value
        self.v0414 = self.declare_parameter("vision_v0414", False).value
        self.v0415 = self.declare_parameter("vision_v0415", False).value
        self.v0416 = self.declare_parameter("vision_v0416", False).value
        self.v0417 = self.declare_parameter("vision_v0417", False).value
        if self.v0417 and not self.v0416:
            raise ValueError("vision_v0417 requires vision_v0416")
        if self.v0416 and not self.v0415:
            raise ValueError("vision_v0416 requires vision_v0415")
        if self.v0415 and not self.v0414:
            raise ValueError("vision_v0415 requires vision_v0414")
        self.rate_gate = CaptureRateGate(adaptive=self.v049)
        self.declare_parameter("mode", "reference")
        self.declare_parameter(
            "gamma", 1.0
        )  # > 1.0 nâng sáng vùng tối (gộp thẳng vào LUT)
        self.declare_parameter("clahe_clip", 2.0)
        self.declare_parameter("clahe_tile", 8)
        self.declare_parameter("target", 110.0)  # auto_gamma
        self.declare_parameter("gamma_max", 2.2)
        self.declare_parameter("measure_roi", [0, 0, 0, 0])
        # Chuẩn hóa bằng thẻ Trắng lì
        self.declare_parameter("ref_roi", [0, 0, 0, 0])
        self.declare_parameter("ref_target", WHITE_CARD_SRGB)  # 185.0
        self.declare_parameter("ref_roi_size", [0, 0])
        self.declare_parameter("ref_alpha", 0.2)
        self.declare_parameter("ref_k_min", 0.4)
        self.declare_parameter("ref_k_max", 8.0)
        self.declare_parameter("ref_sat_level", 250)
        self.declare_parameter("ref_dark_level", 20.0)
        self.declare_parameter("ref_wb_only", False)
        self.declare_parameter("ref_max_std", 18.0)
        self.declare_parameter("ref_max_chroma_ratio", 5.0)
        self.declare_parameter("ref_scene_guard", True)
        self.declare_parameter("ref_relock_frames", 90)
        # Bộ lọc khử nhiễu không gian bảo toàn cạnh: none | ycrcb | bilateral | median
        self.declare_parameter("denoise_mode", "none")
        self.declare_parameter(
            "denoise_chroma_ksize", 5
        )  # kích thước Gaussian Cr/Cb (hoặc median)
        self.declare_parameter(
            "denoise_luma_sigma", 15.0
        )  # độ mạnh bilateral trên kênh sáng Y (0 = chỉ lọc màu)
        self.declare_parameter("denoise_d", 5)  # đường kính cửa sổ bilateral

        self._sync_cache()
        self.auto = AutoGamma(
            self.target, 1.0, self.gamma_max, roi=self._roi("measure_roi")
        )
        self.ref = self._make_ref()
        if self.mode == "reference" and self.ref is None:
            self.get_logger().error(
                "mode reference cần ref_roi (chạy pick_roi chọn thẻ Trắng lì); tạm để nguyên ảnh"
            )
        self.n = 0
        self.size_ok = None
        self.add_post_set_parameters_callback(self._after_set)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.BEST_EFFORT)
        self.color_budget = ColorBudget(balanced=self.v049, redistribute=self.v0410)
        if self.declare_parameter("adaptive_color", False).value:
            from std_msgs.msg import UInt8
            self.create_subscription(UInt8, "/vision/depth_pressure",
                                     lambda m: self.color_budget.update(m.data, time.monotonic()), latest)
        protect_startup_profile(self, ("adaptive_color", "input_max_age_s", "output_max_age_s", "max_hz"))
        self.pub = self.create_publisher(
            Image, self.get_parameter("output").value, latest
        )
        self.perf = PerfProbe(self)
        self.perf.compact_frames = self.v0416
        self.perf.enable_ingress(self.get_parameter("input").value, self.guard)
        self.perf.metadata.update(vision_v0417=self.v0417, vision_v0416=self.v0416, vision_v0415=self.v0415, vision_v0414=self.v0414, vision_v049=self.v049, input_max_age_s=self.guard.input_limit_s,
                                  output_max_age_s=self.guard.output_limit_s,
                                  max_hz=self.max_hz, image_history_depth=1)
        self.create_subscription(
            Image, self.get_parameter("input").value, self.on_img, latest
        )

        self.preview = None
        if self.v0410:
            from sensor_msgs.msg import CompressedImage
            from .unity_preview import RawPreview, TOPIC, HZ
            self.perf.metadata.update(vision_v0410=True, raw_preview_hz=HZ, raw_preview_topic=TOPIC)
            self.preview = RawPreview(
                self.create_publisher(CompressedImage, TOPIC, 1), CompressedImage,
                lambda stamp: self.guard.accepts(stamp, self.get_clock().now().nanoseconds * 1e-9, output=True),
                self.perf.count, self.get_logger().warning)

    def _sync_cache(self):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.mode = str(g("mode"))
        self.gamma = float(g("gamma"))
        self.clahe_clip = float(g("clahe_clip"))
        self.clahe_tile = int(g("clahe_tile"))
        self.target = float(g("target"))
        self.gamma_max = float(g("gamma_max"))
        self.ref_roi_size = [int(x) for x in g("ref_roi_size")]
        self.denoise_mode = str(g("denoise_mode"))
        self.denoise_chroma_ksize = int(g("denoise_chroma_ksize"))
        self.denoise_luma_sigma = float(g("denoise_luma_sigma"))
        self.denoise_d = int(g("denoise_d"))

    def _make_ref(self):
        rroi = self._roi("ref_roi")
        if not rroi:
            return None
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        return ReferenceNormalizer(
            rroi,
            target=float(g("ref_target")),
            alpha=float(g("ref_alpha")),
            k_min=float(g("ref_k_min")),
            k_max=float(g("ref_k_max")),
            sat_level=int(g("ref_sat_level")),
            dark_level=float(g("ref_dark_level")),
            max_std=float(g("ref_max_std")),
            wb_only=bool(g("ref_wb_only")),
            max_chroma_ratio=float(g("ref_max_chroma_ratio")),
            scene_guard=bool(g("ref_scene_guard")),
            scene_relock_frames=int(g("ref_relock_frames")),
            gamma=self.gamma,
        )

    def _after_set(self, params):
        self._sync_cache()
        names = {p.name for p in params}
        if names & {
            "ref_roi",
            "ref_target",
            "ref_roi_size",
            "ref_alpha",
            "ref_k_min",
            "ref_k_max",
            "ref_sat_level",
            "ref_dark_level",
            "ref_wb_only",
            "ref_max_std",
            "ref_max_chroma_ratio",
            "ref_scene_guard",
            "ref_relock_frames",
        }:
            self.ref = self._make_ref()
            self.size_ok = None
            self.get_logger().info(
                f"reference (thẻ Trắng lì): ref_roi={self._roi('ref_roi')}, "
                f"ref_target={float(self.get_parameter('ref_target').value):.1f}, "
                f"gamma={self.gamma:.2f}, denoise={self.denoise_mode}"
            )
        elif "gamma" in names and self.ref is not None:
            # Cập nhật mượt tại chỗ không xóa trạng thái k đang ổn định
            self.ref.gamma = float(min(max(self.gamma, 0.4), 3.0))
            self.get_logger().info(f"reference: cập nhật gamma = {self.ref.gamma:.2f}")
        if names & {
            "denoise_mode",
            "denoise_chroma_ksize",
            "denoise_luma_sigma",
            "denoise_d",
        }:
            self.get_logger().info(
                f"khử nhiễu: mode={self.denoise_mode}, chroma_k={self.denoise_chroma_ksize}, "
                f"luma_sigma={self.denoise_luma_sigma:.1f}, d={self.denoise_d}"
            )
        if names & {"measure_roi", "target", "gamma_max"}:
            self.auto.roi = self._roi("measure_roi")
            self.auto.target = self.target
            self.auto.g_max = self.gamma_max

    def _roi(self, name):
        v = [int(x) for x in self.get_parameter(name).value]
        return tuple(v) if len(v) == 4 and v[2] > v[0] and v[3] > v[1] else None

    def check_size(self, w, h):
        rs = self.ref_roi_size
        ok = len(rs) != 2 or rs == [0, 0] or rs == [w, h]
        if not ok:
            self.get_logger().error(
                f"ref_roi chọn trên ảnh {rs[0]}x{rs[1]} nhưng ảnh đang là {w}x{h} (khác tầm nhìn): "
                "chạy pick_roi chọn lại thẻ Trắng lì rồi cập nhật config/color_enhance_<profile>.yaml. "
                "Tạm để nguyên ảnh."
            )
        return ok

    def on_img(self, msg):
        """Một khung hỏng (USB rớt gói, ảnh thiếu byte) chỉ mất khung đó. Trước 28/12 lỗi ở đây làm node thoát, YOLO phía sau ngừng theo mà không báo."""
        self.perf.count("input")
        try:
            self._on_img(msg)
        except Exception as e:  # noqa: BLE001
            self.perf.count("error")
            self.get_logger().error(
                f"bỏ khung ảnh lỗi ({msg.width}x{msg.height} {msg.encoding}, {len(msg.data)} byte): {type(e).__name__}: {e}",
                throttle_duration_sec=5.0,
            )

    def _on_img(self, msg):
        t0 = time.perf_counter()
        probe = scheduler_probe.start(self.v0414 and self.perf.enabled())
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.perf.admit(self.guard, msg.header):
            self.perf.count("stale_input_skip")
            return
        now = time.monotonic()
        if self.preview is not None:
            self.preview.offer(msg, stamp, now)
        rate = self.color_budget.rate(self.max_hz, now)
        self.perf.metadata["effective_color_hz"] = rate
        reason = self.rate_gate.check(stamp, now, rate)
        if reason:
            self.perf.count(reason)
            return
        has_sub = self.pub.get_subscription_count() > 0
        if not has_sub:
            self.perf.count("idle")
        if not has_sub and self.mode != "reference":
            return

        img, enc = color_view(msg)
        converted = time.perf_counter()
        if self.mode == "reference":
            if self.size_ok is None:
                self.size_ok = self.check_size(msg.width, msg.height)
            if self.ref and self.size_ok:
                self.ref.update(
                    img
                )  # luôn cập nhật k (< 0.1 ms) kể cả khi chưa có subscriber
                self.n += 1
                if self.n % 300 == 0:
                    k = self.ref.k
                    m = self.ref.last_mean
                    if enc == "rgb8":
                        k = None if k is None else k[::-1]
                        m = None if m is None else m[::-1]
                    k_s = "chưa có" if k is None else ", ".join(f"{x:.2f}" for x in k)
                    m_s = (
                        ""
                        if m is None
                        else f", thẻ gốc BGR=[{', '.join(f'{x:.0f}' for x in m)}]"
                    )
                    self.get_logger().info(
                        f"reference (thẻ Trắng lì -> {self.ref.target:.0f}, γ={self.ref.gamma:.2f}, "
                        f"lọc={self.denoise_mode}): trạng thái={self.ref.status}, hệ số BGR=[{k_s}]{m_s}"
                    )
                if not has_sub:
                    return
                out = self.ref.apply_lut(img)
            else:
                if not has_sub:
                    return
                out = img
        elif self.mode == "auto_gamma":
            out = self.auto.apply(img)
            self.n += 1
            if self.n % 300 == 0:
                self.get_logger().info(f"auto_gamma: γ = {self.auto.gamma:.2f}")
        elif self.mode == "clahe":
            bgr = img[:, :, ::-1] if enc == "rgb8" else img
            out = enhance_color(
                np.ascontiguousarray(bgr),
                "clahe",
                clahe_clip=self.clahe_clip,
                clahe_tile=self.clahe_tile,
            )
            enc = "bgr8"
        else:
            out = enhance_color(img, self.mode, self.gamma)

        normalized = time.perf_counter()
        if self.denoise_mode != "none":
            out = denoise_color(
                out,
                self.denoise_mode,
                self.denoise_chroma_ksize,
                self.denoise_luma_sigma,
                self.denoise_d,
                enc=enc,
            )
        denoised = time.perf_counter()
        if not self.guard.accepts(stamp, self.get_clock().now().nanoseconds * 1e-9, output=True):
            self.perf.count("stale_output_skip")
            return
        outgoing = array_to_msg(out, enc, msg.header, direct=self.v049)
        if not self.guard.accepts(stamp, self.get_clock().now().nanoseconds * 1e-9, output=True):
            self.perf.count("stale_output_skip")
            return
        self.pub.publish(outgoing)
        end = time.perf_counter()
        self.perf.frame(msg.header, **scheduler_probe.finish(probe, "color"), total_ms=(end-t0)*1000, convert_ms=(converted-t0)*1000,
                        normalize_ms=(normalized-converted)*1000, denoise_ms=(denoised-normalized)*1000,
                        publish_ms=(end-denoised)*1000)


def main(args=None):
    rclpy.init(args=args)
    n = ColorEnhance()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.preview is not None:
            n.preview.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
