"""Live-image admission checks (ROS time, never receipt-time relabeling)."""
import math

from .ingress_health import capture_reason


class CaptureGuard:
    """Zero disables a gate for offline replay/calibration workflows.

    Keep the original capture stamp through each expensive stage. An
    expired frame is discarded, not replaced by an empty result.
    """

    def __init__(self, input_limit_s=0.0, output_limit_s=0.0):
        limits = (float(input_limit_s), float(output_limit_s))
        if not all(math.isfinite(v) and v >= 0 for v in limits):
            raise ValueError("capture age limits must be finite and nonnegative")
        if limits[0] and limits[1] and limits[0] > limits[1]:
            raise ValueError("input age limit must not exceed output age limit")
        self.input_limit_s, self.output_limit_s = limits

    def reason(self, stamp, now_ros, *, output=False, reserve_s=0.0):
        limit = self.output_limit_s if output else self.input_limit_s
        return capture_reason(stamp, now_ros, limit, reserve_s)

    def accepts(self, stamp, now_ros, *, output=False, reserve_s=0.0):
        return self.reason(stamp, now_ros, output=output, reserve_s=reserve_s) in ("accepted", "disabled")
