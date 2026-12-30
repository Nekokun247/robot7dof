"""Read validated segmentation results on the inference worker only."""
import math
import numpy as np


def mask_window(box):
    """Interior box in the 720p camera frame -> conservative engine slice.

    For 8.4.257 process_mask(upsample=True) crops *after* bilinear upsampling.
    The validated 736x1280 input adds eight rows on each side, no scaling.
    Only an unclipped box is invertible. Include a two-pixel zero border.
    """
    x0, y0, x1, y1 = map(float, box)
    if not (2 < x0 < x1 < 1278 and 2 < y0 < y1 < 718):
        return None
    a, b = math.floor(x0)-2, math.floor(y0)+8-2
    c, d = math.ceil(x1)+2, math.ceil(y1)+8+2
    if (c-a)*(d-b) >= 736*1280//2:
        return None
    return a, b, c, d


class EngineOutput:
    """Batch box metadata transfer. Keep the public mask API as reference."""
    def __init__(self, version, count):
        self.count = count
        self.roi = version == "8.4.257"
        self.verified = False

    def _polygon(self, masks, boxes):
        if (not self.roi or len(boxes) != 1 or hasattr(masks, "local")
                or tuple(masks.orig_shape) != (720, 1280)
                or tuple(masks.shape) != (1, 736, 1280)):
            return None
        window = mask_window(boxes.xyxy[0])
        if window is None:
            return None
        from ultralytics.utils import ops
        x0, y0, x1, y1 = window
        patch = masks.data[0, y0:y1, x0:x1].contiguous().cpu().numpy()
        if (patch.dtype != np.uint8 or patch[0].any() or patch[-1].any()
                or patch[:, 0].any() or patch[:, -1].any()):
            return None
        segment = ops.masks2segments([patch])[0]
        if len(segment) < 3:
            return None
        segment += np.float32([x0, y0])
        return ops.scale_coords(masks.shape[1:], segment, masks.orig_shape, normalize=False)

    def read(self, result):
        # One device-to-host copy for the small boxes tensor. Public fields
        # preserve class/confidence semantics even for tracked boxes.
        boxes = result.boxes.cpu().numpy()
        poly = self._polygon(result.masks, boxes)
        if poly is not None and not self.verified:
            reference = result.masks.xy
            if len(reference) != 1 or not np.array_equal(poly, reference[0]):
                self.roi = False
                self.count("mask_roi_mismatch")
                poly = None
            else:
                self.verified = True
                self.count("mask_roi_verified")
        if poly is None:
            self.count("mask_full")
            polys = result.masks.xy
        else:
            self.count("mask_roi")
            polys = [poly]
        if len(boxes) != len(polys):
            raise ValueError("box/mask count mismatch")
        return boxes.cls.astype(int), boxes.conf, polys
