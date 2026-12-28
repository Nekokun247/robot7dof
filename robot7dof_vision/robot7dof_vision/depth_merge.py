"""Registration reduction independent of OpenCV/ROS."""
import numpy as np


def merge_registered_bands(parts, size, scratch=None):
    """Nearest nonzero depth across independent registration bands.

    Preserve v0.4.2 uint16 wrap/sentinel semantics, including 65535 -> 0
    at output; no change to projection, calibration, or within-band scatter.
    Allocate only an owned output plus an optional reusable workspace.
    """
    if not parts or size < 0 or any(p.dtype != np.uint16 or p.ndim != 1 or p.size < size for p in parts):
        raise ValueError("invalid registration bands")
    out = parts[0][:size].copy()
    if len(parts) > 1:
        if scratch is None:
            scratch = np.empty_like(out)
        if scratch.dtype != np.uint16 or scratch.shape != out.shape:
            raise ValueError("invalid registration scratch")
        np.subtract(out, np.uint16(1), out=out)
        for p in parts[1:]:
            np.subtract(p[:size], np.uint16(1), out=scratch)
            np.minimum(out, scratch, out=out)
        np.add(out, np.uint16(1), out=out)
    out[out == 65535] = 0
    return out
