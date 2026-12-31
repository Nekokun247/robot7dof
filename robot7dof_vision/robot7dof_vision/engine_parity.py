"""Conservative frame-wise class/mask matching, independent of GPU/ROS."""
import math
import numpy as np


def mask_pair(a, b):
    """Return IoU, centroid difference (pixels) and score difference."""
    aa, bb = np.asarray(a["mask"], bool), np.asarray(b["mask"], bool)
    if aa.shape != bb.shape or aa.ndim != 2:
        raise ValueError("mask shape mismatch")
    na, nb = np.count_nonzero(aa), np.count_nonzero(bb)
    if not na or not nb:
        return 0.0, float("inf"), float("inf")
    i = np.count_nonzero(aa & bb)
    ay, ax = np.nonzero(aa)
    by, bx = np.nonzero(bb)
    delta = math.hypot(float(ax.mean()-bx.mean()), float(ay.mean()-by.mean()))
    return float(i / (na + nb - i)), delta, abs(float(a["conf"]) - float(b["conf"]))


def compare_frame(reference, candidate, min_iou=.90, max_center_px=2.0, max_conf_delta=.10):
    """One-to-one matching. Reject missing/extra, wrong class, weak geometry."""
    if len(reference) != len(candidate):
        return False, []
    edges = []
    for a in reference:
        row = []
        for j, b in enumerate(candidate):
            if a["cls"] != b["cls"]:
                continue
            iou, center, conf = mask_pair(a, b)
            if iou >= min_iou and center <= max_center_px and conf <= max_conf_delta:
                row.append((j, iou, center, conf))
        edges.append(sorted(row, key=lambda x: -x[1]))
    assigned = {}

    def match(i, seen):
        for edge in edges[i]:
            j = edge[0]
            if j in seen:
                continue
            seen.add(j)
            if j not in assigned or match(assigned[j][0], seen):
                assigned[j] = (i, edge)
                return True
        return False

    for i in range(len(edges)):
        if not match(i, set()):
            return False, []
    return True, [dict(iou=e[1], center_px=e[2], conf_delta=e[3]) for _, e in assigned.values()]
