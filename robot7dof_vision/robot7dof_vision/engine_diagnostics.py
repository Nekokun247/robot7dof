"""Offline-only TensorRT parity diagnostics. Never an activation criterion."""
from collections import Counter
import math

import numpy as np

from .engine_parity import mask_pair, compare_frame


def _matching(edges):
    """Maximum cardinality bipartite match; edges ordered by preference."""
    assigned = {}

    def visit(i, seen):
        for j in edges[i]:
            if j in seen:
                continue
            seen.add(j)
            if j not in assigned or visit(assigned[j], seen):
                assigned[j] = i
                return True
        return False

    for i in range(len(edges)):
        visit(i, set())
    return sorted((i, j) for j, i in assigned.items())


def _summary(inst):
    y, x = np.nonzero(inst["mask"])
    return {
        "class_id": int(inst["cls"]), "confidence": float(inst["conf"]),
        "center_px": [float(x.mean()), float(y.mean())] if len(x) else None,
        "bbox_xyxy": [int(x.min()), int(y.min()), int(x.max()), int(y.max())] if len(x) else None,
        "mask_area_px": int(len(x)),
    }


def _metric(a, b, i, j):
    iou, center, conf = mask_pair(a, b)
    return dict(pt_index=i, trt_index=j, same_class=int(a["cls"]) == int(b["cls"]),
                mask_iou=iou, center_delta_px=center if math.isfinite(center) else None,
                confidence_delta=conf if math.isfinite(conf) else None)


def _violations(m):
    issues = []
    if not m["same_class"]:
        issues.append("class_mismatch")
    if m["mask_iou"] < .90:
        issues.append("mask_iou")
    if m["center_delta_px"] is None or m["center_delta_px"] > 2.0:
        issues.append("center_delta")
    if m["confidence_delta"] is None or m["confidence_delta"] > .10:
        issues.append("confidence_delta")
    return issues


def diagnose_frame(reference, candidate):
    """Localize failed strict matching without relaxing or replacing it.

    Indexes refer to the respective per-backend detection lists. Best
    counterparts are hints, not one-to-one assignments or ground truth.
    """
    table = [[_metric(a, b, i, j) for j, b in enumerate(candidate)]
             for i, a in enumerate(reference)]
    edges = [[m["trt_index"] for m in sorted(row, key=lambda m: -m["mask_iou"])
              if not _violations(m)] for row in table]
    matching = _matching(edges)
    left, right = {i for i, _ in matching}, {j for _, j in matching}
    unmatched_pt = [i for i in range(len(reference)) if i not in left]
    unmatched_trt = [j for j in range(len(candidate)) if j not in right]
    reasons = []
    if len(reference) != len(candidate):
        reasons.append("count_mismatch")
    if Counter(a["cls"] for a in reference) != Counter(b["cls"] for b in candidate):
        reasons.append("class_histogram_mismatch")
    if unmatched_pt:
        reasons.append("unmatched_pt")
    if unmatched_trt:
        reasons.append("unmatched_trt")

    def hint(index, options):
        # Prefer overlap, then same class and smaller center discrepancy.
        best = max(options, key=lambda m: (m["mask_iou"], m["same_class"],
                   -(m["center_delta_px"] if m["center_delta_px"] is not None else float("inf"))),
                   default=None)
        return dict(index=index, best_counterpart=best,
                    violations=_violations(best) if best is not None else ["no_counterpart"])

    pt_hints = [hint(i, table[i]) for i in unmatched_pt]
    trt_hints = [hint(j, [row[j] for row in table]) for j in unmatched_trt]
    return dict(pt_count=len(reference), trt_count=len(candidate),
                pt_class_counts=dict(Counter(int(a["cls"]) for a in reference)),
                trt_class_counts=dict(Counter(int(a["cls"]) for a in candidate)),
                pt_detections=[_summary(a) for a in reference],
                trt_detections=[_summary(b) for b in candidate],
                strict_pairs=[table[i][j] for i, j in matching],
                unmatched_pt=unmatched_pt, unmatched_trt=unmatched_trt,
                pt_best_counterparts=pt_hints, trt_best_counterparts=trt_hints,
                reasons=reasons)


def threshold_probe(reference, candidate, low_pt, low_trt, deploy_conf, probe_conf):
    """Identify plausible threshold crossings via one-to-one geometric match.

    Compare normal-threshold unmatched detections to opposite-backend
    predictions below deployment confidence. These are diagnostic candidates
    only; threshold-dependent postprocessing can also change detections.
    """
    diag = diagnose_frame(reference, candidate)
    def crossings(high, low, unmatched, direction):
        indices = [i for i in unmatched if high[i]["conf"] >= deploy_conf]
        lows = [j for j, b in enumerate(low) if probe_conf <= b["conf"] < deploy_conf]
        metrics = {}
        edges = []
        for i in indices:
            row = []
            for k, j in enumerate(lows):
                m = _metric(high[i], low[j], i, j)
                if not _violations(m):
                    metrics[i, j] = m
                    row.append(k)
            edges.append(sorted(row, key=lambda k: -metrics[i, lows[k]]["mask_iou"]))
        out = []
        for i0, j0 in _matching(edges):
            i, j = indices[i0], lows[j0]
            m = metrics[i, j]
            out.append(dict(direction=direction, high_index=i, low_index=j,
                            high_confidence=float(high[i]["conf"]),
                            low_confidence=float(low[j]["conf"]), class_id=int(high[i]["cls"]),
                            mask_iou=m["mask_iou"], center_delta_px=m["center_delta_px"],
                            confidence_delta=m["confidence_delta"]))
        return out

    normal_ok, _ = compare_frame(reference, candidate)
    low_ok, _ = compare_frame(low_pt, low_trt)
    return dict(deployment_recheck_passed=normal_ok, probe_conf=float(probe_conf),
                probe_passed=low_ok, probe_pt_count=len(low_pt), probe_trt_count=len(low_trt),
                probe_pt_detections=[_summary(x) for x in low_pt],
                probe_trt_detections=[_summary(x) for x in low_trt],
                threshold_crossing_candidates=(
                    crossings(reference, low_trt, diag["unmatched_pt"], "pt_above_trt_below") +
                    crossings(candidate, low_pt, diag["unmatched_trt"], "trt_above_pt_below")))
