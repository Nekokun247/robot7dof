"""Batch independent top-face search peaks without changing the search grid."""
import math
import numpy as np

_POLISH_STEP = np.array([0.7, 0.7, math.radians(1.5), 0.7])
_POLISH_OFFSETS = np.vstack([
    np.zeros(4), np.eye(4), -np.eye(4),
    [[a, b, c, 0] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)],
])


def polish_peaks(seeds, score):
    """Run the original 30-iteration coordinate search for each seed.

    Score all currently active peaks in one call. Every peak keeps independent
    convergence, candidate ordering, step sizes and score tie-breaking.
    """
    q = np.asarray(seeds, dtype=float).copy().reshape(-1, 4)
    step = np.tile(_POLISH_STEP, (len(q), 1))
    active = np.arange(len(q))
    result = [None] * len(q)
    n = len(_POLISH_OFFSETS)
    for _ in range(30):
        if not len(active):
            break
        candidates = q[active, None, :] + _POLISH_OFFSETS[None] * step[active, None, :]
        np.clip(candidates[..., 3], -1.5, 1.5, out=candidates[..., 3])
        scores, edges, mask = score(candidates.reshape(-1, 4))
        best = np.argmax(scores.reshape(-1, n), axis=1)
        flat = np.arange(len(active)) * n + best
        q[active] = candidates[np.arange(len(active)), best]
        for j, i in enumerate(active):
            result[i] = (float(scores[flat[j]]), q[i].copy(), edges[flat[j]].copy(), float(mask[flat[j]]))
        stationary = active[best == 0]
        step[stationary] *= 0.5
        active = active[step[active, 0] >= 0.08]
    return result


def rotate_points(rotations, points):
    """Apply each 2x2 rotation to row-vector points; batched small matmul."""
    return np.matmul(points, np.swapaxes(rotations, -1, -2))
