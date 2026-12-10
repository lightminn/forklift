"""Line faces of a laser scan in beam order (the insert-depth check's leave-one-face-out, docs/plans/
2026-12-10-insert-depth-lidar-check.md 3 stage B; written for the spin guard of 3b, held on its record branch)."""

from __future__ import annotations

import math

import numpy as np


def surfaces(points: np.ndarray, *, gap_m: float = 0.2, split_m: float = 0.06, min_points: int = 6,
             min_length_m: float = 0.15, merge_rad: float = 0.087, merge_m: float = 0.05,
             smooth_beams: int = 5, pieces: bool = False) -> np.ndarray:
    """Surface label per laser-frame point in beam order (-1: on no line). Runs split at gaps over ``gap_m``, each
    split at its farthest point from the chord while that is over ``split_m``; pieces of ``min_points`` and
    ``min_length_m`` are lines, and lines on one infinite line (normals within ``merge_rad``, offsets within
    ``merge_m``) are one surface -- a door is one wherever it sits in bearing, and an occluded face's two pieces are
    one (Codex plan review 6 P1, impl review 1 P1); a room's front and back walls are two."""
    n = len(points)
    labels = np.full(n, -1, dtype=int)
    if n == 0:
        return labels
    # Plan 3b (2026-12-10): under the bench-measured A2 noise (2-3 cm at 4-5 m) a 3 cm split broke walls into pieces too
    # short to be lines and every leave-out ran out of surface points. The segmentation reads each beam's range as the
    # median of ``smooth_beams`` neighbours (bearing kept) and splits over 6 cm; the labels index the raw points.
    if smooth_beams > 1 and n >= smooth_beams:
        r = np.hypot(points[:, 0], points[:, 1])
        a = np.arctan2(points[:, 1], points[:, 0])
        h = smooth_beams // 2
        rs = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(r, h, mode="edge"), smooth_beams), axis=1)
        points = np.column_stack((rs * np.cos(a), rs * np.sin(a)))
    jumps = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > gap_m) + 1
    stack = [(a_, b_) for a_, b_ in zip(np.r_[0, jumps], np.r_[jumps, n])]
    lines = []
    while stack:
        i, j = stack.pop()
        if j - i < min_points:
            continue
        p0, p1 = points[i], points[j - 1]
        chord = p1 - p0
        length = float(np.hypot(*chord))
        seg = points[i:j]
        if length < 1e-9:
            continue
        d = np.abs((seg[:, 0] - p0[0]) * chord[1] - (seg[:, 1] - p0[1]) * chord[0]) / length
        k = int(np.argmax(d))
        if d[k] > split_m and 0 < k < j - i - 1:
            stack += [(i, i + k + 1), (i + k, j)]
            continue
        if length < min_length_m:
            continue
        c = seg.mean(0)
        _, vec = np.linalg.eigh((seg - c).T @ (seg - c))
        nrm = vec[:, 0]
        theta = math.atan2(nrm[1], nrm[0]) % math.pi  # the normal's line, sign folded
        nrm = np.array([math.cos(theta), math.sin(theta)])
        lines.append((i, j, theta, float(nrm @ c)))
    if pieces:  # each line piece before merging (the insert-depth check's length rule is per piece)
        for idx, (i, j, _, _) in enumerate(lines):
            labels[i:j] = idx
        return labels
    parent = list(range(len(lines)))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a_ in range(len(lines)):
        for b_ in range(a_ + 1, len(lines)):
            dt = abs(lines[a_][2] - lines[b_][2])
            dt = min(dt, math.pi - dt)
            off = lines[b_][3] if abs(lines[a_][2] - lines[b_][2]) <= math.pi / 2 else -lines[b_][3]
            if dt < merge_rad and abs(lines[a_][3] - off) < merge_m:
                parent[find(a_)] = find(b_)
    for idx, (i, j, _, _) in enumerate(lines):
        labels[i:j] = find(idx)
    return labels
