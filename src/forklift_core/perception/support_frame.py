"""A raised job's near detection in support coordinates (docs/plans/2026-12-04-lift-height-a2b-perception.md 2.6).

``pocket_detector`` builds every point, ray and the camera origin from its input's ``base_from_optical`` and then
measures all heights from z = 0 of that frame: the floor filter, the opening band at the prior's absolute heights,
the column grid, the ray classification and the lower-band clipping check. A pallet on a support of height s is
therefore read by lowering the camera by s in the input (the support becomes z = 0) and raising the result's pocket
centres by s. The detector's signature does not change, and a floor job (s = 0) gets its own objects back.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np


def _height(s) -> float:
    s = float(s)
    if not math.isfinite(s) or s < 0:
        raise ValueError("the support height must be finite and nonnegative")
    return s


def lowered(scene_input, s):
    """``scene_input`` with the camera s lower in its base frame: the detector then reads heights above the support.
    Only the translation's z changes; depth, intrinsics, rotation and stamps are the same objects. s = 0 returns the
    input itself."""
    s = _height(s)
    if s == 0.0:
        return scene_input
    t = scene_input.base_from_optical
    moved = np.asarray(t.translation_m, dtype=float) - np.array((0.0, 0.0, s))
    return dataclasses.replace(scene_input, base_from_optical=dataclasses.replace(t, translation_m=tuple(moved)))


def raised(detection, s):
    """A ``DetectionResult`` read from a lowered input, back in the base frame: both pocket centres s higher. An
    observation without pockets and s = 0 come back as they are."""
    s = _height(s)
    obs = detection.observation
    if s == 0.0 or obs.left is None or obs.right is None:
        return detection

    def up(pocket):
        x, y, z = pocket.center_m
        return dataclasses.replace(pocket, center_m=(x, y, z + s))

    return dataclasses.replace(detection, observation=dataclasses.replace(obs, left=up(obs.left), right=up(obs.right)))


__all__ = ["lowered", "raised"]
