"""The loose steering link as a play operator (drive-to-spot plan D3, docs/plans/2026-12-22-drive-to-spot.md): the
wheel angle stays within [up(q), down(q)] of the motor-side KTH angle q, two piecewise-linear branches read from
``config/real/steer_link.yaml``. The MCU model's ``--steer-link`` takes the same branches (``model_arg``)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

RANGE_RAD, RANGE_STEPS = 0.54, 540  # firmware/plant/plant.h PLANT_LINK_RANGE_RAD / _STEPS: the mechanism ends
DEFAULT_PATH = Path(__file__).resolve().parents[3] / "config" / "real" / "steer_link.yaml"


def _interp(pts: np.ndarray, q: float) -> float:
    """Linear between points, the end segments' slope beyond."""
    k = int(np.clip(np.searchsorted(pts[:, 0], q) - 1, 0, len(pts) - 2))
    (q0, w0), (q1, w1) = pts[k], pts[k + 1]
    return float(w0 + (w1 - w0) * (q - q0) / (q1 - q0))


@dataclass(frozen=True)
class SteerLink:
    up: np.ndarray  # (n, 2) rad: (q, wheel), q strictly increasing
    down: np.ndarray
    measured_q: dict  # {'up': (lo, hi), 'down': (lo, hi)} rad: each branch's measured reach (beyond: estimate)

    def __post_init__(self):
        for b in (self.up, self.down):
            if (b.ndim != 2 or b.shape[1] != 2 or not 2 <= len(b) <= 8 or not np.all(np.diff(b[:, 0]) > 0)
                    or not np.all(np.diff(b[:, 1]) > 0)):
                raise ValueError("steer link: each branch 2-8 points (q, wheel), q and wheel strictly increasing")
        # over the whole command range, the end slopes' continuations included (the MCU model's own check)
        for q in np.linspace(-RANGE_RAD, RANGE_RAD, 2 * RANGE_STEPS + 1):
            if self.branch(0, q) > self.branch(1, q) + 1e-12:
                raise ValueError(f"steer link: up above down at q {q:.4f} rad")

    def branch(self, b: int, q: float) -> float:
        return _interp(self.up if b == 0 else self.down, float(q))

    def step(self, wheel: float, q: float) -> float:
        """The wheel after the motor moved to q from where it held ``wheel``."""
        return min(max(float(wheel), self.branch(0, q)), self.branch(1, q))

    def model_arg(self) -> str:
        """``--steer-link`` for the MCU model: "q:w,.../q:w,..." in rad."""
        return "/".join(",".join(f"{q:.6f}:{w:.6f}" for q, w in b) for b in (self.up, self.down))


def load(path: Path | str = DEFAULT_PATH) -> SteerLink:
    doc = yaml.safe_load(Path(path).read_text())
    if doc.get("unit") != "deg":
        raise ValueError("steer link: unit must be deg")
    rad = lambda pts: np.radians(np.asarray(pts, float))  # noqa: E731
    reach = {b: (math.radians(doc["measured_q_deg"][b][0]), math.radians(doc["measured_q_deg"][b][1]))
             for b in ("up", "down")}
    return SteerLink(rad(doc["up"]), rad(doc["down"]), reach)


def measured(link: SteerLink, q: float) -> bool:
    """Both branches measured at q (else at least one is the end slope's estimate)."""
    return all(lo <= q <= hi for lo, hi in link.measured_q.values())


def inverse(pts: np.ndarray, wheel: float) -> float:
    """The motor angle on a branch (wheel strictly increasing in q) giving ``wheel``; the end segments' slope beyond."""
    k = int(np.clip(np.searchsorted(pts[:, 1], wheel) - 1, 0, len(pts) - 2))
    (q0, w0), (q1, w1) = pts[k], pts[k + 1]
    return float(q0 + (q1 - q0) * (wheel - w0) / (w1 - w0))
