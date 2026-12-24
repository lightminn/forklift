"""The loose steering link as a play operator (drive-to-spot plan D3, docs/plans/2026-12-22-drive-to-spot.md): the
wheel angle stays within [up(q), down(q)] of the motor-side KTH angle q, two piecewise-linear branches read from
``config/real/steer_link.yaml``. The MCU model's ``--steer-link`` takes the same branches (``model_arg``)."""

from __future__ import annotations

import math
from bisect import bisect_left
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import numpy as np
import yaml

RANGE_RAD = 0.54  # firmware/plant/plant.h PLANT_LINK_RANGE_RAD: the mechanism ends
# the table's uncertainty the planner and the permit allow for (drive-to-spot PR-A, Codex A r2 P1: a truth link 15 %
# weaker and 1 deg off at full lock fell outside a plan drawn on the table itself)
GAIN_UNCERTAINTY, OFFSET_UNCERTAINTY_RAD = 0.15, math.radians(1.0)
DEFAULT_PATH = Path(__file__).resolve().parents[3] / "config" / "real" / "steer_link.yaml"


def _interp(qs: tuple, ws: tuple, q: float) -> float:
    """Linear between points, the end segments' slope beyond. (Asked some hundred times a control cycle: plain floats.)"""
    k = min(max(bisect_left(qs, q) - 1, 0), len(qs) - 2)
    q0, w0 = qs[k], ws[k]
    return w0 + (ws[k + 1] - w0) * (q - q0) / (qs[k + 1] - q0)


@dataclass(frozen=True)
class SteerLink:
    up: np.ndarray  # (n, 2) rad: (q, wheel), q strictly increasing
    down: np.ndarray
    measured_q: dict  # {'up': (lo, hi), 'down': (lo, hi)} rad: each branch's measured reach (beyond: estimate)
    label: str = ""  # which table this is, for the page

    def __post_init__(self):
        for b in (self.up, self.down):
            if (b.ndim != 2 or b.shape[1] != 2 or not 2 <= len(b) <= 8 or not np.all(np.isfinite(b))
                    or not np.all(np.diff(b[:, 0]) > 0)
                    or not np.all(np.diff(b[:, 1]) > 0)):
                raise ValueError("steer link: each branch 2-8 finite points (q, wheel), q and wheel strictly increasing")
        # over the mechanism, the end slopes' continuations included: the difference of two piecewise-linear branches
        # is piecewise linear, so its knots (both branches') and the range's ends decide it exactly (Codex A r2 P2-3)
        for q in check_points(self.up, self.down):
            if self.branch(0, q) > self.branch(1, q) + 1e-12:
                raise ValueError(f"steer link: up above down at q {q:.4f} rad")

    @cached_property
    def _pts(self) -> tuple:
        return tuple(tuple(tuple(float(v) for v in b[:, i]) for i in (0, 1)) for b in (self.up, self.down))

    def branch(self, b: int, q: float) -> float:
        return _interp(*self._pts[0 if b == 0 else 1], float(q))

    def step(self, wheel: float, q: float) -> float:
        """The wheel after the motor moved to q from where it held ``wheel``."""
        return min(max(float(wheel), self.branch(0, q)), self.branch(1, q))

    def spec(self) -> dict:
        """The table itself, for a record's header (``from_spec`` reads it back)."""
        return {"label": self.label, "up_rad": self.up.tolist(), "down_rad": self.down.tolist(),
                "measured_q_rad": {k: list(v) for k, v in self.measured_q.items()}}

    def model_arg(self) -> str:
        """``--steer-link`` for the MCU model: "q:w,.../q:w,..." in rad."""
        return "/".join(",".join(f"{q:.6f}:{w:.6f}" for q, w in b) for b in (self.up, self.down))


def check_points(up: np.ndarray, down: np.ndarray) -> np.ndarray:
    """Both branches' knots within the mechanism and its two ends."""
    q = np.concatenate([up[:, 0], down[:, 0], [-RANGE_RAD, RANGE_RAD]])
    return np.unique(q[(q >= -RANGE_RAD) & (q <= RANGE_RAD)])


def reach_curvature(link: SteerLink, q_max: float, wheelbase_m: float) -> float:
    """The curvature the truck surely reaches at a motor command of +-``q_max``: the weaker side's wheel on the branch
    that reaches it last, shrunk by the table's uncertainty (GAIN_UNCERTAINTY, OFFSET_UNCERTAINTY_RAD)."""
    left = link.branch(0, q_max)
    right = -link.branch(1, -q_max)
    wheel = min(left, right) * (1.0 - GAIN_UNCERTAINTY) - OFFSET_UNCERTAINTY_RAD
    return max(0.0, math.tan(wheel) / wheelbase_m)


def full_curvature(link: SteerLink, q_max: float, wheelbase_m: float) -> float:
    """The curvature the table gives at a motor command of +-``q_max``, on the weaker side: what the steering can be
    asked for when the truck drifts off its path (``reach_curvature`` is what a path may count on)."""
    return max(0.0, math.tan(min(link.branch(0, q_max), -link.branch(1, -q_max))) / wheelbase_m)


def middle(link: SteerLink, q: float) -> float:
    """The middle of the band at q: the wheel when the side it rests on is not known."""
    return 0.5 * (link.branch(0, q) + link.branch(1, q))


def wheel_curvature_band(link: SteerLink, q: float, wheelbase_m: float) -> tuple[float, float]:
    """The curvatures the wheels may hold at the motor angle q: both branches, widened by the table's uncertainty
    (GAIN_UNCERTAINTY, OFFSET_UNCERTAINTY_RAD) -- what the strict permit's arcs must cover (plan D6, Codex BC r1 P1-4)."""
    ks = [math.tan(link.branch(b, q) * g + o) / wheelbase_m for b in (0, 1)
          for g in (1.0 - GAIN_UNCERTAINTY, 1.0 + GAIN_UNCERTAINTY) for o in (-OFFSET_UNCERTAINTY_RAD, OFFSET_UNCERTAINTY_RAD)]
    return min(ks), max(ks)


def load(path: Path | str = DEFAULT_PATH, use: str | None = None) -> SteerLink:
    """The table the file's ``use`` names; ``use`` given: that one whatever the file says (a test's loose truck)."""
    return from_doc(yaml.safe_load(Path(path).read_text()), use)


def from_doc(doc: dict, use: str | None = None) -> SteerLink:
    """``load`` on a file already read."""
    if doc.get("unit") != "deg":
        raise ValueError("steer link: unit must be deg")
    use = doc.get("use", "loose") if use is None else use
    if use == "rigid":
        return rigid()
    if use != "loose":
        raise ValueError(f"steer link: use must be loose or rigid, not {use!r}")
    rad = lambda pts: np.radians(np.asarray(pts, float))  # noqa: E731
    reach = {b: (math.radians(doc["measured_q_deg"][b][0]), math.radians(doc["measured_q_deg"][b][1]))
             for b in ("up", "down")}
    return SteerLink(rad(doc["up"]), rad(doc["down"]), reach, str(doc.get("label", "")))


def from_spec(spec: dict) -> SteerLink:
    return SteerLink(np.asarray(spec["up_rad"], float), np.asarray(spec["down_rad"], float),
                     {k: tuple(v) for k, v in spec["measured_q_rad"].items()}, str(spec.get("label", "")))


class LinkOdometry:
    """The wheel's angle for an odometry (``odom_history.odometry_step``'s ``play``): the table's play operator run on
    every measured motor angle, as the bridge's permit runs it (``bridge_scan._through_link``) -- unknown history starts
    at the middle of the band, and a break in the odometry leaves the wheel where it was within the band."""

    def __init__(self, link: SteerLink, steering) -> None:
        self.link, self.steering, self.wheel = link, steering, None
        self._before: float | None = None  # the wheel before the last reading (``undo``)

    def valid(self, q: float) -> bool:
        return math.isfinite(q) and self.steering.curvature(q) is not None

    def measured(self, q: float) -> None:
        self._before = self.wheel
        self.wheel = middle(self.link, q) if self.wheel is None else self.link.step(self.wheel, q)

    def lost(self) -> None:
        self._before = self.wheel

    def undo(self) -> None:
        """The last reading was of an old STATE: as if it had not come."""
        self.wheel = self._before

    def odometry_angle(self, q: float) -> float:
        """The steering-map angle of the wheel's curvature; an unreadable steering stays as it is."""
        if not self.valid(q) or self.wheel is None:
            return q
        a = self.steering.angle(math.tan(self.wheel) / float(self.steering.wheelbase_m))
        return math.nan if a is None else float(a)


# the turn by the table and by the wheels (TurnMix): over the last 0.2 m they are apart by less than this curvature on every
# record against the gyro but where a wheel slipped (2026-12-21 mainc: 30 deg in one roll by the wheels alone)
TURN_WIN_M, TURN_APART_INV_M = 0.2, 0.4


class TurnMix:
    """Hand driving: the heading turned by the mean of what the table and the rear wheels' difference say
    (docs/validation/2026-12-24-hand-drive-heading.md) -- the console's pose and the map build of a survey driven by hand."""

    def __init__(self) -> None:
        self.win = (0.0, 0.0)  # m rolled, the wheels' turn less the table's: fading over TURN_WIN_M

    def clear(self) -> None:
        self.win = (0.0, 0.0)

    def more(self, rolled_m: float, apart: float) -> float:
        """What to add to a heading just turned by the table, the wheels having turned it ``apart`` farther: half of it,
        unless the two have gone apart over the last ``TURN_WIN_M`` as only a slipping or miscounting wheel does."""
        fade = math.exp(-rolled_m / TURN_WIN_M)
        rolled, gone = self.win = (self.win[0] * fade + rolled_m, self.win[1] * fade + apart)
        return apart / 2.0 if abs(gone) <= TURN_APART_INV_M * max(rolled, TURN_WIN_M / 4.0) else 0.0


# the tightest turn the wheels are split for: at the mechanism ends (+-36 deg) the open-loop drives of 2026-12-22 (the
# wheels not held to each other) rolled 0.51-0.59 1/m forward by their counts, both sides, and 0.58-0.64 in reverse;
# the table's end slope, past its measured reach, says 0.48 left and 0.80 right
SPLIT_MAX_INV_M = 0.55


class WheelSplit:
    """The curvature the two rear wheels' speeds are split for: the front wheels' behind the loose link at the
    *measured* motor angle (the table's play operator), held to SPLIT_MAX_INV_M. The commanded angle's own curvature asks
    1.5 1/m at full lock, where the truck rolls about 0.55: the inner wheel brakes and the outer one drives against it
    (4.3-4.9 A, three current stops on 2026-12-22)."""

    def __init__(self, link: SteerLink, wheelbase_m: float, max_inv_m: float = SPLIT_MAX_INV_M) -> None:
        self.link, self.base, self.max = link, float(wheelbase_m), float(max_inv_m)
        self.wheel: float | None = None

    def curvature(self, q: float | None) -> float | None:
        """After the motor was read at ``q``; None (the reading missing) leaves the split to the command's."""
        if q is None or not math.isfinite(q):
            return None
        self.wheel = middle(self.link, q) if self.wheel is None else self.link.step(self.wheel, q)
        return max(-self.max, min(self.max, math.tan(self.wheel) / self.base))


def rigid() -> SteerLink:
    """A repaired link: the wheel at the motor angle, no play, over the mechanism."""
    ends = np.array([[-RANGE_RAD, -RANGE_RAD], [RANGE_RAD, RANGE_RAD]])
    return SteerLink(ends, ends.copy(), {b: (-RANGE_RAD, RANGE_RAD) for b in ("up", "down")}, "유격 없음")


def measured(link: SteerLink, q: float) -> bool:
    """Both branches measured at q (else at least one is the end slope's estimate)."""
    return all(lo <= q <= hi for lo, hi in link.measured_q.values())


def inverse(pts: np.ndarray, wheel: float) -> float:
    """The motor angle on a branch (wheel strictly increasing in q) giving ``wheel``; the end segments' slope beyond."""
    k = int(np.clip(np.searchsorted(pts[:, 1], wheel) - 1, 0, len(pts) - 2))
    (q0, w0), (q1, w1) = pts[k], pts[k + 1]
    return float(q0 + (q1 - q0) * (wheel - w0) / (w1 - w0))


class ClientSteer:
    """The goto client's steering through the loose link (drive-to-spot plan D3): its own wheel estimate (the table's
    play operator run on the measured motor angle -- the truth's wheel is never known), the motor angle for a wanted
    curvature (the up branch to turn up, the down branch to turn down, the motor held when the estimate is already
    there), clipped to +-``q_max_rad``."""

    HOLD_RAD = math.radians(0.3)

    def __init__(self, link: SteerLink, *, wheelbase_m: float, q_max_rad: float) -> None:
        self.link, self.base, self.q_max = link, float(wheelbase_m), float(q_max_rad)
        self.q: float | None = None
        self.wheel: float | None = None

    def observe(self, q: float) -> None:
        q = float(q)
        # the side it rests on is unknown at the start: the middle of the band (the smallest worst error; the first
        # turn past the band's width puts it on a branch) (Codex BC r1 P2-14)
        self.wheel = middle(self.link, q) if self.wheel is None else self.link.step(self.wheel, q)
        self.q = q

    def curvature(self) -> float | None:
        return None if self.wheel is None else math.tan(self.wheel) / self.base

    def motor_for(self, k: float) -> float:
        w = math.atan(float(k) * self.base)
        if self.q is not None and self.wheel is not None:
            inside = self.link.branch(0, self.q) - 1e-9 <= w <= self.link.branch(1, self.q) + 1e-9
            if inside and abs(w - self.wheel) < self.HOLD_RAD:
                return self.q
            up = w > self.wheel
        else:
            up = w > 0.0
        q = inverse(self.link.up if up else self.link.down, w)
        return max(-self.q_max, min(self.q_max, q))

    def estimate_only(self, q: float) -> bool:
        """q outside a branch's measured reach: the wheel there is the end slope's estimate (shown as a warning)."""
        return not measured(self.link, q)
