"""The measured steering play (``config/real/steer_link.yaml``) in the place of ``RealKinematics.play``: the full run
steers through the table the goto, the survey and the bridge use (docs/plans/2026-12-22-operating-link-play.md 1).

It answers what ``RealPlayModel`` answers, with the table everywhere: no segment gate, no standing presteer to find
the contact side. The wheel estimate starts at the middle of the band and is used from the first reading on, so
``contact_known`` (the callers' "use the estimate") is always true; whether the side is really known is ``side_known``."""

from __future__ import annotations

import math

from forklift_core.plant.steer_link import (
    ClientSteer, LinkOdometry, SteerLink, inverse, middle, wheel_curvature_band,
)

Q_MAX_RAD = math.radians(30.0)  # new motor targets at most (lead 2026-12-22): the mechanism ends at +-30.3 deg
SIDE_KNOWN_RAD = 1e-6  # every wheel the history allows is this close together


class LinkPlay:
    everywhere = active = contact_known = True

    def __init__(self, link: SteerLink, steering, *, q_max_rad: float = Q_MAX_RAD) -> None:
        self.link, self.steering, self.q_max = link, steering, float(q_max_rad)
        self._odo = LinkOdometry(link, steering)  # the one wheel estimate (it keeps it in an attribute named ``wheel``)
        self._reach: tuple[float, float] | None = None  # the wheels the history allows; None: a gap, any in the band
        self._reach_before: tuple[float, float] | None = None
        self._bands: dict = {}  # ``curvature_band``'s answers

    # --- the STATE path (``odom_history.odometry_step``) -------------------------------------------------------------
    def valid(self, q: float) -> bool:
        return self._odo.valid(float(q))

    def measured(self, q: float) -> None:
        q = float(q)
        self._odo.measured(q)
        self._reach_before = self._reach
        reach = (self.link.branch(0, q), self.link.branch(1, q)) if self._reach is None else self._reach
        self._reach = tuple(self.link.step(w, q) for w in reach)

    def lost(self) -> None:
        self._odo.lost()
        self._reach_before, self._reach = self._reach, None

    def undo(self) -> None:
        self._odo.undo()
        self._reach = self._reach_before

    def odometry_angle(self, q: float) -> float:
        return self._odo.odometry_angle(float(q))

    # --- the wheel, in steering-map angles ---------------------------------------------------------------------------
    @property
    def side_known(self) -> bool:
        return self._reach is not None and abs(self._reach[1] - self._reach[0]) < SIDE_KNOWN_RAD

    def _table_wheel(self, q: float) -> float:
        """The estimate carried to the motor angle q; nothing kept."""
        return middle(self.link, q) if self._odo.wheel is None else self.link.step(self._odo.wheel, q)

    def _mapped(self, wheel: float) -> float:
        a = self.steering.angle(math.tan(wheel) / float(self.steering.wheelbase_m))
        return math.nan if a is None else float(a)

    def wheel(self, q: float) -> float:
        """NaN for an angle no steering has: no curvature, never a straight wheel."""
        q = float(q)
        return self._mapped(self._table_wheel(q)) if self.valid(q) else math.nan

    command_wheel = wheel  # the wheel a motor command holds

    def wheel_range(self, q: float) -> tuple[float, float]:
        """Every wheel the history allows at q, not only the estimate: a standing steer is done when all of them are
        there (Codex impl r1 P2)."""
        q = float(q)
        if not self.valid(q):
            return math.nan, math.nan
        if self._reach is None:
            ends = self.link.branch(0, q), self.link.branch(1, q)
        else:
            ends = tuple(self.link.step(w, q) for w in self._reach)
        lo, hi = sorted(self._mapped(w) for w in ends)
        return lo, hi

    def curvature_band(self, *angles: float, past: float = 0.0) -> tuple[float, float]:
        """The curvatures the wheels may really hold with the motor at any of ``angles`` or between them (the permit's
        stop arc, 2b): both branches, by the table's uncertainty either way. The history is not asked: the floor may push
        a standing wheel across the play with the motor held (Codex 2b r1 P1). One not read: any the motor is sent to.
        ``past``: how far the motor may go beyond the outermost of them, within its range (the axis' response). The table
        does not change: the answers for the few angles a control cycle asks about again and again are kept."""
        key = (angles, past)
        got = self._bands.get(key)
        if got is None:
            if len(self._bands) >= 1024:
                self._bands.clear()
            got = self._bands[key] = self._curvature_band(*angles, past=past)
        return got

    def _curvature_band(self, *angles: float, past: float) -> tuple[float, float]:
        qs = [float(q) for q in angles]
        if not qs or not all(self.valid(q) for q in qs):
            qs = [-self.q_max, self.q_max]
        qs += [max(min(qs) - float(past), min(-self.q_max, *qs)), min(max(qs) + float(past), max(self.q_max, *qs))]
        bands = [wheel_curvature_band(self.link, q, float(self.steering.wheelbase_m)) for q in qs]
        return min(b[0] for b in bands), max(b[1] for b in bands)

    def slack_max(self) -> float:
        """The farthest the wheels' curvature may be from the estimate's at any motor target, the side not known (the
        estimate then lies anywhere in the play)."""
        base, out = float(self.steering.wheelbase_m), 0.0
        for i in range(-60, 61):
            q = self.q_max * i / 60
            low, high = wheel_curvature_band(self.link, q, base)
            ks = [math.tan(self.link.branch(b, q)) / base for b in (0, 1)]
            out = max(out, high - min(ks), max(ks) - low)
        return out

    def curvature_max(self, cap_inv_m: float) -> float:
        """The strongest curvature the wheels may hold where the motor goes for +-``cap_inv_m`` (the scan placement's
        yaw bound, 2b)."""
        wheel, base = math.atan(float(cap_inv_m) * float(self.steering.wheelbase_m)), float(self.steering.wheelbase_m)
        out = 0.0
        for side in (-wheel, wheel):
            for pts in (self.link.up, self.link.down):
                q = min(max(inverse(pts, side), -self.q_max), self.q_max)
                out = max(out, *(abs(k) for k in wheel_curvature_band(self.link, q, base)))
        return out

    # --- command -----------------------------------------------------------------------------------------------------
    def motor_target(self, target: float, q: float) -> float:
        """The motor angle for a wheel-side target, as the goto steers (``ClientSteer``); the motor held where it is
        for a target or a reading no steering has."""
        q, k = float(q), self.steering.curvature(float(target))
        if k is None or not self.valid(q):
            return q
        steer = ClientSteer(self.link, wheelbase_m=float(self.steering.wheelbase_m), q_max_rad=self.q_max)
        steer.q, steer.wheel = q, self._table_wheel(q)
        return steer.motor_for(k)

    # --- what the fixed model does standing: nothing here ------------------------------------------------------------
    def presteer_started(self) -> bool:
        return False

    def presteer_target(self, _q: float) -> None:
        return None

    def outside_auto(self, _q: float) -> bool:
        return False


__all__ = ["LinkPlay", "Q_MAX_RAD"]
