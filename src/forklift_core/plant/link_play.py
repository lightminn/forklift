"""The measured steering play (``config/real/steer_link.yaml``) in the place of ``RealKinematics.play``: the full run
steers through the table the goto, the survey and the bridge use (docs/plans/2026-12-22-operating-link-play.md 1).

It answers what ``RealPlayModel`` answers, with the table everywhere: no segment gate, no standing presteer to find
the contact side. The wheel estimate starts at the middle of the band and is used from the first reading on, so
``contact_known`` (the callers' "use the estimate") is always true; whether the side is really known is ``side_known``."""

from __future__ import annotations

import math

from forklift_core.plant.steer_link import ClientSteer, LinkOdometry, SteerLink, middle

Q_MAX_RAD = math.radians(30.0)  # new motor targets at most (lead 2026-12-22): the mechanism ends at +-30.3 deg
SIDE_KNOWN_RAD = 1e-6  # every wheel the history allows is this close together


class LinkPlay:
    everywhere = active = contact_known = True

    def __init__(self, link: SteerLink, steering, *, q_max_rad: float = Q_MAX_RAD) -> None:
        self.link, self.steering, self.q_max = link, steering, float(q_max_rad)
        self._odo = LinkOdometry(link, steering)  # the one wheel estimate (it keeps it in an attribute named ``wheel``)
        self._reach: tuple[float, float] | None = None  # the wheels the history allows; None: a gap, any in the band
        self._reach_before: tuple[float, float] | None = None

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
