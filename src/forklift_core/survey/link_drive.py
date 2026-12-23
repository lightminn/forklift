"""Driving through the loose steering link (docs/plans/2026-12-22-explore-steer-link.md): from the curvature the path
tracker wants to the command that gets the wheels there. The table (``plant.steer_link``) says which motor angle a wheel
curvature needs, ``plant.steer_push`` adds what the motor stops short, the leg waits standing for its steering
(``SteerSettle``) and turns stay under the speed the bridge still places scans at. The goto client and the autonomous
survey steer by these same functions."""

from __future__ import annotations

import math

from forklift_core.plant.steer_link import ClientSteer, reach_curvature
from forklift_core.plant.steer_push import SteerPush

STEER_DRIVE_RAD = math.radians(3.0)  # Codex BC r2 P2-5: a leg stopped for its steering goes on within this
# and stops for it beyond this: rolling, the truck's motor comes to its angle (steer_push.py), standing it may not, so
# standing up at 3 deg only kept it off (a stop and a start every 0.5 s on a straight in the model)
STEER_STOP_RAD = math.radians(6.0)
STEER_REACHED_RAD = math.radians(1.0)  # plan D3: the measured motor angle within this of the one sent is settled
# a drive to a spot starts and goes on with its motor further off (reached, drive, stop): the wheels turn easier rolling
# and the tracker works the rest off. The three above cost the truck 7-12 s of standing a way, 9-19 stands
# (2026-12-23 evening)
GOTO_SETTLE_RAD = (math.radians(5.0), math.radians(6.0), math.radians(12.0))
GOTO_CURVATURE_OFF_INV_M = 0.15  # and the tour driver's own wait at a leg's start, on the wheels' curvature
TURN_SHARE = 0.9  # of the scan placement's yaw rate the client's turns stay under (plan D6)
Q_MAX_RAD = math.radians(30.0)  # the motor angle asked at most: the mechanism ends at +-30.3 deg
MIN_ROLL_MPS = 0.09  # a command to move is never slower: at 0.04-0.06 the truck stuck (goto_run3, 5); 0.09 arrived (run 6)
# how far ahead on its path the tracker aims. At 0.28 m a correction of the place by 2 cm asks a turn past what the
# wheels reach, and the way back through the play is a stand (goto_2355, 2026-12-22: 54 s in 36 waits over 18 m)
LOOKAHEAD_M = 0.70
PLAN_SHARE = 0.84  # the plan's share of the sure-reach curvature; the tracker keeps the rest (PR-A, Codex A r3)


class SteerSettle:
    """A leg's steering before any speed (plan D3): the measured motor angle within 1 deg of the one sent, judged only
    on commands that ask to move -- the tour driver's standing commands (a new leg's first, its old curvature; Codex
    E r4 P2-3) settle nothing -- then stopped beyond 6 deg until back within 3; a change of direction settles again. A
    motor that comes no nearer standing (``as_is``) goes from where it stands. Other angles: a goto's (GOTO_SETTLE_RAD)."""

    def __init__(self, reached_rad: float = STEER_REACHED_RAD, drive_rad: float = STEER_DRIVE_RAD,
                 stop_rad: float = STEER_STOP_RAD) -> None:
        self.settled, self.sign, self.going = False, 0, False
        self.reached, self.drive, self.stop = float(reached_rad), float(drive_rad), float(stop_rad)

    def allow(self, intent: float, off: float, as_is: bool = False) -> bool:
        """Whether the speed may go out: ``intent`` the driver's asked speed (signed), ``off`` the motor's distance
        from the angle wanted (rad), ``as_is`` it moves no nearer and is near enough (steer_push.py)."""
        if intent != 0.0:
            sign = 1 if intent > 0 else -1
            if sign != self.sign:
                self.sign, self.settled, self.going = sign, False, False
            self.settled = self.settled or as_is or off <= self.reached
        self.going = self.settled and (as_is or off <= (self.stop if self.going else self.drive))
        return self.going


def rolling(speed_ratio: float, full_mps: float) -> float:
    """The driver's speed ratio (of ``full_mps``), no slower than the truck rolls; a zero stays a zero."""
    if speed_ratio == 0.0 or full_mps <= 0:
        return speed_ratio
    return math.copysign(min(1.0, max(abs(speed_ratio), MIN_ROLL_MPS / full_mps)), speed_ratio)


def motor_angle(state) -> float | None:
    """The measured motor angle of a console state."""
    q = state.get("steering_rad")
    return float(sum(q) / len(q)) if q else None


def applied_through(steer: ClientSteer, push: SteerPush, q_sent: float | None, state,
                    reached_rad: float = STEER_REACHED_RAD) -> dict:
    """The state's ``applied`` as the tour driver reads it: the wheel's estimated curvature, not the motor's -- and only
    once the measured motor angle reached the one sent (a motor stopped short is not the wheel the estimate says, Codex
    BC r1 P2-13; nothing sent yet in this leg is not settled either, r2 P2-5): the driver waits till then, steering."""
    q = motor_angle(state)
    if q is not None:
        steer.observe(q)
    k = steer.curvature()
    reached = (k is not None and q_sent is not None
               and (q is None or push.as_is or abs(q - q_sent) <= reached_rad))
    return {**(state.get("applied") or {}), "curvature_inv_m": k if reached else math.inf}


def turn_cap_mps(steer: ClientSteer, steering, turn, k_wheel_target: float) -> float | None:
    """The speed a placed scan still allows (``turn``: the bridge's scan_turn), judged as the bridge judges -- on the
    wheel's angle through the link (its odometry's steering), not the motor's -- over the wheel now and the one asked
    for (Codex BC r1 P2-11 / r2 P2-7); None without one (no cap)."""
    if not isinstance(turn, dict):
        return None
    ks = [float(k_wheel_target)] + ([] if steer.curvature() is None else [steer.curvature()])
    qs = [q for q in (steering.angle(k) for k in ks) if q is not None]
    if not qs:
        return 0.0  # beyond the table: no placed scan at any speed
    k = steering.curvature_bound(qs, float(turn["margin_rad"]) + float(turn.get("gain", 0.0)) * max(abs(q) for q in qs))
    k = float(turn["kappa_map_inv_m"]) if k is None else min(float(k), float(turn["kappa_map_inv_m"]))
    if k <= 1e-9:
        return None
    most, lag = float(turn["yaw_rate_max_rad_s"]) / k, float(turn["lag_mps"])
    # TURN_SHARE's own margin gives way before the slowest speed the truck rolls at does
    return max(0.0, TURN_SHARE * most - lag, min(MIN_ROLL_MPS, most - lag))


def motor_command(steer: ClientSteer, push: SteerPush, steering, state, k_wheel: float, going: bool,
                  now: float) -> tuple[float, float]:
    """(the motor angle wanted, the curvature ratio to send) for a wheel curvature: the angle the link needs for it,
    sent past it by what the motor is short (steer_push.py)."""
    most = steer.q_max
    want = steer.motor_for(k_wheel)
    if state.get("armed") is False:
        push.restart()  # nothing sent moves the motor
    q = push.step(now, want, motor_angle(state), going or abs(state.get("rear_axle_speed_mps") or 0.0) > 0.02)
    km = steering.curvature(max(-most, min(most, q)))
    lim = float((state.get("limits") or {}).get("curvature_inv_m") or 1.0)
    return want, max(-1.0, min(1.0, (km or 0.0) / lim))


class LinkDrive:
    """One client's drive through the link: ``leg()`` before each leg, ``seen(state)`` on the state the tour driver
    reads, ``command`` on what it decided. ``track_k``: the curvature the wheels surely reach (the weaker side), the
    driver's limit; ``plan_k``: the plan's. ``settle``: SteerSettle's angles."""

    def __init__(self, link, steering, *, q_max_rad: float = Q_MAX_RAD,
                 settle: tuple = (STEER_REACHED_RAD, STEER_DRIVE_RAD, STEER_STOP_RAD)) -> None:
        self.angles = settle
        base = float(steering.wheelbase_m)
        self.link, self.steering = link, steering
        self.steer = ClientSteer(link, wheelbase_m=base, q_max_rad=q_max_rad)
        self.track_k = reach_curvature(link, q_max_rad, base)
        self.plan_k = PLAN_SHARE * self.track_k
        self.leg()

    def leg(self) -> None:
        """A new leg: its steering settles on its own target."""
        self.q_sent: float | None = None
        self.push, self.settle, self.going, self.short = SteerPush(), SteerSettle(*self.angles), False, None

    def observe(self, state) -> None:
        """Between the legs too: the play's side is the motor's whole history."""
        q = motor_angle(state or {})
        if q is not None:
            self.steer.observe(q)

    def seen(self, state):
        return None if state is None else {**state, "applied": applied_through(self.steer, self.push, self.q_sent, state, self.angles[0])}

    @property
    def as_is(self) -> bool:
        """The motor moves no further: the driver waits for its steering no more, the tracker works the rest off."""
        return self.push.as_is

    def stop(self) -> None:
        """A zero sent past ``command`` (a stale state)."""
        self.going = self.settle.going = False
        self.push.restart()

    def command(self, state, speed_ratio: float, curvature_ratio: float, now: float) -> tuple[float, float]:
        """The ``(speed_ratio, curvature_ratio)`` to send for the driver's (its curvature of ``track_k``)."""
        k, limits = curvature_ratio * self.track_k, state.get("limits") or {}
        self.q_sent, ratio = motor_command(self.steer, self.push, self.steering, state, k, self.going, now)
        cap = turn_cap_mps(self.steer, self.steering, state.get("scan_turn"), k)
        full = float(limits.get("forward_mps", 0.5) if speed_ratio >= 0 else limits.get("reverse_mps", 0.25))
        q, speed = motor_angle(state), rolling(speed_ratio, full)
        if cap is not None and full > 0:
            speed = math.copysign(min(abs(speed), cap / full), speed)  # turns slow down with the scan placement
        off = 0.0 if q is None else abs(q - self.q_sent)
        if not self.settle.allow(speed_ratio, off, self.push.as_is):
            speed = 0.0
        if self.push.as_is and self.short is None and q is not None:
            self.short = {"wanted_deg": round(math.degrees(self.q_sent), 2), "stood_deg": round(math.degrees(q), 2),
                          "push_deg": round(math.degrees(self.push.push), 2)}
        self.going = speed != 0.0
        return speed, ratio
