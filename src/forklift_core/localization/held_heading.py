"""The heading over the hold before the pallet by the camera's gyro (docs/plans/2026-12-29-gyro-held-heading.md).

Over the last 0.70 m the SLAM correction is held and the odometry alone turns the truck: by the steering map, 0.72 deg rms
and 1.7 deg at most off the SLAM's answer when the hold ended (12 holds, 2026-12-28). ``CorrectedTurn`` turns the same wheel
distance by the gyro, less the bias of the newest stand; what it says apart from the steering is added to the raw
odometry's own heading as the truck rolls, so every reader -- the rear pose, the scans' history, the SLAM's own odometry --
goes on with one pose. Where the gyro does not say (no stand yet, one too long ago, samples missing), nothing is added:
the wheels turn it as ever. The hold lasts through the insert, and so does this: a truck that turned there beside its wheels
went straight on by what it believed, a blade 6 mm into a leg (mock, 2026-12-29). Each STATE's interval is added for itself, and only in the hold it was driven in: one that did
not roll adds nothing (a bias a little off would turn a waiting truck), and one that comes after its hold's end is the
wheels' (the SLAM's answer then has that turn in it already).
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import replace

from forklift_core.localization.real_corrected_odometry import CorrectedTurn, CorrectedTurnConfig
from forklift_core.localization.real_gyro_yaw import RealGyroYaw


class _Gyro(RealGyroYaw):
    def _try_block(self, lo: int, hi: int) -> bool:
        """A gyro that gives one value on and on measures nothing (the truck's shook by 0.13 deg/s standing): no bias from it,
        so the wheels turn the truck."""
        _, w = self.gyro.window(lo, hi)
        if len(w) and not (w.max(axis=0) - w.min(axis=0)).any():
            return self._reject("gyro_flat")
        return super()._try_block(lo, hi)


class HeldHeading:
    # the bias drifts by 7e-5 deg/s each second as the camera warms (gyro_model_d435i_static_20261023): over 300 s 0.02 deg/s,
    # 0.2 deg of a 10 s hold -- well under what the wheels are off
    BIAS_AGE_S = 300.0
    # a tick may bring the samples 50 ms after the STATEs, and they are up to 64 ms late themselves (2026-12-28)
    WAIT_S = 0.25
    LIFT_STILL_M = 0.001  # the fork height wanders less than this at rest
    FLAT_N = 50  # 0.25 s of one value: the truck's gyro at rest gave eight at most (tests/fixtures/imu_stand)
    LAST_N = 80  # the samples of the last 0.4 s on the way: a hold begins with them

    def __init__(self, odometry, *, sample_delay_s: float, bias_age_s: float = BIAS_AGE_S, off_file=None) -> None:
        """``sample_delay_s``: a sample was taken about this long before its receipt. ``off_file``: while it is there, the
        wheels turn it as before."""
        self.off_file = off_file
        self.odometry, self.delay_ns = odometry, int(round(sample_delay_s * 1e9))
        self.bias_age_s = float(bias_age_s)
        self.gyro = _Gyro()
        self.turn = CorrectedTurn(self.gyro, CorrectedTurnConfig(finalize_timeout_s=self.WAIT_S), initial_pose=odometry.pose)
        odometry.corrected = self.turn
        self.turn.curvature = odometry.cfg.steering.curvature
        self.why: str | None = "no_stand"  # why the wheels turn it now
        self.refused: str | None = None  # the caller's: the tilt sensor is not gone by now
        self._error: str | None = None  # of this STATE
        self._added, self._more, self.on, self._hold = 0.0, 0.0, False, 0
        self._last, self._same, self._was = deque(maxlen=self.LAST_N), 0, None
        self._told, self._told_ns = 0, 0  # stand_row's
        self._xy = tuple(odometry.pose[:2])
        self._looked, self._off = -math.inf, False
        self.rolling = False  # the newest STATE: samples are of use on a stand and in a hold, not on the way between
        self._lift: float | None = None
        self._row = self._cleared()
        self.turn.on_final = self._interval

    @staticmethod
    def _cleared() -> dict:
        return {"turned_rad": 0.0, "gyro_s": 0.0, "wheels_s": 0.0, "by_wheels": {}}

    # ---- samples (host receipt, the camera's own axes) ----
    def push_gyro(self, rx_ns: int, w_xyz) -> None:
        """Every sample; on the way between stands and holds it is only put by."""
        if not self.wants:
            self._last.append((rx_ns, w_xyz))
            return
        while self._last:
            self._take(*self._last.popleft())
        self._take(rx_ns, w_xyz)

    def _take(self, rx_ns: int, w_xyz) -> None:
        w = tuple(w_xyz)
        self._same, self._was = self._same + 1 if w == self._was else 1, w
        self.gyro.push_gyro(int(rx_ns) - self.delay_ns, w, int(rx_ns))

    def push_accel(self, rx_ns: int, a_xyz) -> None:
        self.gyro.push_accel(int(rx_ns) - self.delay_ns, a_xyz)

    def off(self) -> bool:
        """Asked at each STATE: the file looked for once a second."""
        if self.off_file is None:
            return False
        now = time.monotonic()
        if now - self._looked >= 1.0:
            self._looked = now
            try:
                self._off = self.off_file.exists()
            except OSError:
                self._off = False
        return self._off

    def bias_age(self, now_ns: int) -> float | None:
        blocks = self.gyro.blocks
        return None if not blocks else (int(now_ns) - blocks[-1]["t_ns"]) / 1e9

    @property
    def wants(self) -> bool:
        """Whether a sample of now is of use: for a stand's bias or a hold's turn."""
        return self.on or not self.rolling

    # ---- STATEs ----
    def begin(self, on: bool) -> None:
        """Before the STATE's samples and its step: whether the hold is on."""
        if on and not self.on:
            self._row = self._cleared()  # this hold's own
            self._hold += 1
        self.on, self._error = bool(on), None
        self.turn.tag = self._hold if on else None

    def failed(self, exc: BaseException) -> None:
        """The samples could not be had for this STATE: the wheels turn it, and the run goes on."""
        self._error = self.why = f"error:{type(exc).__name__}"

    def timing(self, *, rx_ns: int, drive_zero: bool, lift_m: float) -> dict:
        """What ``RealOdometry.update`` needs besides the STATE, once its samples are in."""
        self.why = self._why(rx_ns)
        moved = self._lift is not None and abs(lift_m - self._lift) > self.LIFT_STILL_M
        if self._lift is None or moved:
            self._lift = lift_m if math.isfinite(lift_m) else None
        return {"rx_ns": int(rx_ns), "drive_zero": bool(drive_zero), "lift_moving": moved}

    def _why(self, rx_ns: int) -> str | None:
        age = self.bias_age(rx_ns)
        return (self.refused or self._error or ("no_stand" if age is None else "bias_old" if age > self.bias_age_s else None)
                or ("gyro_flat" if self._same >= self.FLAT_N else None) or self.gyro.unavailable())

    def _interval(self, it, yaw: float | None) -> None:
        """One STATE's interval, the gyro's turn over it known, or known not to come (None)."""
        if it.tag is None or it.tag != self._hold or not self.on or it.distance == 0.0:
            return
        by_gyro = yaw is not None and self.why is None and math.isfinite(yaw)
        s = (it.t1 - it.t0) / 1e9
        self._row["gyro_s" if by_gyro else "wheels_s"] += s
        if not by_gyro:  # nothing against the gyro and yet the wheels: no sample of it covered the interval in time
            why = self.why or "not_covered"
            self._row["by_wheels"][why] = self._row["by_wheels"].get(why, 0.0) + s
        if by_gyro:
            self._more += yaw - it.distance * it.kappa

    def after(self, step):
        """The step just made (``odometry.update``), its heading as the gyro says for what became known with it."""
        more, self._more = self._more, 0.0
        self.rolling, self._xy = tuple(step.pose[:2]) != self._xy, tuple(step.pose[:2])
        if more == 0.0 or not step.integrated:
            return step
        x, y, yaw = self.odometry.pose
        self._added += more
        self._row["turned_rad"] += more
        self.odometry.pose = (x, y, yaw + more)
        return replace(step, pose=self.odometry.pose)

    def take_row(self, now_ns: int | None = None) -> dict:
        """What was added since the hold began (or the last call), and the seconds of it the gyro and the wheels turned."""
        was, age = self._row, self.bias_age(self._newest_ns() if now_ns is None else now_ns)
        self._row = self._cleared()
        bias = self.gyro.bias
        return {"turned_deg": round(math.degrees(was["turned_rad"]), 3), "gyro_s": round(was["gyro_s"], 2),
                "wheels_s": round(was["wheels_s"], 2), "bias_age_s": None if age is None else round(age, 1),
                "why": self.why, "by_wheels": {k: round(s, 2) for k, s in was["by_wheels"].items()},
                "bias_dps": None if bias is None or self.gyro.up is None
                else round(math.degrees(float(bias @ self.gyro.up)), 4), "errors": self.turn.errors}

    STAND_ROW_S = 5.0

    def stand_row(self, now_ns: int) -> dict | None:
        """For the record, every 5 s of a stand: the bias as measured there (None: nothing measured since the last)."""
        blocks = self.gyro.blocks
        if len(blocks) == self._told or now_ns - self._told_ns < self.STAND_ROW_S * 1e9:
            return None
        n, self._told, self._told_ns = len(blocks) - self._told, len(blocks), int(now_ns)
        b = blocks[-1]
        return {"at_ns": int(b["t_ns"]), "blocks": n, "bias_dps": [round(math.degrees(v), 4) for v in b["bias"]],
                "about_up_dps": round(math.degrees(float(self.gyro.bias @ self.gyro.up)), 4), "rejected": dict(self.gyro.rejected_blocks)}

    def _newest_ns(self) -> int:
        return self.gyro.gyro.t[-1] if self.gyro.gyro.t else 0


__all__ = ["HeldHeading"]
