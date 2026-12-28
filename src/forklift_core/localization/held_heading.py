"""The heading over the hold before the pallet by the camera's gyro (docs/plans/2026-12-29-gyro-held-heading.md).

Over the last 0.70 m the SLAM correction is held and the odometry alone turns the truck: by the steering map, 0.72 deg rms
and 1.7 deg at most off the SLAM's answer when the hold ended (12 holds, 2026-12-28). ``CorrectedTurn`` turns the same wheel
distance by the gyro, less the bias of the newest stand; what it says apart from the steering is added to the raw
odometry's own heading as the truck rolls, so every reader -- the rear pose, the scans' history, the SLAM's own odometry --
goes on with one pose. Where the gyro does not say (no stand yet, one too long ago, samples missing), nothing is added:
the wheels turn it as ever. Nothing is added while the wheels stand: a bias a little off would turn a waiting truck.
"""

from __future__ import annotations

import math
import time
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
        self._apart = 0.0  # the gyro's heading less the odometry's without what was added
        self._added, self.on = 0.0, False
        self._told, self._told_ns = 0, 0  # stand_row's
        self._xy = tuple(odometry.pose[:2])
        self._looked, self._off = -math.inf, False
        self.rolling = False  # the newest STATE: samples are of use on a stand and in a hold, not on the way between
        self._lift: float | None = None
        self._row = self._cleared()

    def _cleared(self) -> dict:
        return {"turned_rad": 0.0, "at": dict(self.turn.seconds)}

    # ---- samples (host receipt, the camera's own axes) ----
    def push_gyro(self, rx_ns: int, w_xyz) -> None:
        self.gyro.push_gyro(int(rx_ns) - self.delay_ns, w_xyz, int(rx_ns))

    def push_accel(self, rx_ns: int, a_xyz) -> None:
        self.gyro.push_accel(int(rx_ns) - self.delay_ns, a_xyz)

    def off(self) -> bool:
        """Asked at each STATE: the file looked for once a second."""
        if self.off_file is None:
            return False
        now = time.monotonic()
        if now - self._looked >= 1.0:
            self._looked, self._off = now, self.off_file.exists()
        return self._off

    def bias_age(self, now_ns: int) -> float | None:
        blocks = self.gyro.blocks
        return None if not blocks else (int(now_ns) - blocks[-1]["t_ns"]) / 1e9

    @property
    def wants(self) -> bool:
        """Whether a sample of now is of use: for a stand's bias or a hold's turn."""
        return self.on or not self.rolling

    # ---- STATEs ----
    def timing(self, *, rx_ns: int, drive_zero: bool, lift_m: float) -> dict:
        """What ``RealOdometry.update`` needs besides the STATE."""
        moved = self._lift is not None and abs(lift_m - self._lift) > self.LIFT_STILL_M
        if self._lift is None or moved:
            self._lift = lift_m if math.isfinite(lift_m) else None
        return {"rx_ns": int(rx_ns), "drive_zero": bool(drive_zero), "lift_moving": moved}

    def update(self, mcu_time_us, boot_id, left, right, steering_rad, *, rx_ns: int, drive_zero: bool, on: bool, **kw):
        """``RealOdometry.update`` and, ``on``, its heading as the gyro says."""
        step = self.odometry.update(mcu_time_us, boot_id, left, right, steering_rad, rx_ns=int(rx_ns), drive_zero=drive_zero, **kw)
        return self.after(step, rx_ns=rx_ns, on=on)

    def after(self, step, *, rx_ns: int, on: bool):
        """The step just made (``odometry.update``), its heading as the gyro says where ``on``."""
        if on and not self.on:
            self._row = self._cleared()  # this hold's own
        self.on = on
        try:
            x, y, yaw = self.odometry.pose
            rolled, self._xy = (x, y) != self._xy, (x, y)
            self.rolling = rolled
            apart = float(self.turn.pose()[2]) - (yaw - self._added)
            more, self._apart = apart - self._apart, apart
            age = self.bias_age(rx_ns)
            self.why = "no_stand" if age is None else "bias_old" if age > self.bias_age_s else self.gyro.unavailable()
            if not (on and rolled and self.why is None and step.integrated and math.isfinite(more)) or more == 0.0:
                return step
        except Exception as exc:  # noqa: BLE001 -- the wheels go on without it
            self.why = f"error:{type(exc).__name__}"
            return step
        self._added += more
        self._row["turned_rad"] += more
        self.odometry.pose = (x, y, yaw + more)
        return replace(step, pose=self.odometry.pose)

    def take_row(self, now_ns: int | None = None) -> dict:
        """What was added since the hold began (or the last call), and the seconds the gyro and the wheels turned it."""
        was, age = self._row, self.bias_age(self._newest_ns() if now_ns is None else now_ns)
        self._row = self._cleared()
        s = {k: round(v - was["at"].get(k, 0.0), 2) for k, v in self.turn.seconds.items()}
        bias = self.gyro.bias
        return {"turned_deg": round(math.degrees(was["turned_rad"]), 3), "gyro_s": s["gyro"], "wheels_s": s["steer"],
                "bias_age_s": None if age is None else round(age, 1), "why": self.why,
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
