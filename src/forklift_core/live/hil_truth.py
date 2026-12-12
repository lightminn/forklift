"""The HIL run's wheel-side truth (real play PR-2b, docs/plans/2026-12-12-real-play-compensation.md section 6).

The MCU model's plant takes ``--steer-play UP:DOWN[:W0]``: a fixed dead band between the steering motor (what the KTH
reads) and the wheel. The model plant has no pose, so the truth the HIL LiDAR is cast from is made here: the same dead
band mirrored on each STATE's KTH steering, and an odometry of its own on the same wheel counts turning with that wheel
angle. The mirror samples the motor at the STATE rate on the KTH's counts where the plant clamps every millisecond on
its own angle -- a few mrad apart at most, checked against the model's axis log by the HIL test. Synthetic: no value
here is a measurement of the truck.
"""

from __future__ import annotations

import math
import re
from array import array

from forklift_core.live.odom_history import ENCODER_CUT
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.plant.real_vehicle import RealOdometry

_SPEC = re.compile(r"^([^:]+):([^:]+)(?::([^:]+))?$")


def parse_steer_play(spec: str) -> tuple[float, float, float]:
    """``UP:DOWN[:W0]`` as the model reads it: 0 <= UP, DOWN < 0.5 rad, -UP <= W0 <= DOWN (else ``ValueError``)."""
    m = _SPEC.match(str(spec).strip())
    try:
        if m is None:
            raise ValueError
        up, down = float(m.group(1)), float(m.group(2))
        w0 = 0.0 if m.group(3) is None else float(m.group(3))
    except ValueError:
        raise ValueError(f"--steer-play UP:DOWN[:W0]: {spec!r}") from None
    if not (0.0 <= up < 0.5 and 0.0 <= down < 0.5 and -up <= w0 <= down):
        raise ValueError(f"--steer-play UP:DOWN[:W0]: 0 <= UP, DOWN < 0.5 rad, -UP <= W0 <= DOWN: {spec!r}")
    return up, down, w0


def steer_play_arg(spec: str) -> str:
    """The model's ``--steer-play`` value: the parsed numbers written back (Codex PR-2b r1 P2: one reading for both)."""
    up, down, w0 = parse_steer_play(spec)
    return f"{up!r}:{down!r}:{w0!r}"


class HilWheelTruth:
    """``on_state(state, loop_pose)`` on every STATE the loop's odometry took (after it); ``pose`` the truth,
    ``summary()`` the run's gap between the loop's pose and the truth; ``trace_lines()`` each STATE's MCU time, KTH
    steering and mirrored wheel, for the comparison with the model's axis log (Codex PR-2b r1 P2)."""

    def __init__(self, vehicle, spec: str, *, max_gap_s: float = 0.2) -> None:
        self.up, self.down, self.w0 = parse_steer_play(spec)
        self.odometry = RealOdometry(vehicle, max_gap_s=max_gap_s)
        self.wheel_rad: float | None = None
        self.states = 0
        self.max_gap_m = 0.0
        self.max_gap_yaw_rad = 0.0
        self.final_gap_m = 0.0
        self.final_gap_yaw_rad = 0.0
        self.steer_missing = 0  # STATEs with no steering reading: the wheel held, the truth not checkable there
        self._t_us, self._q, self._w = array("q"), array("d"), array("d")

    @property
    def pose(self) -> tuple[float, float, float]:
        return tuple(float(v) for v in self.odometry.pose)

    def on_state(self, state, loop_pose) -> None:
        flags = int(state.fault_flags)
        q = math.nan if flags & int(FaultFlag.STEER_SENSOR_INVALID) else float(state.steering_rad)
        if not math.isfinite(q):
            self.steer_missing += 1
        else:
            if self.wheel_rad is None:
                self.wheel_rad = q + self.w0
            else:
                self.wheel_rad = min(max(self.wheel_rad, q - self.up), q + self.down)
        # no reading: the wheel stays where it was (the truth knows it); before any reading, straight
        w = 0.0 if self.wheel_rad is None else self.wheel_rad
        self._t_us.append(int(state.mcu_time_us))
        self._q.append(q)
        self._w.append(w)
        self.odometry.update(int(state.mcu_time_us), int(state.boot_id), int(state.wheel_count_left),
                             int(state.wheel_count_right), w, encoder_cut=bool(flags & int(ENCODER_CUT)))
        self.states += 1
        x, y, yaw = self.pose
        lx, ly, lyaw = (float(v) for v in loop_pose)
        self.final_gap_m = math.hypot(x - lx, y - ly)
        self.final_gap_yaw_rad = abs(math.remainder(yaw - lyaw, 2.0 * math.pi))
        self.max_gap_m = max(self.max_gap_m, self.final_gap_m)
        self.max_gap_yaw_rad = max(self.max_gap_yaw_rad, self.final_gap_yaw_rad)

    def summary(self) -> dict:
        return {"steer_play": [self.up, self.down, self.w0], "states": self.states, "max_gap_m": self.max_gap_m,
                "max_gap_yaw_rad": self.max_gap_yaw_rad, "final_gap_m": self.final_gap_m,
                "final_gap_yaw_rad": self.final_gap_yaw_rad, "pose": list(self.pose),
                "wheel_rad": self.wheel_rad, "steer_missing": self.steer_missing}

    def trace_lines(self):
        """``"MCU-us q-rad wheel-rad"`` per STATE taken."""
        for t, q, w in zip(self._t_us, self._q, self._w):
            yield f"{t} {q:.6f} {w:.6f}\n"


__all__ = ["HilWheelTruth", "parse_steer_play", "steer_play_arg"]
