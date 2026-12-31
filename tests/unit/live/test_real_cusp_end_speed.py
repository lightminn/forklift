"""docs/plans/2026-12-31-cusp-ends.md: at a gear change the drive permission lets the truck keep the speed its wheels turn at,
where the whole stop past it is free; anything standing there, and the way's own end, are as before."""

from __future__ import annotations

import numpy as np
import pytest
from test_real_path_end_hold import LegTo, PermissionLayer, T, transport_core

from forklift_core.mission.core import MissionCore
from forklift_core.safety.truth_access import SafetySpeed

ROLLING = SafetySpeed(0.05, 0.065, (1,))  # 5 cm/s and the width of its reading


class Leg(LegTo):
    def __init__(self, end, last):
        super().__init__(end)
        self.last = last

    @property
    def leg_end_index(self):
        return 9 if self.last else 4

    def here_to_goal_m(self):
        return 5.0

    def path_arrays(self):
        return np.zeros((10, 3)), None, None


class Layer(PermissionLayer):
    def limit(self, t, *, path_end_over_m=0.0, **kw):
        real = self.permission.allowed_speed
        self.permission.allowed_speed = lambda *a, **k: real(*a, **k, path_end_over_m=path_end_over_m)
        try:
            return super().limit(t, **kw)
        finally:
            del self.permission.allowed_speed


def asked(*occupied, left=0.01, last=False, on=True, phase="transport", speed=ROLLING):
    c, layer, perm = transport_core(speed, *occupied, phase=phase, left=left)
    c.obstacle["layer"] = Layer(perm)
    c.trackers[phase] = Leg((left, 0.0, 0.0), last)
    if on:
        c.options.real_cusp_end_mps = 0.05
    return c.permission(T, (0.0, 0.0, 0.0), 0.0, 0.05, False, None)


@pytest.mark.parametrize("phase", ["approach", "transport", "return_home"])
@pytest.mark.parametrize("left", [0.03, 0.02, 0.01])
def test_a_gear_change_is_come_to_at_five_centimetres_a_second(phase, left):
    out = asked(left=left, phase=phase)
    assert not out.obstacle_hold and out.requested_speed == pytest.approx(0.05, abs=0.006), out


def test_without_it_the_same_truck_is_held_there():
    out = asked(on=False)
    assert out.obstacle_hold and out.requested_speed == 0.0, out


@pytest.mark.parametrize("phase", ["transport", "return_home"])
def test_the_ways_own_end_is_as_before(phase):
    assert asked(last=True, phase=phase) == asked(last=True, phase=phase, on=False)


def test_a_thing_past_the_gear_change_still_stops_it():
    """The front is 1.29 m ahead: a thing 5 cm past where it will be is not the gear change's to pass."""
    free, stands = asked(left=0.03), asked((1.36, 0.0), left=0.03)
    assert free.requested_speed > 0.04 and stands.requested_speed == 0.0, (free, stands)


def test_the_room_covers_the_stop_from_the_speed_and_its_reading():
    from pathlib import Path

    import yaml

    from forklift_core.control.drive_permission import StoppingModel

    root = Path(__file__).resolve().parents[3]
    conf = yaml.safe_load((root / "config/real/obstacle_layer_real.yaml").read_text())["permission"]
    model = StoppingModel(conf["latency_s"] + 0.20, conf["decel_mps2"], 0.0)
    assert model.distance_m(0.07) <= MissionCore.CUSP_OVER_M + 1e-9
