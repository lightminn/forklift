"""Transport plan PR-a (ws1 job 24830, Codex transport rounds 29-31): a new steering target stays inside the command
range, but a DRIVE re-made at the end of the tick -- the speed cap, a turn waiting for the other way to settle -- keeps
the tick's slewed steering and sets its wheels on that steering's curvature (finalize), even for a measured q between
the command range's end and the joint limit."""

from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import real_loop as rl
from forklift_core.plant.kinematics import RealDrive

from real_loop_rig import KIN, Rig


class _Sent(Exception):
    pass


def _sent_drive(r, command_, steer, *, may=None):
    seen = {}

    def command(cmd, now_ns):
        seen["cmd"] = cmd
        raise _Sent

    r.loop.port.command = command
    if may is not None:
        r.loop.book.may_act = lambda now_ns: may
    with pytest.raises(_Sent):
        r.loop._auto_drive(r.now, command_, steer, rl.TickRecord(t=0.0, start_interval_s=None))
    return seen["cmd"]


def _held(q, speed):
    k = KIN.cfg.steering.curvature(q)
    return KIN.finalize(KIN.command(speed, k), np.array([q]))


@pytest.mark.parametrize("branch", ["speed_cap", "other_way"])
def test_a_drive_remade_at_the_tick_end_keeps_the_slewed_steering_and_its_wheels(branch):
    lo, hi = KIN.cfg.steering.angle_range
    q = hi - KIN.cfg.steering_control["command_margin_rad"] / 2  # inside the map, past the command range
    r = Rig()
    steer = np.array([q])
    if branch == "speed_cap":
        cap = r.loop._speed_cap()
        cmd = _sent_drive(r, SimpleNamespace(drive=_held(q, cap * 2)), steer)
        want = _held(q, cap)
    else:
        cmd = _sent_drive(r, SimpleNamespace(drive=_held(q, 0.04)), steer, may={-1: 1.0, 1: 0.0})
        want = _held(q, 0.0)
    d = cmd.drive
    assert isinstance(d, RealDrive)
    assert d.steering_rad == (q,) and tuple(cmd.steering_command) == (q,)
    assert d.curvature_inv_m == pytest.approx(KIN.cfg.steering.curvature(q))
    assert d.speed_mps == pytest.approx(want.speed_mps)
    assert d.wheel_rates_rad_s == pytest.approx(want.wheel_rates_rad_s)
