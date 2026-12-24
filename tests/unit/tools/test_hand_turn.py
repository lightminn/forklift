"""Hand driving without a map: the pose turns by the loose link's table and the rear wheels, not by the motor's angle
(2026-12-24: the scans of a 17 m drive lay fanned out, the heading 178 deg off)."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataclasses  # noqa: E402

import pytest  # noqa: E402
import teleop_bridge as tb  # noqa: E402
from test_bridge_scan_degrade import VEH, DWorld, Sample, dstate  # noqa: E402

from forklift_core.plant import steer_link as sl  # noqa: E402

LINK, BASE = sl.load(use="loose"), VEH.steering.wheelbase_m


class Truck:
    """The true heading of a truck whose wheel follows the motor through the loose link."""

    def __init__(self, on):
        self.w, self.yaw, self.gone, self.wheel, self.missing = DWorld(), 0.0, 0.0, None, (False, False)
        self.slip = [1.0, 1.0]
        if on:
            self.w.permit.set_turn(LINK, BASE)

    def drive(self, metres, motor_deg, v=0.4):
        w, q = self.w, math.radians(motor_deg)
        self.wheel = sl.middle(LINK, q) if self.wheel is None else LINK.step(self.wheel, q)
        k = math.tan(self.wheel) / BASE
        for _ in range(round(abs(metres) / (v * 0.02))):
            s = math.copysign(v * 0.02, metres)
            w.host, w.t_us = w.host + 20_000_000, w.t_us + 20_000
            self.yaw, self.gone = self.yaw + s * k, self.gone + abs(s)
            for i, side in enumerate((-1, 1)):
                w.counts[i] += self.slip[i] * s * (1 + side * k * VEH.track_m / 2) / VEH.wheel_radius_m[i] * VEH.counts_per_wheel_rev[i] / (2 * math.pi)
            st = dataclasses.replace(dstate(w.t_us, [round(c) for c in w.counts], (400, 400), boot=w.boot), steering_rad=q)
            w.permit.on_state(Sample(w.host, st), delay_s=0.03, parts={"steering_unknown": False, "mt_missing": self.missing})

    @property
    def off_deg(self):
        d = self.w.permit.pose[2] - self.yaw
        return abs(math.degrees(math.atan2(math.sin(d), math.cos(d))))


def around(t):
    for motor in (20.0, 5.0, -20.0, -4.0, 25.0, 0.0):
        t.drive(2.0, motor)
        t.drive(-0.6, motor)


def test_the_heading_holds_over_fifteen_metres_of_turns():
    was, now = Truck(False), Truck(True)
    around(was), around(now)
    assert now.gone > 15.0 and was.off_deg > 20.0 and now.off_deg < 2.0, (was.off_deg, now.off_deg)


def test_a_slipping_wheel_does_not_turn_it():
    t = Truck(True)
    t.drive(1.0, 0.0)
    t.slip = [1.0, 1.4]
    t.drive(1.0, 0.0)  # the wheels alone: 43 deg
    assert t.off_deg < 6.0, t.off_deg
    t.slip, at = [1.0, 1.0], t.off_deg
    t.drive(3.0, 10.0)
    assert t.off_deg < at + 2.0


def test_with_one_wheel_the_table_alone_turns_it():
    t = Truck(True)
    t.missing = (False, True)
    around(t)
    assert t.off_deg < 6.0, t.off_deg


def test_what_had_gathered_before_a_break_is_gone_after_it():
    t = Truck(True)
    t.drive(1.0, 0.0)
    t.slip = [1.0, 1.15]
    t.drive(0.2, 0.0)
    assert abs(t.w.permit._turn_mix.win[1]) > 0.01
    t.slip, t.missing = [1.0, 1.0], (False, True)
    t.drive(0.02, 0.0)
    assert t.w.permit._turn_mix.win == (0.0, 0.0)


@pytest.mark.parametrize("wheels", [True, False])
def test_the_map_build_turns_a_survey_driven_by_hand_as_the_console_did(monkeypatch, wheels):
    """The two read the same STATEs: through turns and a slipping wheel. The table alone is another heading."""
    from forklift_core.live import survey_build as sb

    t, off = Truck(True), []
    steps, live = sb.OdomSteps(VEH, sb.odom_params(VEH)), t.w.permit.on_state
    steps.use_link(LINK, wheels=wheels)

    def both(sample, **kw):
        live(sample, **kw)
        step, _, _ = steps.advance(sample, 1)
        assert step.pose == steps.odo.pose
        off.append(max(abs(a - b) for a, b in zip(step.pose, t.w.permit.pose, strict=True)))

    monkeypatch.setattr(t.w.permit, "on_state", both)
    around(t)
    t.slip = [1.0, 1.3]
    t.drive(1.0, 0.0)
    t.slip = [1.0, 1.0]
    around(t)
    assert max(off) < 1e-6 if wheels else max(off) > 0.02, max(off)


def test_a_surveys_header_says_what_its_pose_turns_by(tmp_path):
    hand = tb.survey_turns(None, (LINK, None))
    assert hand == {"steer_link": LINK.spec(), "turn_wheels": True} and sl.from_spec(hand["steer_link"]).spec() == LINK.spec()
    assert tb.survey_turns(LINK, None) == {"steer_link": LINK.spec()}  # exploring: the table alone, as its drive
    assert tb.survey_turns(None, tb.hand_table(tmp_path / "none.yaml")) == {}  # by the motor's angle, as the console's then


def test_only_the_pose_reads_the_table():
    p = Truck(True).w.permit
    assert p.steer_link is None
    p.set_link(LINK, BASE)
    assert p._turn_link is None


def test_hand_driving_takes_it_and_a_table_that_cannot_be_read_is_a_warning(tmp_path, capsys):
    rows = SimpleNamespace(rows=[], put_row=lambda r: rows.rows.append(r))
    p = DWorld().permit
    assert tb.hand_turn_link({"map_id": "m"}, p, VEH, exploring=False) is False
    assert tb.hand_turn_link(None, p, VEH, exploring=True) is False and p._turn_link is None
    assert tb.hand_turn_link(None, None, VEH, exploring=False) is False
    bad = tmp_path / "bad.yaml"
    for text in (None, "unit: deg\nup: [[0, 0]]\n", ": ["):
        if text is not None:
            bad.write_text(text)
        assert tb.hand_turn_link(None, p, VEH, exploring=False, record=rows, table=tb.hand_table(bad)) is False
        assert p._turn_link is None and rows.rows[-1]["ok"] is False and "motor's angle" in capsys.readouterr().err
    assert tb.hand_turn_link(None, p, VEH, exploring=False, record=rows) is True
    assert p._turn_link is not None and rows.rows[-1]["ok"] is True
