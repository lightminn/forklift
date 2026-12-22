"""The autonomous survey drives past what its LiDAR has not seen (lead 2026-12-22): on the truck the far walls return
nothing, those cells stay unknown and held it at 0 both ways at all six standing places of 2026-12-21. While the
explorer holds the lease a seen obstacle, a silent scan and STOP stop it as before; unknown is only said on the
console. The part driven by hand before it (M1-M3) goes by the hand-driven survey's rule."""

import sys
from pathlib import Path

import numpy as np

from forklift_core.perception.obstacle_grid import OCCUPIED

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "tools"))
import test_bridge_scan as t  # noqa: E402 -- its synthetic world of boxes


def far_unseen(angles, ranges):
    """The room of 2026-12-21: nothing past 3 m returns."""
    return np.where(ranges > 3.0, np.nan, ranges)


def world(boxes=(), *, explorer=True, override=far_unseen):
    w = t.World(boxes, by_hand=True)
    w.override = override
    if explorer:
        w.permit.set_explorer(True)
    w.step(35)
    return w


def test_unseen_floor_holds_the_truck_without_the_rule_and_not_with_it():
    assert world(explorer=False).ask(1)[0] == 0.0 and world(explorer=False).ask(-1)[0] == 0.0
    w = world()
    for d in (1, -1):
        lim, why = w.ask(d)
        assert lim >= 0.13 and why == "ok", (d, lim, why)


def test_a_seen_obstacle_still_stops_it_and_only_that_way():
    w = world([t.BOX_AHEAD])
    assert w.ask(1) == (0.0, "occupied") and w.permit.permit_block("occupied")["blocked"] == "occupied"
    assert w.ask(-1)[0] > 0.0
    # behind, 6 cm of floor are left before the box: the stopping distance's creep, and nothing left closer up
    lim, why = world([t.BOX_BEHIND]).ask(-1)
    assert 0.0 < lim < 0.03 and why == "occupied"
    assert world([(-0.55, -0.25, -0.2, 0.2)]).ask(-1) == (0.0, "occupied")


def test_a_seen_obstacle_past_unseen_floor_slows_it():
    # a post 0.7 m ahead of the forks, everything nearer it unseen: the distance to it still sets the speed
    post = [(2.0, 2.3, -0.2, 0.2)]
    clear, held = world().ask(1, 0.5)[0], world(post).ask(1, 0.5)[0]
    assert 0.0 < held < clear


def test_a_silent_scan_still_stops_it():
    w = world()
    assert w.ask(1)[0] > 0.0
    w.step(40, scans=False)
    lim, why = w.ask(1)
    assert lim == 0.0 and why.startswith("sensor_silent")


def test_the_hand_overs_drop_what_the_other_policy_placed():
    w = world(explorer=False)
    assert w.permit.place_any_motion
    gen = w.permit.generation
    w.permit.set_explorer(True)
    assert not w.permit.place_any_motion and w.permit.generation == gen + 1 and w.ask(1)[0] == 0.0  # until a new scan
    w.permit.set_explorer(True)
    assert w.permit.generation == gen + 1  # once a hand-over, not every cycle
    w.permit.set_explorer(False)
    assert w.permit.place_any_motion
    w.step(35)
    assert w.ask(1)[0] == 0.0  # the plain permit's answer again


def test_the_grid_the_console_shows_keeps_its_unknown_cells():
    w = world([t.BOX_AHEAD])
    before = w.permit.snapshot.state.copy()
    w.ask(1)
    assert np.array_equal(w.permit.snapshot.state, before) and (before == 0).any() and (before == OCCUPIED).any()


# --- the bridge: who holds the lease decides -------------------------------------------------------------------------

class Permit:
    def __init__(self):
        self.calls = []

    def set_explorer(self, on):
        self.calls.append(on)


def bridge(**kw):
    import teleop_bridge as tb
    from test_teleop_bridge_truck_night import NoDevice

    b = tb.Bridge(NoDevice(), safety_watch=False, **kw)
    b.scan_permit = Permit()
    b.survey_explore = True
    return b


def test_the_rule_follows_the_explorers_lease():
    b = bridge(survey_advisory=True)
    b._explore_step(0)  # noqa: SLF001
    assert b.core.survey_advisory and b.scan_permit.calls == [] and b.explore_unseen_shown is False
    b.arbiter.lease, b.arbiter.lease_handoff = object(), "explore"
    b._explore_step(1)  # noqa: SLF001
    b._explore_step(2)  # noqa: SLF001
    assert not b.core.survey_advisory and b.scan_permit.calls == [True] and b.explore_unseen_shown is True
    b.arbiter.lease, b.arbiter.lease_handoff = None, None
    b._explore_step(3)  # noqa: SLF001
    assert b.core.survey_advisory and b.scan_permit.calls == [True, False] and b.explore_unseen_shown is False


def test_with_obstacle_stop_the_explorer_drives_as_before():
    b = bridge(survey_advisory=False)  # the CLI's --obstacle-stop
    b.arbiter.lease, b.arbiter.lease_handoff = object(), "explore"
    b._explore_step(0)  # noqa: SLF001
    assert b.scan_permit.calls == [] and not b.core.survey_advisory and b.explore_unseen_shown is False


def test_the_notes_say_which_rule_holds():
    import teleop_bridge as tb

    b = bridge(survey_advisory=True)
    assert tb.HAND_SURVEY_NOTE in b.notes(0) and tb.EXPLORE_UNSEEN_NOTE not in b.notes(0)
    b.explore_unseen_shown = True
    assert tb.EXPLORE_UNSEEN_NOTE in b.notes(0) and tb.HAND_SURVEY_NOTE not in b.notes(0)


def test_the_cli_gives_an_exploring_survey_the_hand_rule_until_the_hand_over():
    src = (REPO / "tools/teleop_bridge.py").read_text(encoding="utf-8")
    assert "by_hand = surveying and not (args.profile or args.obstacle_stop)" in src


