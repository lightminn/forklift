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


def front_unseen(angles, ranges):
    """Nothing comes back from the 60 degrees ahead; the walls beside and behind still do."""
    return np.where(np.abs(angles) < 0.52, np.nan, ranges)


def test_an_obstacle_seen_once_stops_it_until_its_floor_is_seen_free():
    # the layer forgets a cell 0.35 s after its last beam: an obstacle whose returns drop out is not unseen floor
    w = world([t.BOX_AHEAD], override=None)
    assert w.ask(1) == (0.0, "occupied")
    w.override = front_unseen
    w.step(40)
    assert w.ask(1) == (0.0, "occupied")
    w.boxes, w.override = [], None  # taken away, and its floor seen
    w.step(40)
    assert w.ask(1)[0] >= 0.13


def test_an_obstacle_seen_before_the_hand_over_is_kept_through_it():
    w = world([t.BOX_AHEAD], explorer=False, override=None)
    w.permit.set_explorer(True)
    w.override = front_unseen
    w.step(35)
    assert w.ask(1) == (0.0, "occupied")


def test_floor_seen_too_long_ago_holds_it_as_before():
    # the last grid's own evidence ages: the floor ahead last seen a scan before the newest one, then no scan more
    # (Codex's sequence): the drive ends at the evidence's age, before the sensor's
    w = world(override=None)
    w.step(-((w.host - t.T0) // (20 * t.MS)) % 5)  # to a scan's own step
    w.override = front_unseen
    w.step(5)
    assert w.ask(1)[0] > 0.0
    whys = []
    for _ in range(30):
        w.step(1, scans=False)
        whys.append(w.ask(1)[1])
    first = next(x for x in whys if x != "ok")
    assert first == "evidence_stale" and any(x.startswith("sensor_silent") for x in whys)


def test_a_grid_with_no_scan_in_it_holds_it():
    from dataclasses import replace

    w = world()
    w.permit.snapshot = replace(w.permit.snapshot, scans_used=0, newest_scan_s={},
                                state=np.zeros_like(w.permit.snapshot.state))
    assert w.ask(1) == (0.0, "no_scan_in_grid")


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


def test_a_drive_profile_is_refused_in_an_exploring_survey(capsys, tmp_path):
    import teleop_bridge as tb

    rc = tb.main(["--device", "/dev/null", "--survey", str(tmp_path), "--survey-explore", "--scan-socket", "/tmp/none",
                  "--profile", "x.yaml", "--site-record", "s.yaml", "--survey-socket", "/tmp/none2",
                  "--bundle-root", str(tmp_path)])
    assert rc == 2 and "--survey-explore takes no --profile" in capsys.readouterr().err


def test_the_cli_gives_an_exploring_survey_the_hand_rule_until_the_hand_over():
    src = (REPO / "tools/teleop_bridge.py").read_text(encoding="utf-8")
    assert "by_hand = surveying and not (args.profile or args.obstacle_stop)" in src


