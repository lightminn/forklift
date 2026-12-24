"""The autonomous survey drives past what its LiDAR has not seen (lead 2026-12-22): on the truck the far walls return
nothing, those cells stay unknown and held it at 0 both ways at all six standing places of 2026-12-21. While the
explorer holds the lease a seen obstacle, a silent scan and STOP stop it as before; unknown is only said on the
console. The part driven by hand before it (M1-M3) goes by the hand-driven survey's rule."""

import sys
from pathlib import Path

import numpy as np
import pytest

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
    w.step(100)
    assert w.ask(1) == (0.0, "occupied")
    w.boxes, w.override = [], None  # taken away, and its floor seen
    w.step(40)
    assert w.ask(1)[0] >= 0.13


def test_the_floor_a_person_walked_over_is_given_back_once_looked_through():
    # the far wall behind them returns nothing: their floor is never seen free, and it must not hold the truck for good
    w = world([t.BOX_AHEAD])
    assert w.ask(1) == (0.0, "occupied")
    w.boxes = []
    w.step(100)
    assert w.ask(1) == (0.0, "occupied")
    w.step(80)
    assert w.ask(1)[0] >= 0.13


def looks(rows, n=720, *, off=0.0):
    """Whether a seen post's cells are still kept after ``rows`` of ``(stamp, range all round, the truck's own)``."""
    from dataclasses import replace

    from forklift_core.perception.obstacle_grid import ObstacleScan
    from forklift_core.perception.seen_obstacles import SeenObstacles

    snap = world([(2.0, 2.3, -0.2, 0.2)]).permit.snapshot
    angles = np.linspace(-np.pi, np.pi, n, endpoint=False) + off
    seen = SeenObstacles()
    assert seen.take(1, snap).any()
    for stamp, ranges, own in rows:
        seen.look(1, ObstacleScan(stamp, "s", (0.0, 0.0, 0.0), (0.21, 0.0, 0.0), angles, np.full(n, ranges),
                                  np.full(n, own)))
    return bool(seen.take(1, replace(snap, state=np.zeros_like(snap.state))).any())


NOTHING, WALL = np.nan, 5.0


def test_a_kept_obstacle_is_given_back_only_after_three_seconds_of_looking_through_it():
    def every(ranges, own=False, k=range(35)):
        return [(0.1 * i, ranges, own) for i in k]

    assert looks(every(NOTHING, k=range(28)))
    assert not looks(every(NOTHING)) and not looks(every(WALL))
    assert looks(every(0.5)) and looks(every(NOTHING, own=True))  # something nearer, the truck's own body
    # seen again now and then, one look in ten: the count begins again
    assert looks([(0.1 * i, 0.5 if i % 10 == 0 else NOTHING, False) for i in range(60)])


def test_given_back_is_given_back_whatever_the_next_scan_of_the_batch_sees():
    # Codex: three seconds full, then a nearer thing: with a grid between the two or not, the same
    assert not looks([(0.1 * i, NOTHING, False) for i in range(35)] + [(3.5, 0.5, False)])


def test_the_whole_mark_round_an_obstacle_stays_as_long_as_it_is_seen_and_three_seconds_on():
    # the grid draws a return wider than it is: the ring's own beams go past the box, seen all the while
    w = world([t.BOX_AHEAD], override=None)
    w.step(200)
    ring = (w.permit.snapshot.state == OCCUPIED).sum()
    w.override = front_unseen
    w.step(100)
    assert w.permit._kept.sum() >= 0.9 * ring  # noqa: SLF001


def test_the_same_scans_give_the_same_answer_however_the_worker_takes_them():
    # Codex: the box seen, 3.2 s of nothing (given back), one thing right before the scanner that marks no cell of the
    # box, 0.5 s of nothing -- one scan a grid, three or four
    answers = []
    for batch in (5, 15, 20):
        held = Held()
        w = t.World([t.BOX_AHEAD], by_hand=True, worker=held)
        w.permit.set_explorer(True)
        w.step(35)
        held.run()
        k = [0]

        def sees(angles, ranges, k=k):
            k[0] += 1
            return np.where(np.abs(angles) < 0.52, 0.15 if k[0] == 33 else np.nan, ranges)

        w.boxes, w.override = [], sees
        for n in range(190):
            w.step(1)
            if (n + 1) % batch == 0:
                held.run()
        held.run()
        w.step(1, scans=False)
        answers.append(bool(w.permit._kept[t_cell(w, 1.7, 0.0)]))  # noqa: SLF001
    assert answers == [False] * 3


def test_a_silent_spell_is_no_look():
    assert looks([(0.1 * i, NOTHING, False) for i in range(5)] + [(3.7, NOTHING, False)])


def test_the_answer_does_not_hang_on_how_the_worker_batches():
    # Codex: a nearer thing cuts every other look; two scans a refresh read only the open one
    held = Held()
    w = t.World([t.BOX_AHEAD], by_hand=True, worker=held)
    w.permit.set_explorer(True)
    w.step(35)
    held.run()
    k = [0]

    def every_other(angles, ranges):
        k[0] += 1
        return np.where(np.abs(angles) < 0.52, 0.6 if k[0] % 2 else np.nan, ranges)

    w.boxes, w.override = [], every_other
    for _ in range(25):
        w.step(10)
        held.run()
    w.override = front_unseen
    w.step(25)
    held.run()
    w.step(1, scans=False)
    assert w.permit._kept[t_cell(w, 1.7, 0.0)]  # noqa: SLF001


def test_every_beam_across_a_cell_counts_and_only_those():
    # against the geometry itself: sparse beams, some of them the truck's own or cut near, a reach of 4.6 m
    from forklift_core.perception.obstacle_grid import ObstacleScan
    from forklift_core.perception.seen_obstacles import _looks

    rng = np.random.default_rng(3)
    cells = np.stack(np.meshgrid(np.arange(-100, 100, 3), np.arange(-100, 100, 3)), axis=-1).reshape(-1, 2)
    for n in (397, 1440):
        angles = np.linspace(-np.pi, np.pi, n, endpoint=False) + 0.003
        ranges = np.where(rng.random(n) < 0.05, rng.uniform(0.3, 4.0, n), np.where(rng.random(n) < 0.5, np.nan, 9.0))
        own = rng.random(n) < 0.01
        scan = ObstacleScan(0.0, "s", (0.3, -0.2, 0.4), (0.21, 0.0, np.pi), angles, ranges, own,
                            limit_m=np.full(n, 4.6))
        through, cut = _looks(scan, cells, 0.05)
        o = np.array([0.3 + 0.21 * np.cos(0.4), -0.2 + 0.21 * np.sin(0.4)])
        d, a = (cells + 0.5) * 0.05 - o, angles + 0.4 + np.pi
        along = d[:, None, 0] * np.cos(a) + d[:, None, 1] * np.sin(a)
        across = (along > 0) & (np.abs(d[:, None, 1] * np.cos(a) - d[:, None, 0] * np.sin(a)) <= 0.025)
        beyond = np.hypot(*d.T)[:, None] + 0.025
        bad = across & (own | (np.nan_to_num(ranges, nan=np.inf) < beyond))
        assert np.array_equal(cut, bad.any(axis=1)) and cut.any()
        assert np.array_equal(through, across.any(axis=1) & ~cut & (beyond[:, 0] <= 4.6)) and through.any()


def test_a_kept_obstacle_stays_where_it_is_while_the_truck_drives_on():
    # Codex's drive: the box's returns drop out and the truck goes on: it stops before the box, the grid's window
    # having moved on with it
    w = world([(1.8, 2.1, -0.3, 0.3)], override=None)
    assert w.ask(1)[0] > 0.0
    w.override = front_unseen
    for _ in range(12):
        w.step(10, speed=0.1)
        if w.ask(1)[0] == 0.0:
            break
    assert w.ask(1) == (0.0, "occupied") and 0.05 < w.pose_x < 0.3


class Held(t.bs.InlineLayer):
    """A worker that runs what it was handed when the test says so, as the thread does after a long refresh."""

    def __init__(self):
        super().__init__()
        self.jobs = []

    def submit(self, job):
        self.jobs.append(job)

    def run(self):
        jobs, self.jobs = self.jobs, []
        if jobs:
            self._result = t.bs.run_jobs(jobs, self._seen)


def test_an_obstacle_seen_just_before_the_hand_over_is_kept_though_its_grid_was_never_made():
    held = Held()
    w = t.World([], by_hand=True, worker=held)
    w.step(35)
    held.run()
    w.boxes = [t.BOX_AHEAD]
    w.step(5)  # its one scan waits at the worker
    w.permit.set_explorer(True)
    w.override = front_unseen
    w.step(35)
    assert w.ask(1)[0] == 0.0
    held.run()
    w.step(1, scans=False)
    lim, why = w.ask(1)
    assert lim < 0.06 and why == "occupied"  # one fresh scan's box: the few centimetres before it, no more


def test_an_obstacle_in_a_backlogs_first_scan_is_kept():
    # the worker was behind: the box is in the oldest of the scans it takes at once, too old for the last refresh
    held = Held()
    w = t.World([], by_hand=True, worker=held)
    w.permit.set_explorer(True)
    w.step(35)
    held.run()
    w.step(-((w.host - t.T0) // (20 * t.MS)) % 5)
    held.jobs.clear()
    w.boxes = [t.BOX_AHEAD]
    w.step(5)
    w.override = front_unseen
    w.step(25)
    held.run()
    w.step(1, scans=False)
    assert w.permit.snapshot.scans_used < 6 and not (w.permit.snapshot.state[t_cell(w, 1.7, 0.0)] == OCCUPIED)
    assert w.ask(1) == (0.0, "occupied")


def t_cell(w, x, y):
    s = w.permit.snapshot
    return int((x - s.origin_x_m) // s.resolution_m), int((y - s.origin_y_m) // s.resolution_m)


def test_an_odometry_break_forgets_them():
    w = world([t.BOX_AHEAD], override=None)
    w.override = front_unseen
    w.boot = 2  # another frame: nothing kept holds in it
    w.step(45)
    assert w.permit._odom_run >= 1 and w.ask(1)[1] != "occupied"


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
    assert not b.core.unattended
    b.arbiter.lease, b.arbiter.lease_handoff = object(), "explore"
    b._explore_step(1)  # noqa: SLF001
    b._explore_step(2)  # noqa: SLF001
    assert not b.core.survey_advisory and b.scan_permit.calls == [True] and b.explore_unseen_shown is True
    assert b.core.unattended  # nobody presses an escape: the wheels' own word starts it away from a wall
    b.arbiter.lease, b.arbiter.lease_handoff = None, None
    b._explore_step(3)  # noqa: SLF001
    assert b.core.survey_advisory and b.scan_permit.calls == [True, False] and b.explore_unseen_shown is False
    assert not b.core.unattended


@pytest.mark.parametrize("how, offered", [("expired", True), ("gone", True), ("released", False), ("stopped", False)])
@pytest.mark.parametrize("advisory", [True, False])
def test_an_explorers_lease_that_only_ran_out_is_offered_to_it_again(advisory, how, offered):
    from forklift_core.safety.arbiter import Arbiter, ArbiterConfig

    tokens = iter(range(99))
    b = bridge(survey_advisory=advisory)
    a = b.arbiter = Arbiter(7, ArbiterConfig(lease_timeout_s=1.0), lambda: f"tok{next(tokens)}")
    a.connect("ex", 0.0)
    n = iter(range(1, 99))

    def ask(who, kind, now, **f):
        k = next(n)
        return a.handle(who, {"t": kind, "request_id": f"r{k}", "session_epoch": a.session_epoch, **f,
                              **({} if kind == "lease_request" else {"lease_id": a.lease.lease_id, "control_gen": a.control_gen})},
                        now)

    a.handoff = "explore"  # [자동 탐사]
    got = ask("ex", "lease_request", 0.0, handoff="explore")
    assert got["t"] == "ack", got
    b._explore_step(1)  # noqa: SLF001
    now = 0.1
    if how == "expired":
        now = a.config.lease_timeout_s + 0.5
        a._expire(now)  # noqa: SLF001
    elif how == "gone":
        a.disconnect("ex", now)
        a.connect("ex", now)
    elif how == "released":
        assert ask("ex", "lease_release", now)["t"] == "ack"
    else:
        a.stop(now, "stop:console")
    assert a.lease is None
    if how in ("expired", "gone"):
        a.mode = "PAUSED"  # as it leaves TELEOP
    b._explore_step(2)  # noqa: SLF001
    b._explore_step(3)  # noqa: SLF001
    got = ask("ex", "lease_request", now + 0.1, handoff="explore")
    assert (got["t"] == "ack") == offered, got
    if offered:  # and a page's plain request is still served once the reserve is over
        a._expire(now + 5.0)  # noqa: SLF001
        b._explore_step(4)  # noqa: SLF001
        a.connect("page", now + 5.0)
        assert ask("page", "lease_request", now + 5.0)["reason"] == "lease_reserved"
        assert ask("page", "lease_request", now + 20.0)["t"] == "ack" and a.lease_handoff is None
        assert ask("ex", "lease_request", now + 20.1, handoff="explore")["reason"] == "no_lease"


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


