"""docs/design/2026-12-22-c-relook-mission-path.md, stage 5b-1 (``real_c_relook``): a C observation not read -- or
read with its openings blocked in most frames as its registration's only refusal -- is observed once more from the same
stand by the loop itself, on the widened window about B's pallet centre (+-0.15 m / 15 deg); a read held for not a
pallet, two pallets, a second miss go to the person. Option off: as before."""

import dataclasses
import math

import numpy as np
import pytest
from test_real_loop_c_observe import _reads_with, c_ready
from test_real_loop_recognition import PID, ask, rig, status

from forklift_core.live import fork_trial as ft, recognition_worker as rw
from forklift_core.perception import blade_way as bw, bundled_decision as bd

ON = {"rig_kw": {"core_options": {"real_c_relook": True}}}


SEES = {"depth": True, "nearer": 0.0}  # what the made-up reads' depth shows: the pallet's face, this much nearer than B's read


def ahead_cells(surface_x_m=None, depth=True):
    """``blade_way.ahead_cells`` of a frame that sees the floor ahead, and a surface ``surface_x_m`` before base_link's origin
    across the forks' way; ``depth`` False: no depth in any pixel."""
    c = np.zeros((3, bw.AHEAD_X, bw.AHEAD_Y), np.uint16)
    c[1] = 10
    if depth:
        c[2] = 10
        if surface_x_m is not None and 0 <= surface_x_m < bw.AHEAD_X * bw.CELL_M:
            c[0, int(surface_x_m / bw.CELL_M)] = 10
    return c


@pytest.fixture(autouse=True)
def depth_ahead(monkeypatch):
    """The made-up reads carry the depth ahead a camera would give: the face where the rig's pallet stands."""
    monkeypatch.setitem(SEES, "depth", True)
    monkeypatch.setitem(SEES, "nearer", 0.0)
    made = rw.compute

    def compute(fz, *, read):
        def seeing(frames, *a):
            x = None
            if fz.handoff is not None:
                back = rw.inverse(rw.base_pose(fz.odom_rear, fz.rear_offset_m))
                x = rw.compose(back, tuple(rw.b_face_odom(fz)))[0] - SEES["nearer"]
            return [f if f.ahead is not None else dataclasses.replace(f, ahead=ahead_cells(x, SEES["depth"]))
                    for f in read(frames, *a)]
        return made(fz, read=seeing)
    monkeypatch.setattr(rw, "compute", compute)


def relook(r):
    return r.loop.real_status(r.now)["c_relook"]


def watched(**kw):
    """The rig with the C stage ready and the loop's records kept: ``r.got``."""
    r = rig(**kw)
    r.got = []
    r.loop.events = r.got.append
    c_ready(r)
    return r


def observed(r):
    """The C observations ended, in order: (observe_id, status) from the records."""
    return [(e["observe_id"], e["status"]) for e in r.got if e.get("t") == "recognition_observed" and e.get("stage") == "C"]


def asked(r):
    return [e for e in r.got if e.get("t") == "c_relook"]


def run(r, ticks=30):
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(ticks)


def test_option_off_a_c_not_read_stays_as_it_was():
    r = watched()
    r.reads.ahead = 1.75 + 0.13
    run(r)
    assert [st for _, st in observed(r)] == ["c_unresolved"] and relook(r) is None and not asked(r)


def test_a_c_off_bs_face_window_is_looked_at_again_on_the_centre_window_and_read():
    r = watched(**ON)
    r.reads.ahead = 1.75 + 0.13  # outside B's face window (0.10 m), inside the centre one (0.15 m)
    run(r)
    assert [st for _, st in observed(r)] == ["c_unresolved", "c_result"]
    first, again = asked(r)
    assert first["state"] == "observing" and first["status"] == "c_unresolved"
    assert again["state"] == "read" and again["observe_id"] == first["next_observe_id"]
    assert status(r)["observe"]["relook_asked"]
    (c,) = [c for c in status(r)["candidates"] if c["stage"] == "C"]
    assert c["registrable"], c


def test_a_second_miss_goes_to_the_person_with_one_look_only():
    r = watched(**ON)
    r.reads.ahead = 1.75 + 0.5
    run(r, 60)
    assert [st for _, st in observed(r)] == ["c_unresolved", "c_unresolved"]
    assert relook(r)["state"] == "person" and relook(r)["why"] == "relook_unbound"


def test_a_read_held_for_not_a_pallet_is_not_looked_at_again():
    from forklift_core.live import real_recognition as rr

    r = watched(**ON)
    fill = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("material_fill",), True, 1.75)
    r.loop.recognition.worker = rr.SyncWorker(read=lambda frames, *a: [bd.FrameRead((fill,)) for _ in frames])
    run(r)
    assert [st for _, st in observed(r)] == ["c_unresolved"]
    assert relook(r)["state"] == "person" and relook(r)["why"] == "c_unresolved"


@pytest.fixture
def shut_s(monkeypatch):
    """Something before the pallet is looked at again for one second here, not thirty."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_SHUT_S", 1.0)
    return 1.0


def shut_for(r):
    """How long the loop looked again at what is before the pallet, by its own rows."""
    return max((e["shut_s"] for e in asked(r) if e.get("shut")), default=None)


def test_openings_blocked_in_most_frames_with_no_move_to_make_stop_it(shut_s):
    """Plan 2026-12-23-c-near-read 4: looked at again from nearer; where the truck may not move, from the same stand for a
    while, then the person."""
    r = watched(**ON)
    blocked = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 1.75, blocked=True)
    _reads_with(r, lambda k: (blocked,))
    run(r, 120)
    assert {st for _, st in observed(r)} == {"c_result"} and shut_for(r) == pytest.approx(shut_s, abs=0.3)
    assert relook(r)["state"] == "person" and relook(r)["why"] == "opening_blocked"


def test_two_places_told_in_the_window_are_looked_at_again_before_the_person_is_called():
    """docs/validation/2026-12-29-made-looks.md: a foot before the pallet had one look tell two places, and the person was
    called at once. Two really standing there stay two, and the person has them then."""
    from forklift_core.live import real_recognition as rr

    r = watched(**ON)
    two = (bd.Entry(1.75, -0.06, 0.0, "confirmed_shape", (), True, 1.75),
           bd.Entry(1.75, 0.06, 0.0, "confirmed_shape", (), True, 1.75))
    r.loop.recognition.worker = rr.SyncWorker(read=lambda frames, *a: [bd.FrameRead(two) for _ in frames])
    run(r, 60)
    assert [st for _, st in observed(r)] == ["c_ambiguous"] * 2 and [e["state"] for e in asked(r)] == ["observing", "person"]


def test_two_places_told_once_and_one_at_the_next_look_is_read():
    r = watched(**ON)
    two = (bd.Entry(1.75, -0.06, 0.0, "confirmed_shape", (), True, 1.75), bd.Entry(1.75, 0.06, 0.0, "confirmed_shape", (), True, 1.75))
    one = (bd.Entry(1.75, 0.0, 0.0, "confirmed_shape", (), True, 1.75),)
    from forklift_core.live import real_recognition as rr

    looks = []

    def read(frames, *a):
        looks.append(1)
        return [bd.FrameRead(two if len(looks) == 1 else one) for _ in frames]

    r.loop.recognition.worker = rr.SyncWorker(read=read)
    run(r, 60)
    assert [st for _, st in observed(r)] == ["c_ambiguous", "c_result"] and relook(r)["state"] == "read"


def test_the_count_is_kept_per_b_registration_not_per_observation():
    r = watched(**ON)
    r.reads.ahead = 1.75 + 0.5
    run(r, 60)
    run(r, 60)  # the person asks again by hand: no second relook of this B
    assert [st for _, st in observed(r)] == ["c_unresolved"] * 3
    assert [e["state"] for e in asked(r)] == ["observing", "person", "person"]


def test_a_console_cannot_ask_for_the_relook_window():
    """Codex c-relook impl round 1 P1-1: the widened window is the loop's own, never a console field."""
    r = watched()
    r.reads.ahead = 1.75 + 0.13
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID, relook=True)
    r.tick(30)
    assert [st for _, st in observed(r)] == ["c_unresolved"] and not status(r)["observe"]["relook_asked"]


# --- 5b-2: the straight moves on the mission path (design 2.2-2.4, 3) ------------------------------------------------
RELOOK_ON = {"core_options": {"real_c_relook": True}}


def b_done(**kw):
    """A real B mission to its end and the handoff the loop publishes, with C ready to observe (the rig's 3 C frames,
    the layer grid) and the loop's records kept (``r.got``)."""
    from test_real_loop_b_mission import b_rig, b_submitted, ended, run_until
    from test_real_loop_c_observe import c_grid

    answer = kw.pop("b_answer", None)
    r = b_rig(rig_kw=kw.pop("rig_kw", RELOOK_ON), **kw)
    r.b_answer = answer
    r.got = []
    r.loop.events = r.got.append
    r.reg = b_submitted(r)
    run_until(r, lambda: ended(r))
    run_until(r, lambda: r.loop.recognition.handoff is not None)
    r.face0 = [float(v) for v in r.loop.recognition.handoff["b_face_base"]]
    r.loop.recognition.s.n_c = 3
    r.loop.c_grid = (c_grid(), 0.25)
    return r


def state_is(r, *names):
    return (r.loop.relook_last or {}).get("state") in names


def show(r, readable, x):
    """The camera at stand ``x`` m from B's: B's face where it is (``readable``), or nothing in the window."""
    f0 = r.face0
    r.reads.ahead, r.reads.side, r.reads.yaw = (f0[0] - x if readable else f0[0] + 0.5), f0[1], f0[2]


def relook_through(r, readable_at, limit=3000, on_tick=None):
    """The console's C at B's stand, then the loop alone: the rig's worker answers each move the loop shows, the camera
    reads at the stands where ``readable_at[k]`` (k moves made) -- until the relook reads or goes to the person."""
    from real_loop_rig import Path_, Plan

    planned, moved = set(), {0}
    show(r, readable_at[0], 0.0)
    c_at_stand(r, 2)
    for _ in range(limit):
        r.tick()
        rl = r.loop._relook  # noqa: SLF001
        if on_tick is not None:
            on_tick(r, rl)
        if rl is not None and rl.get("state") == "waiting" and rl["moves"] not in planned:
            planned.add(rl["moves"])
            x0 = float(r.loop.recognition.handoff["end_odom_rear"][0])
            p = Plan(approach_to=x0 + rl["step_m"])
            p.approach = Path_(x0, x0 + rl["step_m"], 1 if rl["step_m"] > 0 else -1)
            r.plan = p
        if rl is not None and rl.get("state") == "moved" and rl["moves"] not in moved:
            moved.add(rl["moves"])
            show(r, readable_at[rl["moves"]], sum(rl["steps"]))
        if state_is(r, "read", "person"):
            return r.loop.relook_last
    raise AssertionError(f"relook not ended: {r.loop.relook_last}")


def as_far_as_it_may(r, h, d):
    """``d`` m forward of the stand of the handoff ``h`` is where the rules end: there each holds, 6 mm on one does not."""
    from forklift_core.live import real_loop as rl_mod
    from forklift_core.planning import b_approach as ba
    from forklift_core.planning.geometry import Rectangle
    from forklift_core.localization.slam_pose import compose

    core, rec, b = r.core, r.loop.recognition, r.loop._relook["auth"]["b"]  # noqa: SLF001
    seen = r.loop._relook.get("seen")  # noqa: SLF001
    hull = core.b_hull({**b, "hull_odom": None if seen is None else seen["rect_odom"]})
    area = Rectangle(*b["area"])
    model = r.loop._b_stop_model()  # noqa: SLF001
    kappa = model.pop("kappa_max_inv_m")
    s = ba.stop_way(speed_mps=0.12, **model)
    x, y, yaw = compose(tuple(core._applied_now()), tuple(h["end_odom_rear"]))  # noqa: SLF001
    fp = core.geometry.unloaded_footprint

    def holds(f):
        at = [(x + f * math.cos(yaw), y + f * math.sin(yaw), yaw)]
        return (h["b_face_base"][0] - rec.s.camera_xy[0] - f >= rl_mod.RELOOK_LENS_M - 1e-9
                and ba.fork_clearance(at[0], fp, hull) >= b["bounds"]["stop_error_m"] + core.B_FORK_MARGIN_M
                and ba.stop_shape_clear(at, fp, hull, s, kappa) and ba.stop_shape_inside(at, fp, area, s, kappa))
    assert holds(d), (d, s, kappa)
    return not holds(d + 0.006)


def test_a_c_not_read_at_bs_stand_is_looked_at_again_then_after_one_move_and_registers():
    """Design 3, first case: nothing read at the first stand, nor once more there; the loop shows the move, stands
    5 s, rearms B's own clean latch, submits a straight forward on the B record -- in one move as far as the lens' place
    and the stop's shape let it (plan 2026-12-23-c-near-read 3) --, the new handoff is made there and the C after it
    reads; the person registers that C."""
    r = b_done()
    h = dict(r.loop.recognition.handoff)
    end = relook_through(r, [False, True])
    assert end["state"] == "read" and end["moves"] == 1, end
    assert as_far_as_it_may(r, h, end["steps"][0]) and end["steps"][0] > 0.03, end
    assert [e["state"] for e in asked(r)] == ["observing", "waiting", "submitted", "moved", "observing", "read"]
    waiting = next(e for e in asked(r) if e["state"] == "waiting")
    assert waiting["wait_s"] == 5.0
    (c,) = [c for c in status(r)["candidates"] if c["stage"] == "C"]
    assert c["registrable"], c
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and reply["stage"] == "C" and reply["parent_serial"] == r.reg["register_serial"]


def _late(r, ms=300):
    """One tick started so late that the board let go of the drive meanwhile."""
    step, r.step_ns = r.step_ns, ms * 1_000_000
    r.tick()
    r.step_ns = step


def _late_in_its_move(proven, then=lambda r: None):
    """A late start in the relook's move once its first drive is ``proven`` (or not yet)."""
    from forklift_core.live import real_autonomy as ra

    done = []

    def on_tick(r, rl):
        fd = r.loop._first_drive  # noqa: SLF001
        if done or rl is None or rl.get("state") != "moving" or fd is None or fd["mission_id"] != rl["mission_id"] \
                or bool(fd["proven"]) != proven:
            return
        _late(r)
        done.append(r.permit.state == ra.REARMING)
        r.loop._evidence_after = lambda ns: r.now > ns + 300_000_000  # noqa: SLF001 -- a SLAM's reply; the rig has none
        then(r)
    return done, on_tick


def test_a_late_tick_in_its_move_stands_the_truck_and_the_move_goes_on():
    """The mock day of 2026-12-25 on another machine: one send check of more than 5 ms (``evidence_slow``) in the move
    to read ended it and called the person; every other drive of the job arms anew and goes on."""
    r = b_done()
    done, on_tick = _late_in_its_move(True)
    end = relook_through(r, [False, True], on_tick=on_tick)
    assert done == [True]
    assert end["state"] == "read" and end["moves"] == 1, end


def test_a_late_tick_before_its_first_drive_is_proven_starts_the_move_again():
    r = b_done()
    done, on_tick = _late_in_its_move(False)
    end = relook_through(r, [False, True], on_tick=on_tick)
    assert done == [True] and end["state"] == "read" and end["moves"] == 1, end


def test_the_lease_gone_while_it_stands_for_the_late_tick_ends_it():
    """Design 2026-12-22 2.2: the relook's move ends with its lease, never waited for."""
    r = b_done()
    done, on_tick = _late_in_its_move(True, lambda r: setattr(r.arbiter, "lease", None))
    end = relook_through(r, [False, True], on_tick=on_tick)
    assert done == [True] and end["state"] == "person", end


def b_yaw_off(r, deg):
    """The pallet truly turned ``deg`` from what B read, about its centre: every later C read sees it so."""
    import math

    from forklift_core.perception import bundled_decision as bd

    depth = 0.30  # b_rig's bundled shape (0.30 x 0.42 m)
    f0 = list(r.face0)
    c = bd.pallet_centre(tuple(f0), depth)
    yaw = f0[2] + math.radians(deg)
    r.face0 = [c[0] - math.cos(yaw) * depth / 2, c[1] - math.sin(yaw) * depth / 2, yaw]


@pytest.mark.parametrize("deg", [11.0, -11.0])
def test_a_b_eleven_degrees_off_is_read_by_the_loops_own_look(deg):
    """The plan's stage 5 criterion, B 11 degrees off: the console's C (its usual window) does not read it, the loop's own
    look at the same stand (15 degrees about B's pallet centre) does, without a move."""
    r = b_done()
    b_yaw_off(r, deg)
    end = relook_through(r, [True])
    assert end["state"] == "read" and end["moves"] == 0, end
    assert [e["state"] for e in asked(r)] == ["observing", "read"]


def test_a_b_eleven_degrees_off_and_unread_at_first_is_read_after_one_move():
    r = b_done()
    b_yaw_off(r, 11.0)
    end = relook_through(r, [False, True])
    assert end["state"] == "read" and end["moves"] == 1, end


def test_a_stand_already_as_near_as_the_lens_should_be_backs_once(monkeypatch):
    """Plan 2026-12-23-c-near-read 3: the lens is at its place and nothing is read: 0.10 m back, once; then the person."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    end = relook_through(r, [False, False])
    assert end["state"] == "person" and end["why"] == "relook_spent" and end["steps"] == [pytest.approx(-0.10)], end


def test_a_move_the_hull_ends_short_of_the_lens_place_goes_on_only_with_room(monkeypatch):
    """Nothing is read anywhere: the first move goes to where the outline of B's read ends it. No room is left there: two looks
    more from that stand, 0.10 m back and one more look, and only then the person (lead 2026-12-25; the truck's 0.72 m)."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.30)
    r = b_done()
    h = dict(r.loop.recognition.handoff)
    end = relook_through(r, [False, False, False])
    assert end["state"] == "person" and end["moves"] == 2 and end["why"] == "relook_spent", end
    assert end["steps"][1] == pytest.approx(-0.10) and end["looks"] == 3, end
    assert [e["state"] for e in asked(r)] == ["observing", "waiting", "submitted", "moved", "observing", "observing", "observing",
                                              "waiting", "submitted", "moved", "observing", "person"]
    assert as_far_as_it_may(r, h, end["steps"][0]), end


@pytest.mark.parametrize("read_at", [2, 3, "back"])
def test_a_pallet_read_at_a_later_look_from_the_nearest_stand_or_a_step_back_calls_nobody(monkeypatch, read_at):
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.30)
    r = b_done()

    def later(r, rl):
        if rl is not None and rl["moves"] == 1 and rl["looks"] == read_at:
            show(r, True, sum(rl["steps"]))
    end = relook_through(r, [False, False, True], on_tick=later)
    assert end["state"] == "read" and end["moves"] == (2 if read_at == "back" else 1), end


def test_openings_seen_blocked_by_a_later_look_there_call_the_person_after_a_while(monkeypatch, shut_s):
    """As near as the outline lets it already: looked at again from there, then the person, with no step back."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.30)
    r = b_done()

    said = []

    def then(r, rl):
        if rl is not None and rl["moves"] == 1 and rl["looks"] == 2 and not said:
            said.append(1)
            says(r, BLOCKED)
            show(r, True, sum(rl["steps"]))
    end = relook_through(r, [False, False, True], on_tick=then)
    assert end["state"] == "person" and end["why"] == "opening_blocked" and end["moves"] == 1, end
    assert end["looks"] > 3 and shut_for(r) == pytest.approx(shut_s, abs=0.3)


def test_after_the_step_back_it_goes_forward_no_more():
    from forklift_core.live.real_loop import RealLoop

    assert [RealLoop._relook_may_go_on({"moves": len(s), "steps": s}) for s in ([], [0.1], [0.1, 0.1], [-0.1])] \
        == [True, True, False, False]


def test_a_forward_move_too_short_to_help_is_not_made(monkeypatch):
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.30)
    monkeypatch.setattr(rl_mod, "RELOOK_LEAST_M", 0.30)
    end = relook_through(b_done(), [False, False])
    assert end["state"] == "person" and end["steps"] == [pytest.approx(-0.10)] and end["why"] == "relook_spent", end




def test_a_stop_while_it_waits_cancels_the_move_and_a_rearm_does_not_bring_it_back():
    def stop_once(r, rl):
        if rl is not None and rl.get("state") == "waiting" and not getattr(r, "stopped_", False):
            r.stopped_ = True
            ok, _ = ask(r, "stop")
            assert ok["t"] == "ack", ok

    r = b_done()
    end = relook_through(r, [False, True], on_tick=stop_once)
    assert end["state"] == "person" and end["why"] == "stopped", end
    assert end["moves"] == 0 and r.core.commands.status != "running"


def test_a_console_disarm_while_it_waits_takes_the_record():
    def disarm_once(r, rl):
        if rl is not None and rl.get("state") == "waiting" and not getattr(r, "disarmed_", False):
            r.disarmed_ = True
            ask(r, "disarm")

    r = b_done()
    end = relook_through(r, [False, True], on_tick=disarm_once)
    assert end["state"] == "person" and end["why"] == "disarm", end
    assert r.loop._relook["auth"] is None  # noqa: SLF001


def test_a_persons_observation_while_it_waits_cancels_the_move():
    def look_once(r, rl):
        if rl is not None and rl.get("state") == "waiting" and not getattr(r, "looked_", False):
            r.looked_ = True
            reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
            assert reply["t"] == "ack", reply

    r = b_done()
    end = relook_through(r, [False, True], on_tick=look_once)
    assert end["state"] == "person" and end["why"] == "observed_again", end


def test_a_move_the_plan_refuses_ends_with_the_person_and_nothing_moves():
    from real_loop_rig import Path_

    def blocked(r, rl):
        if rl is not None and rl.get("state") == "submitted":
            r.plan.approach = Path_(0.0, 0.0, -1, status="straight_collision")
            r.plan.status = "approach:straight_collision"

    r = b_done()
    end = relook_through(r, [False, True], on_tick=blocked)
    assert end["state"] == "person" and end["why"].startswith("move_ended:"), end


def test_a_b_without_the_option_binds_no_relook():
    r = b_done(rig_kw={})
    assert r.loop._relook is None  # noqa: SLF001
    show(r, False, 0.0)
    c_at_stand(r, 400)
    assert r.loop.relook_last is None and r.core.commands.status != "running"


def c_at_stand(r, ticks):
    """The console's C at the stand, then ``ticks`` ticks."""
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(ticks)


# --- Codex c-relook impl round 1 ---------------------------------------------------------------------------------------
def test_a_persons_observation_in_the_cycle_the_move_falls_due_comes_first():
    """P1-1: the rearm and the submit wait for the cycle's console requests -- the person's C taken in that very cycle
    cancels the move, nothing rearmed or submitted."""
    def due_with_a_look(r, rl):
        if rl is not None and rl.get("state") == "waiting" and not getattr(r, "looked_", False):
            r.looked_ = True
            rl["since_ns"] -= int(10e9)  # the 5 s over in the next cycle
            r.say("recognize", stage="C", pallet_id=PID)

    r = b_done()
    end = relook_through(r, [False, True], on_tick=due_with_a_look)
    assert end["state"] == "person" and end["why"] == "observed_again", end
    assert r.arbiter.mode == "STOPPED" and not [e for e in asked(r) if e["state"] == "submitted"]


def test_the_stand_lost_before_the_first_drive_ends_the_move_before_it_moves():
    """P1-2: the handoff the move was submitted from gone before its first byte -- the gate refuses, nothing moves."""
    def drop_stand(r, rl):
        if rl is not None and rl.get("state") == "moving" and not getattr(r, "dropped_", False):
            r.dropped_ = True
            r.x0_ = float(r.loop.odom_pose[0])
            r.loop.recognition.invalidate_handoff("test")

    r = b_done()
    end = relook_through(r, [False, True], on_tick=drop_stand)
    assert end["state"] == "person" and end["why"].startswith("move_ended:"), end
    assert abs(float(r.loop.odom_pose[0]) - r.x0_) < 0.005


def test_a_camera_lost_while_it_waits_goes_to_the_person():
    """P1-3: the camera the C was observed with is checked before the submit (and again at the gate)."""
    def lose_camera(r, rl):
        if rl is not None and rl.get("state") == "waiting":
            r.ring.valid = False

    r = b_done()
    end = relook_through(r, [False, True], on_tick=lose_camera)
    assert end["state"] == "person" and end["why"] == "camera_changed", end
    assert r.arbiter.mode == "STOPPED"


def test_a_camera_lost_after_the_submit_refuses_the_first_drive():
    def lose_camera(r, rl):
        if rl is not None and rl.get("state") == "moving" and not getattr(r, "lost_", False):
            r.lost_ = True
            r.x0_ = float(r.loop.odom_pose[0])
            r.ring.valid = False

    r = b_done()
    end = relook_through(r, [False, True], on_tick=lose_camera)
    assert end["state"] == "person" and end["why"].startswith("move_ended:"), end
    assert abs(float(r.loop.odom_pose[0]) - r.x0_) < 0.005


def test_a_lease_gone_when_the_move_falls_due_rearms_nothing():
    """P2-1: the lease is judged live before B's latch is rearmed."""
    def lease_gone(r, rl):
        if rl is not None and rl.get("state") == "waiting":
            r.loop._lease_valid = lambda ns: False  # noqa: SLF001

    r = b_done()
    end = relook_through(r, [False, True], on_tick=lease_gone)
    assert end["state"] == "person" and end["why"] == "lease_lost", end
    assert r.arbiter.mode == "STOPPED"


def test_a_b_confirmed_without_the_relook_scope_binds_no_relook():
    """P2-2: the relook moves are part of what the operator confirms; a B confirmation without them binds none."""
    from test_real_loop_b_mission import b_rig, confirm, ended, run_until
    from test_real_loop_recognition import b_registered, submit_

    r = b_rig(rig_kw=RELOOK_ON)
    reg = b_registered(r)
    assert r.loop.real_status(r.now)["b_confirm"]["relook"] is True
    confirm(r, reg, relook=False)
    reply = submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])
    assert reply["t"] == "ack", reply
    run_until(r, lambda: ended(r))
    assert r.loop._relook is None  # noqa: SLF001


# --- Codex c-relook impl round 2 ---------------------------------------------------------------------------------------
def test_an_operators_b_without_the_relook_scope_drops_an_earlier_relook():
    """P1-1: an earlier B's relook record does not outlive a later B the operator confirmed without the moves."""
    from test_real_loop_b_mission import confirm
    from test_real_loop_recognition import b_registered, submit_

    r = b_rig_on()
    reg = b_registered(r)
    confirm(r, reg, relook=False)
    r.loop._relook = {"state": "bound", "stale": True}  # noqa: SLF001 -- what an earlier B left
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["t"] == "ack"
    for _ in range(5):
        r.tick()
    assert r.loop._relook is None  # noqa: SLF001


def test_a_persons_submit_refused_while_the_move_waits_still_ends_it():
    """P2-1: a person's submit in any cycle of the 5 s -- here after the person's own rearm, one the preparation refuses
    (no start confirmation) -- hands the relook over."""
    def submit_while_waiting(r, rl):
        if rl is None or rl.get("state") != "waiting" or getattr(r, "asked_", 0) >= 2:
            return
        r.asked_ = getattr(r, "asked_", 0) + 1
        if r.asked_ == 1:
            r.say("rearm")
        else:
            r.rid_ = r.say("mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=r.core.targets.revision,
                  register_serial=r.reg["register_serial"])

    r = b_done()
    end = relook_through(r, [False, True], on_tick=submit_while_waiting)
    assert end["state"] == "person" and end["why"] == "mission_submitted", end
    assert not [e for e in asked(r) if e["state"] == "submitted"]
    assert [m for m in r.console_out if m.get("request_id") == r.rid_][0]["t"] == "reject"  # refused, yet it counts


def b_rig_on():
    from test_real_loop_b_mission import b_rig

    return b_rig(rig_kw=RELOOK_ON)


# --- Codex c-relook impl round 3 ---------------------------------------------------------------------------------------
def test_its_own_look_ended_without_the_stand_goes_to_the_person():
    """P2-1: the stand (handoff) gone while the vehicle's own look runs -- the record goes to the person, the card with it."""
    def drop_stand(r, rl):
        if state_is(r, "observing") and not getattr(r, "dropped_", False):
            r.dropped_ = True
            r.loop.recognition.invalidate_handoff("test")

    r = b_done()
    end = relook_through(r, [False, True], on_tick=drop_stand)
    assert end["state"] == "person" and end["why"] == "handoff_gone", end


def test_the_handoffs_record_row_is_told_by_its_kind():
    """The operating HIL of the relook (2026-12-22): the handoff's own ``t`` (the mission's end) took the row's kind, so
    the run record had no ``b_handoff`` row."""
    r = b_done()
    (row,) = [e for e in r.got if e.get("t") == "b_handoff"]
    assert row["ended_s"] == r.loop.recognition.handoff["t"] and row["b_register_serial"] == r.reg["register_serial"]


@pytest.mark.parametrize("late_s, state", [(0.1, "read"), (40.0, "person")])
def test_a_move_asked_while_the_map_is_late_is_asked_again_for_a_while(monkeypatch, late_s, state):
    """UBAI 2026-12-23: one obstacle map late at the very tick of the submit (``not_ready:wait:layer_overdue``) and the
    relook was the person's. A wait passes by itself: the move is asked again, for as long as a handoff is waited for."""
    from forklift_core.live import real_autonomy as ra

    r, first, real = b_done(), [], ra.auto_ready_refusal

    def late(now_ns, stage, *a, **kw):
        if stage == "submit" and (first or (r.loop._relook or {}).get("state") == "submitted"):  # noqa: SLF001
            first.append(int(now_ns))
            if now_ns - first[0] < late_s * 1e9:
                return "wait:layer_overdue"
        return real(now_ns, stage, *a, **kw)

    monkeypatch.setattr(ra, "auto_ready_refusal", late)
    end = relook_through(r, [False, True], limit=5000)
    assert first and end["state"] == state, end
    assert len([e for e in asked(r) if e["state"] == "submitted"]) == 1  # one move, however often it was asked
    if state == "person":
        assert end["why"] == "submit:not_ready:wait:layer_overdue" and end["moves"] == 0
        assert first[-1] - first[0] > 29e9


def test_a_move_is_not_asked_again_past_its_time():
    """Codex PR late-tick round 1: the time was judged as the refusal came back, not as the move was asked again."""
    r = b_done()

    def on_tick(r_, rl):
        if rl is not None and rl.get("state") == "waiting":
            rl.setdefault("asked_ns", int(r_.loop.clock()) - int(31e9))

    end = relook_through(r, [False, True], on_tick=on_tick)
    assert end["state"] == "person" and end["why"] == "submit:not_ready:wait" and end["moves"] == 0, end
    assert not [e for e in asked(r) if e["state"] == "submitted"]


@pytest.mark.parametrize("warnings, followed", [(["other_pallet_close"], False), ([], True)])
def test_a_relooks_move_hands_over_as_its_b_did(warnings, followed):
    """Codex PR 1110 round 3: the move's own plan never passes "close beside": after a B held all the way, its handoff
    put the pallet in the odometry by a correction that B had not driven on."""
    r = b_done(rig_kw={"core_options": {"real_c_relook": True, "known_approach_late_hold": True}},
               b_answer={"warnings": warnings})
    assert r.loop._b_followed == (r.reg["register_serial"], followed)  # noqa: SLF001
    r.b_answer = None
    handed = len([e for e in r.got if e.get("t") == "b_handoff"])
    end = relook_through(r, [False, True])
    assert end["state"] == "read" and end["moves"] == 1, end
    assert len([e for e in r.got if e.get("t") == "b_handoff"]) == handed + 1  # the move's own
    assert r.loop._b_followed == (r.reg["register_serial"], followed)  # noqa: SLF001


def test_the_relooks_move_is_sent_by_the_stops_own_shape_and_b_by_its_number():
    """Plan 2026-12-23-c-near-read 2: a hull beside the truck that no stop reaches, though one straight ahead is as near."""
    from forklift_core.planning import b_approach as ba

    r, seen = b_done(), []

    def driving(r_, rl):
        loop = r_.loop
        if seen or rl is None or rl.get("state") != "moving" or loop.frozen is None or loop._rear_now is None:  # noqa: SLF001
            return
        model, fp = loop._b_stop_model(), r_.core.geometry.unloaded_footprint  # noqa: SLF001
        one = ba.sweep_reach(fp, speed_mps=0.12, **model)
        kappa = model.pop("kappa_max_inv_m")
        s = ba.stop_way(speed_mps=0.12, **model)
        shape = (fp.front_m + s) * math.sin(s * kappa)  # what the front corner swings sideways
        assert shape + 0.01 < one, (shape, one, kappa)
        x, y, yaw = loop._rear_now  # noqa: SLF001
        kept = dict(loop.frozen.b)
        for gap in (shape + 0.005, 0.005):
            aside = fp.half_width_m + gap + 0.25
            hull = (x + math.cos(yaw) - aside * math.sin(yaw), y + math.sin(yaw) + aside * math.cos(yaw), 2.0, 0.5, yaw)
            loop.frozen.b.update(hull=hull, hull_odom=None, area=(x, y, 9.0, 9.0, yaw))
            by_shape = loop._b_sweep_at(0.12)  # noqa: SLF001
            del loop.frozen.b["relook_m"]
            seen.append((by_shape, loop._b_sweep_at(0.12)))  # noqa: SLF001
            loop.frozen.b.clear()
            loop.frozen.b.update(kept)

    relook_through(r, [False, True], on_tick=driving)
    assert seen == [(None, "b_sweep_bound"), ("b_sweep_bound", "b_sweep_bound")]


# --- sure of the place before the openings (docs/plans/2026-12-23-c-near-read.md 3, 4) --------------------------------
def says(r, *by_moves):
    """What the camera says of B's face after k moves: (reasons, blocked, frames of the three that show it)."""
    from forklift_core.live import real_recognition as rr

    def read(frames, spec, stage, params, through):
        reasons, blocked, shown = by_moves[min((r.loop._relook or {}).get("moves", 0), len(by_moves) - 1)]  # noqa: SLF001
        e = bd.Entry(r.reads.ahead, r.reads.side, r.reads.yaw, "unconfirmed" if reasons else "confirmed_shape", reasons,
                     True, r.reads.ahead, blocked=blocked)
        return [bd.FrameRead((e,) if k < shown else ()) for k in range(len(frames))]

    r.loop.recognition.worker = rr.SyncWorker(read=read)


SURE, UNSEEN = ((), False, 3), (("opening_unobserved",), False, 3)
FEW, BLOCKED = ((), False, 1), (("opening_blocked",), True, 3)


def test_a_place_read_in_few_frames_is_read_again_from_near():
    r = b_done()
    says(r, FEW, SURE)
    end = relook_through(r, [True, True])
    assert end["state"] == "read" and end["moves"] == 1 and end["steps"][0] > 0.03, end
    assert [e["state"] for e in asked(r)] == ["waiting", "submitted", "moved", "observing", "read"]
    assert asked(r)[0]["look_for"] == "place"


def test_openings_not_seen_from_afar_are_looked_at_from_near_and_never_stop_it():
    r = b_done()
    says(r, UNSEEN, UNSEEN)
    end = relook_through(r, [True, True, True])
    assert end["state"] == "read" and end["moves"] == 1 and end["unsure"] == "openings", end
    (c,) = [c for c in status(r)["candidates"] if c["stage"] == "C"]
    assert c["registrable"] and "openings_unseen" in c["flags"] and c["confidence"] == "high", c


def test_openings_seen_blocked_from_near_stop_it(shut_s):
    r = b_done()
    says(r, BLOCKED, BLOCKED)
    end = relook_through(r, [True, True, True])
    assert end["state"] == "person" and end["why"] == "opening_blocked" and end["moves"] == 1, end


def test_a_sure_place_b_did_not_see_through_is_read_at_once():
    r = b_done()
    says(r, (("b_openings_unverified",), False, 3))
    show(r, True, 0.0)
    c_at_stand(r, 30)
    (c,) = [c for c in status(r)["candidates"] if c["stage"] == "C"]
    assert c["registrable"] and c["confidence"] == "high" and not asked(r), (c, asked(r))


def test_an_unsure_read_that_cannot_go_nearer_is_the_persons_to_register(monkeypatch):
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    says(r, FEW)
    end = relook_through(r, [True])
    assert end["state"] == "read" and end["moves"] == 0 and end["unsure"] == "place", end


def test_the_way_is_judged_by_what_this_stand_saw_or_by_bs_read_when_it_saw_nothing(monkeypatch):
    """Plan 3: B's range rectangle stands 0.2 m and more before the face. A read of this very stand, even of a few frames,
    says where the pallet is within ``RELOOK_FALSE_M``; with none, B's own does (lead 2026-12-25): the lens comes to its
    place either way, and B's rectangle would have ended it before."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.60)
    steps = {}
    for name, said, readable in (("nothing", SURE, False), ("few", FEW, True), ("range", SURE, False)):
        r = b_done()
        if name == "range":
            r.loop._relook_far_read = lambda: None
        says(r, said, SURE)
        h = dict(r.loop.recognition.handoff)
        steps[name] = relook_through(r, [readable, True])["steps"][0]
        lens = h["b_face_base"][0] - r.loop.recognition.s.camera_xy[0]
    assert steps["nothing"] == steps["few"] == pytest.approx(lens - 0.60, abs=0.006), (steps, lens)
    assert steps["range"] < steps["nothing"] - 0.05, steps


@pytest.mark.parametrize("along, aside", [(-0.12, 0.12), (-0.12, -0.12), (0.12, 0.12)])
def test_a_far_read_twelve_centimetres_wrong_leaves_every_move_off_the_pallet(monkeypatch, along, aside):
    """The lead, 2026-12-25: past the 0.10 m the outline is given. ``along`` negative: the pallet is nearer than read."""
    r = b_done()
    h = dict(r.loop.recognition.handoff)
    core, rec = r.core, r.loop.recognition
    end = relook_through(r, [False] * 4)
    assert end["steps"][0] > 0 and end["steps"][-1] < 0 and end["why"] == "relook_spent", end
    x, y, yaw = h["end_odom_rear"]
    fx, fy, fyaw = h["b_face_odom"]
    fx, fy = fx + along * math.cos(fyaw) - aside * math.sin(fyaw), fy + along * math.sin(fyaw) + aside * math.cos(fyaw)
    tip = float(core.geometry.axle_to_fork_tip_m)
    nearest = min((fx - x) * math.cos(yaw) + (fy - y) * math.sin(yaw) - tip - sum(end["steps"][:k + 1])
                  for k in range(len(end["steps"])))
    lens_to_tip = tip - float(rec.s.rear_offset_m) - float(rec.s.camera_xy[0])
    assert nearest >= 0.68 - lens_to_tip + min(along, 0.0) - 0.01, (nearest, lens_to_tip)  # the truck: 0.186 m
    assert nearest > 0.10, nearest


def test_without_the_option_a_c_is_decided_as_before():
    r = b_done(rig_kw={"core_options": {}})
    says(r, (("b_openings_unverified",), False, 3))
    show(r, True, 0.0)
    c_at_stand(r, 30)
    (c,) = [c for c in status(r)["candidates"] if c["stage"] == "C"]
    assert "c_unconfirmed" in c["flags"] and c["confidence"] == "low" and not asked(r)


# --- Codex cnr impl round 1 -------------------------------------------------------------------------------------------
def test_another_pallet_seen_too_keeps_bs_range(monkeypatch):
    """P1-1: two votes behind B's face and one before it: which of them is the pallet is not known, and the nearer one is
    past the 0.10 m the chosen read is given."""
    from forklift_core.live import real_loop as rl_mod, real_recognition as rr

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.60)
    r = b_done()

    def read(frames, *a):
        far, near = (bd.Entry(r.reads.ahead + d, r.reads.side, r.reads.yaw, "confirmed_shape", (), True, r.reads.ahead + d)
                     for d in (0.05, -0.05))
        return [bd.FrameRead({0: (far,), 1: (far,), 2: (near,)}.get(k, ())) for k in range(len(frames))]

    st = r.loop.recognition.s
    st.n_c, st.decision = 15, {**st.decision, "n_c_frames": 15}
    r.loop.recognition.worker = rr.SyncWorker(read=read)
    seen = []

    def watch(r_, rl):
        if rl is not None and rl.get("state") == "waiting" and not seen:
            seen.append((rl["seen"], r_.loop.recognition.observe, rl["step_m"]))
            r_.loop.recognition.worker = rr.SyncWorker(read=lambda frames, *a: [bd.FrameRead(()) for _ in frames])

    relook_through(r, [True, False, False, False], on_tick=watch)
    ((kept, o, step),) = seen
    assert kept is None and o["look_for"] == "place", o
    assert step == pytest.approx(0.1497, abs=0.006)  # by B's range rectangle: B's read would be one of the two
    assert r.loop._relook["two_seen"] is True and r.loop._relook["seen"] is None  # nor at the next stand, that saw nothing


def test_two_pallets_in_one_frame_and_nothing_in_the_others_keeps_bs_range(monkeypatch):
    """Codex 2026-12-25: no candidate comes of it, but which of the two is the pallet is not known."""
    from forklift_core.live import real_loop as rl_mod, real_recognition as rr

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.60)
    steps = {}
    for frames_with_two in (0, 1):
        r = b_done()
        two = tuple(bd.Entry(r.reads.ahead + d, r.reads.side, r.reads.yaw, "confirmed_shape", (), True, r.reads.ahead + d)
                    for d in (0.08, -0.08))
        st = r.loop.recognition.s
        st.n_c, st.decision = 15, {**st.decision, "n_c_frames": 15}
        r.loop.recognition.worker = rr.SyncWorker(
            read=lambda frames, *a, two=two, n=frames_with_two: [bd.FrameRead(two if k < n else ()) for k in range(len(frames))])
        end = relook_through(r, [None, None, None])
        steps[frames_with_two] = end["steps"][0]
    assert steps[1] < steps[0] - 0.03, steps


def test_a_place_on_the_map_no_camera_has_read_is_kept_off_as_a_far_read_is():
    """The lead, 2026-12-25: the operating run's one press has the place a person put on the map and no far read."""
    r = b_done()
    rect = r.loop._relook_far_read()["rect_odom"]
    r.loop.recognition.handoff["from_map"] = True
    assert r.loop._relook_far_read()["rect_odom"] == rect


@pytest.mark.parametrize("nearer", [0.12, 0.25, 0.35])
def test_a_pallet_nearer_than_its_place_is_never_reached_unread(nearer):
    """The lead, 2026-12-25: nothing read, the pallet nearer than it was put: the tips keep 0.15 m to the nearest surface."""
    r = b_done()
    h, core, rec = dict(r.loop.recognition.handoff), r.core, r.loop.recognition
    SEES["nearer"] = nearer
    end = relook_through(r, [False] * 4)
    tip = float(core.geometry.axle_to_fork_tip_m) - float(rec.s.rear_offset_m)
    gone = [sum(end["steps"][:k + 1]) for k in range(len(end["steps"]))]
    stood = h["b_face_base"][0] - nearer - tip  # 0.35 m nearer this rig's stand has less than that already: no nearer
    left = stood - max([0.0, *gone])
    assert end["state"] == "person" and left >= min(stood, 0.15) - 0.012 and left > 0.10, (left, end)


def test_without_depth_ahead_it_goes_no_nearer_and_looks_twice_more():
    r = b_done()
    SEES["depth"] = False
    end = relook_through(r, [False] * 4)
    assert end["state"] == "person" and end["why"] == "ahead_unseen" and end["steps"] == [] and end["looks"] == 2, end


def test_depth_that_comes_back_at_a_later_look_lets_it_go_on():
    r = b_done()
    SEES["depth"] = False

    def back(r_, rl):
        if rl is not None and rl["looks"] == 2:
            SEES["depth"] = True
    end = relook_through(r, [False] * 4, on_tick=back)
    assert end["steps"] and end["steps"][0] > 0, end


def test_depth_gone_at_the_nearest_stand_lets_it_go_back_no_more_than_on():
    """Codex: the step back had not asked for the depth."""
    r = b_done()

    def gone(r_, rl):
        if rl is not None and rl["moves"] >= 1:
            SEES["depth"] = False
    end = relook_through(r, [False] * 5, on_tick=gone)
    assert end["state"] == "person" and end["why"] == "ahead_unseen" and len(end["steps"]) == 1 and end["steps"][0] > 0, end


def test_something_low_in_the_blades_way_keeps_it_standing(shut_s):
    """P1-2: what the look itself saw at the blades' height on the way there, whether or not it read the pallet."""
    import numpy as np

    for said in (FEW, ((), False, 0)):
        r = b_done()
        says(r, said)
        inner = r.loop.recognition.worker._read  # noqa: SLF001
        tip = r.core.geometry.axle_to_fork_tip_m - r.loop.rear_offset_m if r.loop.rear_offset_m is not None else \
            r.core.geometry.axle_to_fork_tip_m - r.loop.recognition.s.rear_offset_m
        at = (r.loop.recognition.s.fork_blades or BLADES)[0][0]
        box = np.array([(tip + 0.06 + 0.001 * i, at + 0.001 * j) for i in range(8) for j in range(8)])
        r.loop.recognition.s.fork_blades = r.loop.recognition.s.fork_blades or BLADES

        def read(frames, *a, inner=inner, box=box):
            return [bd.FrameRead(f.entries, low=box) for f in inner(frames, *a)]

        r.loop.recognition.worker._read = read  # noqa: SLF001
        end = relook_through(r, [True])
        assert end["state"] == "person" and end["moves"] == 0 and end["why"] == "blade_way_blocked", (said, end)


BLADES = ((0.095, 0.05), (-0.095, 0.05))


def test_a_candidate_the_register_refuses_moves_nothing(monkeypatch):
    """P1-3: few votes and a fork fit that is not ready: the person's, as before."""
    r = b_done()
    says(r, FEW, SURE)
    monkeypatch.setattr(r.loop.recognition, "c_why", lambda cand, res, view: "fork_fit_not_ready")
    end = relook_through(r, [True])
    assert end["state"] == "person" and end["moves"] == 0 and end["why"] == "c_register_refused", end


def test_the_outline_seen_moves_with_the_trucks_own_correction(monkeypatch):
    """P1-4: the outline is where the camera saw it from the wheels. A correction that changes after the submit moves the
    truck and the outline in the map alike: the room between them is the same at the plan, the adoption and the send."""
    from forklift_core.localization.slam_pose import compose

    r = b_done()
    says(r, FEW, SURE)
    got = {}

    def moving(r_, rl):
        loop = r_.loop
        if got or rl is None or rl.get("state") != "moving" or loop.frozen is None or loop._rear_now is None:  # noqa: SLF001
            return
        b, applied = loop.frozen.b, tuple(r_.core._applied_now())  # noqa: SLF001
        assert tuple(b["hull_odom"]) == tuple(rl["seen"]["rect_odom"])
        for shift in ((0.0, 0.0, 0.0), (0.10, -0.04, 0.03)):
            monkeypatch.setattr(r_.core, "_applied_now", lambda shift=shift: compose(shift, applied))
            hull = r_.core.b_hull(b)
            x, y, yaw = compose(compose(shift, applied), tuple(r_.loop.odom_pose))
            dx, dy = hull.x_m - x, hull.y_m - y
            got[shift] = (dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw), hull.yaw_rad - yaw)
        monkeypatch.undo()

    relook_through(r, [True, True], on_tick=moving)
    a, b = got.values()
    assert a == pytest.approx(b, abs=1e-9), got


def test_openings_seen_blocked_where_it_cannot_go_nearer_stop_it(monkeypatch, shut_s):
    """P2-5: no second look from the same place may wash the first one's blockage away: every other one sees nothing there."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    by_look(r, lambda k: k % 2 == 0)
    end = relook_through(r, [True])
    assert end["state"] == "person" and end["why"] == "opening_blocked" and end["looks"] > 3, end


def by_look(r, blocked):
    """The openings seen blocked by the k-th look where ``blocked(k)``, else seen through."""
    from forklift_core.live import real_recognition as rr

    looks = []

    def read(frames, spec, stage, params, through):
        shut = blocked(len(looks))
        looks.append(shut)
        if shut is None:  # nothing of the pallet
            return [bd.FrameRead(()) for _ in frames]
        e = bd.Entry(r.reads.ahead, r.reads.side, r.reads.yaw, "unconfirmed" if shut else "confirmed_shape",
                     ("opening_blocked",) if shut else (), True, r.reads.ahead, blocked=shut)
        return [bd.FrameRead((e,)) for _ in frames]

    r.loop.recognition.worker = rr.SyncWorker(read=read)
    return looks


@pytest.mark.parametrize("there", [1, 2, 8])
def test_a_foot_before_the_openings_that_goes_away_calls_nobody(monkeypatch, there):
    """docs/plans/2026-12-29-looks-past-a-foot.md: read by the second look on end that sees through them."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    looks = by_look(r, lambda k: k < there)
    end = relook_through(r, [True])
    assert end["state"] == "read" and end["moves"] == 0, end
    assert looks == [True] * there + [False, False]
    assert not [e for e in asked(r) if e["state"] == "person"]


@pytest.mark.parametrize("hidden", [1, 5])
def test_a_foot_that_hides_the_whole_pallet_for_some_looks_is_waited_for_too(monkeypatch, hidden):
    """Codex 1 P2: nothing read after the openings were seen blocked is what is there, not a pallet to go back from."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    looks = by_look(r, lambda k: None if 1 <= k <= hidden else k == 0)
    end = relook_through(r, [True])
    assert end["state"] == "read" and end["moves"] == 0, end
    assert looks == [True] + [None] * hidden + [False, False]


def test_a_look_that_broke_off_between_two_clear_ones_starts_them_over(monkeypatch):
    """Codex 1 P2: two on end, of one camera."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    looks = by_look(r, lambda k: k < 1)
    r.loop._relook_broken_off = lambda rl, o, now_ns: len(looks) == 3  # noqa: SLF001 -- the second clear one is lost
    counts = []

    def seen(_r, rl):
        if rl is not None and rl.get("shut") is not None and (len(looks), rl["shut"]["clear"]) not in counts:
            counts.append((len(looks), rl["shut"]["clear"]))

    with pytest.raises(AssertionError, match="relook not ended"):  # nobody asks for the lost one again here: ``_go_look`` does
        relook_through(r, [True], on_tick=seen, limit=400)
    assert (2, 1) in counts and counts[-1] == (3, 0), counts


def test_the_persons_press_starts_the_wait_for_what_is_there_over(shut_s, monkeypatch):
    """Codex 1 P2: called for after the wait, the next look that still sees it does not call again at once."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 5.0)
    r = b_done()
    by_look(r, lambda k: True)
    end = relook_through(r, [True])
    rl, now_ns = r.loop._relook, int(r.loop.clock())  # noqa: SLF001
    assert end["why"] == "opening_blocked" and now_ns - rl["shut"]["since_ns"] >= shut_s * 1e9
    rl["goes_on"], rl["auth"] = True, rl.get("auth") or {}
    r.loop._go_again(now_ns)  # noqa: SLF001
    assert rl["shut"]["since_ns"] == now_ns and rl["shut"]["clear"] == 0


@pytest.mark.parametrize("room", [True, False])
def test_near_the_face_with_nothing_read_it_steps_back_where_there_is_room_behind_and_only_there(monkeypatch, room):
    """P2-6: a step back its own checks would refuse is not planned. B's range about the truck is no such check any more: going
    straight back only leaves it (the lead, truck 2026-12-28); the confirmed area behind is."""
    from forklift_core.live import real_loop as rl_mod

    monkeypatch.setattr(rl_mod, "RELOOK_LENS_M", 0.60)
    r = b_done()
    says(r, FEW, ((), False, 0))
    r.loop._relook_far_read = lambda: None  # B's own read gone too: its range rectangle is left

    def behind(_r, rl):
        if not room and rl is not None and rl["moves"] == 1:  # the area confirmed ends 0.25 m behind the axle
            x, y, yaw = r.core._applied_now()[0] + r.loop.odom_pose[0], r.loop.odom_pose[1], 0.0  # noqa: SLF001
            rl["auth"]["b"] = {**rl["auth"]["b"], "area": [x + 4.75, y, 5.0, 5.0, yaw]}

    end = relook_through(r, [True, False, False], on_tick=behind)
    assert end["state"] == "person" and end["steps"][0] > 0.0, end
    if room:
        assert end["steps"][1:] == [-0.1] and end["why"] == "relook_spent", end
    else:
        assert end["moves"] == 1 and end["why"] == "outside_area", end


# --- Codex cnr impl round 2 -------------------------------------------------------------------------------------------
@pytest.mark.parametrize("sees, end_state", [(lambda k: k == 1, "read"), (lambda k: k <= 6, "read"), (lambda k: k % 2 == 1, "person"),
                                             (lambda k: True if k == 1 else None if k <= 4 else False, "read"),
                                             (lambda k: True if k == 1 else None, "person")],
                         ids=["the first only", "six", "every other one", "then no depth for three", "then no depth at all"])
def test_something_low_seen_by_an_earlier_look_stops_the_move_until_two_on_end_do_not(sees, end_state, shut_s):
    """P1-1: one look again from the same stand may have lost those returns; two on end have not (2026-12-29)."""
    import numpy as np

    r = b_done()
    st = r.loop.recognition.s
    st.fork_blades = st.fork_blades or BLADES
    says(r, FEW, SURE)
    inner = r.loop.recognition.worker._read  # noqa: SLF001
    tip, at = r.core.geometry.axle_to_fork_tip_m - st.rear_offset_m, st.fork_blades[0][0]
    box = np.array([(tip + 0.06 + 0.001 * i, at + 0.001 * j) for i in range(8) for j in range(8)])
    leg = np.array([(tip + 0.30 + 0.001 * i, 0.005 * j - 0.02) for i in range(20) for j in range(9)])  # the middle one: no blade goes there
    looks = []

    def read(frames, *a):
        looks.append(len(frames))
        got = sees(len(looks))
        return [bd.FrameRead(f.entries, low=box if got else leg if got is False else box[:0]) for f in inner(frames, *a)]

    r.loop.recognition.worker._read = read  # noqa: SLF001
    end = relook_through(r, [True, True])
    assert end["state"] == end_state, (len(looks), end)
    if end_state == "person":
        assert end["moves"] == 0 and end["why"] == "blade_way_blocked", end
    else:
        first = next(e for e in asked(r) if e["state"] == "waiting")
        assert end["moves"] == 1 and first["looks"] == sum(sees(k) is not False for k in range(1, 9)) + 1, (first, end)


def test_the_relooks_move_is_held_from_its_start():
    """P1-2: its length is what the look's own low returns allow: a correction taken on the way would send the truck
    farther along the floor than was looked at."""
    r = b_done()
    says(r, FEW, SURE)
    held = []

    def moving(r_, rl):
        if rl is not None and rl.get("state") == "moving" and ((r_.core.b_request or {}).get("b") or {}).get("relook_m"):
            held.append((r_.core.b_held_whole, r_.core.late_approach_hold()))

    relook_through(r, [True, True], on_tick=moving)
    assert held and set(held) == {(True, False)}, set(held)


# --- docs/plans/2026-12-28-steered-step.md: the step forward steered into line -----------------------------------------
def in_the_job(r, went):
    """``relook_through``'s ``on_tick``: the bend each move's own job was submitted with (None: straight)."""
    def look(r_, rl):
        if rl is not None and rl.get("state") == "moving" and r_.loop.frozen is not None and len(went) <= rl["moves"]:
            went.append(r_.loop.frozen.b.get("relook_bend"))
    return look


def aside(r, side_m=0.02, deg=0.0):
    """The pallet as registered stands ``side_m`` to the left of the truck's axis at B's stand, turned ``deg``; room for the step."""
    rec = r.loop.recognition
    x, y, yaw = rec.handoff["b_face_odom"]
    rec.handoff["b_face_odom"] = [x, y + side_m, yaw + math.radians(deg)]
    rec.s.fork_blades = BLADES
    rec.s.fork_fit = ft.nominal_result(ft.estimated_walls_m(0.42, 0.19, 0.045), deck_width_m=0.42, blades=BLADES,
                                      reach_m=0.2, walls_provenance="estimate", fork_provenance="nominal", row_grid=(0.19, 0.045))
    r.loop._relook_free = lambda rl, h, to: (min(to, 0.25) if to > 0 else to, None)  # noqa: SLF001
    from forklift_core.live import real_loop as rl_mod

    rl_mod.RELOOK_LENS_M, r.lens = 0.30, rl_mod.RELOOK_LENS_M


@pytest.fixture
def lens_back():
    from forklift_core.live import real_loop as rl_mod

    was = rl_mod.RELOOK_LENS_M
    yield
    rl_mod.RELOOK_LENS_M = was


def bends_shown(r):
    return [e.get("bend_inv_m") for e in asked(r) if e["state"] == "waiting"]


def test_a_step_from_a_stand_out_of_line_is_steered_and_says_so(lens_back):
    r = b_done()
    aside(r)
    went = []
    end = relook_through(r, [False, True], on_tick=in_the_job(r, went))
    assert end["steps"][0] > 0.15, end
    (bend,) = bends_shown(r)
    assert bend is not None and bend[0] > 0.0 and max(abs(k) for k in bend) <= 0.3  # toward the pallet, on its left
    assert went[0] == pytest.approx(bend, abs=1e-4)
    assert next(e for e in asked(r) if e["state"] == "moved")["steered"] is False  # the rig's planner answered a straight


def test_the_steered_step_aims_at_the_seat_the_way_in_asks_for(lens_back, monkeypatch):
    """Not at a narrower one the insertion no longer asks for (Codex 2026-12-29)."""
    from forklift_core.planning import step_bend

    asked_, pick = [], step_bend.pick
    monkeypatch.setattr(step_bend, "pick", lambda *a, **k: (asked_.append(k["seat"]), pick(*a, **k))[1])
    r = b_done()
    aside(r)
    relook_through(r, [False, True])
    assert asked_ and set(asked_) == {(r.core.C_SEAT_SIDE_M, r.core.C_SEAT_RAD)}


def test_a_step_in_line_or_with_the_file_there_is_straight(lens_back, tmp_path):
    r = b_done()
    aside(r, 0.0)
    went = []
    relook_through(r, [False, True], on_tick=in_the_job(r, went))
    assert bends_shown(r) == [None] and went == [None]
    r = b_done()
    aside(r)
    r.loop.recognition.s.straight_step = tmp_path / "straight_step"
    r.loop.recognition.s.straight_step.touch()
    relook_through(r, [False, True])
    assert bends_shown(r) == [None]


def test_a_step_whose_steered_way_meets_something_low_goes_straight(lens_back):
    r = b_done()
    aside(r)
    way_of = []

    def blocked(rl, h, d, way=None):
        way_of.append(way)
        return way is not None
    r.loop._relook_way_blocked = blocked  # noqa: SLF001
    relook_through(r, [False, True])
    assert bends_shown(r) == [None] and any(w is not None for w in way_of)


def test_a_steered_step_is_followed_within_its_own_curvature(lens_back, monkeypatch):
    import real_loop_rig as rig_mod

    class Bent(rig_mod.Path_):
        def __init__(self, *a):
            super().__init__(*a)
            self.curvatures_inv_m = np.full(len(self.poses), 1e-4)

    r, seen = b_done(), []
    aside(r)
    monkeypatch.setattr(rig_mod, "Path_", Bent)

    def look(r_, rl):
        if rl is not None and rl.get("state") == "moving" and r_.core.ms.phase == "approach":
            cfg = r_.core.trackers["approach"].config
            seen.append((cfg.lookahead_m, cfg.max_curvature_inv_m))
    relook_through(r, [False, True], on_tick=look)
    assert set(seen) == {(0.15, 0.3)}
    assert next(e for e in asked(r) if e["state"] == "moved")["steered"] is True


def test_the_outer_blades_farther_reach_is_asked_of_the_depth_too(lens_back):
    r = b_done()
    aside(r)
    went = []
    r.loop._relook_surface = lambda ahead, to, aside_m=0.0: went.append((to, aside_m)) or min(to, 0.2501)  # noqa: SLF001
    relook_through(r, [False, True])
    bent = [w for w in went if w[1] > 0]
    assert bent and all(to > 0.2501 for to, _ in bent) and bends_shown(r) == [None]  # one of the blades goes past it: straight


def test_with_no_blades_known_a_step_is_straight(lens_back):
    r = b_done()
    aside(r)
    r.loop.recognition.s.fork_blades = None
    relook_through(r, [False, True])
    assert bends_shown(r) == [None]
