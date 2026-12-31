"""docs/plans/2026-12-25-one-press-camera.md: the operator places the pallet, confirms and submits once; the approach goes by
the place on the map, the loop looks from its stand, registers what it reads and goes in, and the job runs to its end."""

import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest
from real_loop_rig import Path_, Plan
from test_other_pallets_b import with_others
from test_real_loop_b_mission import b_rig, ended, moving_drives, run_until
from test_real_loop_c_mission import answered_until
from test_real_loop_c_observe import N_C, c_grid
from test_real_loop_operator_wait import back, cut
from test_real_loop_recognition import PID, REAR, ask, submit_
from test_real_loop_stop_replan import inject
from test_real_placement import DROP, PlacedRanges

from forklift_core.live import fork_trial as ft
from forklift_core.live import real_loop as rl_mod
from forklift_core.live import real_recognition as rr
from forklift_core.live import recognition_worker as rw
from forklift_core.live.real_placement import MapPlacement
from forklift_core.localization.slam_pose import compose, invert


def press_rig(rig_kw=None, **kw):
    """The rig with a placement and the camera's C stage ready, nothing placed yet; ``r.asked``: every console request."""
    r = b_rig(operating=True, rig_kw={"full_transport": True,
                                      "core_options": {"real_transport_core": True, "real_c_relook": True}, **(rig_kw or {})}, **kw)
    s = r.loop.recognition.s
    s.ranges = PlacedRanges(r.ranges)
    s.n_c, s.decision = N_C, {**s.decision, "n_c_frames": N_C}
    s.fork_blades = ft.NOMINAL_REAL_FORK["blades"]
    s.fork_fit = ft.nominal_result(ft.estimated_walls_m(0.42, 0.19, 0.045), deck_width_m=0.42, blades=s.fork_blades,
                                   reach_m=0.2, walls_provenance="estimate", fork_provenance="nominal",
                                   row_grid=(0.19, 0.045))
    r.loop.c_grid = (c_grid(), 0.25)
    r.loop.placement = MapPlacement(pallet_id=PID, drop_id=DROP, kind="bundled", size=(0.30, 0.42), drop_surface_m=0.0,
                                    pick_surface_m=0.0, site_pose=None,
                                    drop_pose=tuple(vars(r.core.targets.destinations[DROP]).values()))
    r.got = []
    r.loop.events = r.got.append
    at = r.ranges.rows[PID][0]
    r.spot = [float(at.x), float(at.y), 0.0]
    return r


def put(r, **kw):
    reply, _ = ask(r, "place", item="pallet", id=PID, pose=r.spot, **kw)
    assert reply["t"] == "ack", reply
    r.tick(3)
    return reply


def pressed(r, **says):
    """The page's one start: what the status shows, confirmed and submitted."""
    st = r.loop.real_status(r.now)
    says = {"relook": True, "goes_on": True, **says}
    reply, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=st["targets_revision"],
                   register_serial=st["register_serial"], still_serial=st["still_serial"], b_key=st["b_confirm"]["key"], **says)
    assert reply["t"] == "ack", reply
    sub = submit_(r, st["targets_revision"], register_serial=st["register_serial"])
    assert sub["t"] == "ack", sub


def camera_at_the_stand(r, off=0.0, side=0.0):
    """The pallet where it was placed, ``off`` m farther: what the camera sees of it from where the truck stands, and the
    plan the rig's worker gives for the way in."""
    face_x = r.spot[0] - 0.15 + off
    base = rw.base_pose(tuple(r.loop.odom_pose), REAR)
    r.reads.ahead, r.reads.side = face_x - base[0], r.spot[1] + side - base[1]
    to = face_x - r.core.geometry.axle_to_fork_tip_m - 0.30
    r.plan = Plan(approach_to=to, insert_to=to + 0.45)
    r.plan.return_home = Path_(to - 0.8, to - 1.3, -1)


def off_the_line(r, side, deg=0.0):
    """The camera has the pallet ``side`` m aside and turned from where the truck stands; the approach's way is as ever."""
    way = r.plan
    camera_at_the_stand(r, 0.0, side)
    r.reads.yaw, r.plan = math.radians(deg), way


def goes_in(r, n):
    """Straight in front now: in, up, away and down, ``n`` ends in all; the last one's reason."""
    camera_at_the_stand(r)
    r.reads.yaw = 0.0
    answered_until(r, lambda: (ended(r) and len(r.loop.session.results) >= n) or notes(r)[-1:] == ["person"])
    assert notes(r)[-1:] != ["person"], r.loop.relook_last
    return r.loop.session.results[-1]["reason"]


def notes(r):
    return [e["state"] for e in r.got if e.get("t") == "c_relook"]


def test_a_placed_pallet_is_registered_for_the_way_to_the_camera():
    r = press_rig()
    put(r)
    st = r.loop.real_status(r.now)
    assert r.loop.registration_stage(PID) == "B" and st["b_confirm"].get("refusal") is None, st["b_confirm"]
    assert st["b_confirm"]["goes_on"] is True and st["placement"]["start_bypass"] == []
    assert st["placement"]["pallet"]["register_serial"] == st["register_serial"]


def test_without_the_camera_it_is_registered_as_before():
    r = press_rig()
    put(r, camera=False)
    r.tick(60)
    assert r.loop.registration_stage(PID) == "A"


@pytest.mark.parametrize("off", [0.0, 0.05, -0.05])
def test_one_press_goes_all_the_way(off):
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    assert r.core.commands.end_reason == "approach_only_done", (r.core.commands.end_reason, notes(r))
    camera_at_the_stand(r, off)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in", r.loop.relook_last
    assert r.core.targets.pallets[PID].pose.x_m == pytest.approx(r.spot[0] + off, abs=0.02)
    answered_until(r, lambda: ended(r) and len(r.loop.session.results) >= 2)
    assert [e["reason"] for e in r.loop.session.results] == ["approach_only_done", "complete"]


def arrived_again(r, n):
    """Run to the truck's next stand (``n`` ends so far) or the person called."""
    run_until(r, lambda: len(r.loop.session.results) >= n or notes(r)[-1:] == ["person"], limit=8000)
    assert notes(r)[-1:] != ["person"], r.loop.relook_last
    return [e["reason"] for e in r.loop.session.results]


@pytest.mark.parametrize("side, deg", [(0.05, 3.0), (-0.05, 3.0), (0.12, 0.0)])
def test_out_of_line_it_comes_up_again_to_where_the_camera_reads_it_and_goes_straight_in(side, deg):
    """UBAI 1174080: 5 cm and 3 degrees off, the way in backed up 1.5 m on the wheels alone and the hold ran out."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, side, deg)
    assert arrived_again(r, 2) == ["approach_only_done"] * 2  # by the approach, which follows the map, and no C before it
    at = r.core.targets.pallets[PID].pose
    assert at.y_m == pytest.approx(side + 0.15 * math.sin(math.radians(deg)), abs=0.005)
    assert math.degrees(at.yaw_rad) == pytest.approx(deg, abs=0.1)
    (way,) = [e for e in r.got if e.get("t") == "c_relook" and e.get("why") == "not_in_line"]
    assert way["state"] == "going" and way["lines"][0]["why"] == "gap"
    assert goes_in(r, 3) == "complete"


def looks_from_here(r):
    return [e for e in r.got if e.get("t") == "c_relook" and e.get("why") == "out_of_line_once"]


def test_one_read_out_of_line_is_read_again_from_there_before_the_truck_backs_off():
    """Truck 2026-12-28 23:10: 2.9 degrees out by one read, in line by the next with nothing moved; five minutes went on it."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.0, 2.9)
    run_until(r, lambda: looks_from_here(r) or notes(r)[-1:] == ["person"], limit=8000)
    (once,) = looks_from_here(r)
    assert once["line"]["why"] == "gap" or abs(once["line"]["yaw_deg"]) == pytest.approx(2.9, abs=0.1), once
    assert goes_in(r, 2) == "complete"
    assert [e["reason"] for e in r.loop.session.results] == ["approach_only_done", "complete"]  # no other way there
    assert len(looks_from_here(r)) == 1


@pytest.mark.parametrize("again", ["nothing", "few", "no_frame"])
def test_the_look_again_without_a_read_leaves_the_first_one_s_word(again, monkeypatch):
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.05, 3.0)
    run_until(r, lambda: looks_from_here(r), limit=8000)
    if again == "nothing":
        kept, r.reads.ahead = r.reads.ahead, 9.0  # past the window
        run_until(r, lambda: r.loop.recognition.observe["observe_id"] == looks_from_here(r)[0]["next_observe_id"]
                  and r.loop.recognition.observe["status"] not in ("observing", "computing"), limit=8000)
        r.reads.ahead = kept
    elif again == "no_frame":  # (Codex 2026-12-28)
        without_frames(r)
    else:
        go_in, seen = r.loop._go_in, []  # noqa: SLF001

        def few(rl, o, now_ns, base):
            monkeypatch.setattr(rl_mod, "GO_VOTES", 99 if not seen else 2)
            seen.append(1)
            go_in(rl, o, now_ns, base)
            monkeypatch.setattr(rl_mod, "GO_VOTES", 2)

        r.loop._go_in = few  # noqa: SLF001
    assert arrived_again(r, 2) == ["approach_only_done"] * 2
    assert len(r.loop._relook["faces"]) == 1  # noqa: SLF001 -- the one read, once
    assert goes_in(r, 3) == "complete"


def without_frames(r):
    """The look again ends with no frame: its camera is noted by no observation, the first one's is gone by."""
    rec_, go = r.loop.recognition, r.loop._relook_tick  # noqa: SLF001
    first = rec_.observed_camera

    def tick(now_ns):
        o = rec_.observe
        if o is not None and o["observe_id"] == looks_from_here(r)[0]["next_observe_id"] and o["status"] == "c_result":
            rec_.observe, rec_.observed_camera = {**o, "status": "frames_short"}, first
        go(now_ns)

    r.loop._relook_tick = tick  # noqa: SLF001


def test_with_no_frame_in_the_look_again_it_still_goes_straight_back_when_too_near():
    """The step back is the last observation's, whosever camera it goes by: no ``observed_again`` (Codex 2026-12-29)."""
    r = press_rig()
    near_and_off_the_line(r)
    run_until(r, lambda: looks_from_here(r), limit=8000)
    without_frames(r)
    run_until(r, lambda: notes(r).count("waiting") == 2 or notes(r)[-1:] == ["person"], limit=8000)
    said = r.loop.relook_last
    assert said["state"] == "waiting" and said["step_m"] < -0.05, said
    moved_straight(r, said["step_m"])


@pytest.mark.parametrize("unsure", ["place", "openings"])
def test_the_look_again_is_gone_by_though_its_place_or_its_openings_are_not_for_sure(unsure, monkeypatch):
    """Read in line by votes enough, warned: not backed off for by the first read's word alone (Codex 2026-12-29)."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.0, 2.95)
    run_until(r, lambda: looks_from_here(r), limit=8000)
    camera_at_the_stand(r)
    r.reads.yaw = 0.0
    rec_, go = r.loop.recognition, r.loop._relook_tick  # noqa: SLF001
    monkeypatch.setattr(r.loop, "_relook_forward", lambda rl: (None, "tip_too_close"))  # as near as it goes

    def tick(now_ns):
        o = rec_.observe
        if o is not None and o["observe_id"] == looks_from_here(r)[0]["next_observe_id"] and o["status"] == "c_result":
            rec_.observe = {**o, "relook": True, "look_for": unsure}
        go(now_ns)

    r.loop._relook_tick = tick  # noqa: SLF001
    answered_until(r, lambda: (ended(r) and len(r.loop.session.results) >= 2) or notes(r)[-1:] == ["person"])
    assert [e["reason"] for e in r.loop.session.results] == ["approach_only_done", "complete"], r.loop.relook_last


def test_reads_dropped_for_a_pallet_turned_since_do_not_come_back():
    """26 votes at 0 degrees, then 5.6 by 11, then 4.8 by 11: the pallet was turned, and stays turned (Codex 2026-12-29)."""
    r = press_rig()
    rl, rec_ = {}, r.loop.recognition
    for i, (deg, votes) in enumerate(((0.0, 13), (0.2, 13), (5.6, 11), (4.8, 11))):
        cand = dataclasses.make_dataclass("C", ["candidate_id", "face_odom", "votes"])(f"T{i}", (2.0, 0.0, math.radians(deg)), votes)
        rec_._results[cand.candidate_id] = dataclasses.make_dataclass("R", ["candidates"])((cand,))  # noqa: SLF001
        used, _ = r.loop._go_same_angle(rl, cand, rec_._results[cand.candidate_id], (0.0, 0.0, 0.0))  # noqa: SLF001
    assert math.degrees(used.face_odom[2]) == pytest.approx(5.2, abs=0.1)


def test_a_press_after_the_person_was_called_starts_with_a_first_read_again():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.05, 3.0)
    run_until(r, lambda: looks_from_here(r), limit=8000)
    r.loop._relook_person(r.loop._relook, "not_read_again")  # noqa: SLF001
    r.loop._go_again(r.now)  # noqa: SLF001
    assert r.loop._relook["out_of_line"] is None  # noqa: SLF001


def test_in_line_with_its_frames_far_apart_it_goes_in_warned(monkeypatch):
    """Truck 2026-12-28 23:10: 5 mm and 0.4 degrees off, 37 mm of room, refused ("yaw") for how far its frames lay apart."""
    from forklift_core.live import c_region as cr

    was = cr.recognition_term
    monkeypatch.setattr(cr, "recognition_term", lambda *a, **k: (*was(*a, **k)[:2], math.radians(10.0)))
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r, 0.0, 0.004)
    answered_until(r, lambda: (ended(r) and len(r.loop.session.results) >= 2) or notes(r)[-1:] == ["person"])
    assert [e["reason"] for e in r.loop.session.results] == ["approach_only_done", "complete"], r.loop.relook_last
    assert not looks_from_here(r)
    fit = next(e for e in reversed(r.got) if e.get("t") == "mission_result")["c_mission"]["transition"]["fit"]
    assert fit["why"] is None and fit["worst"] == "yaw", fit


def test_the_second_way_goes_by_both_reads():
    """Truck 2026-12-28: each way aimed at the last read alone, whose angle was a degree or two out, and missed again."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.07, 3.0)
    arrived_again(r, 2)
    votes = r.loop._relook["faces"][0][1]  # noqa: SLF001
    off_the_line(r, 0.05, 1.0)
    arrived_again(r, 3)
    assert [n for _, n in r.loop._relook["faces"]] == [votes] * 4  # noqa: SLF001 -- two a stand, kept over the ways of one start
    at = r.core.targets.pallets[PID].pose
    assert math.degrees(at.yaw_rad) == pytest.approx(2.0, abs=0.1)
    assert at.y_m == pytest.approx(0.06 + 0.15 * math.sin(math.radians(2.0)), abs=0.005)
    assert goes_in(r, 4) == "complete"


def test_out_of_line_every_time_the_person_is_called_with_the_figures():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.05)
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=20000)
    last = r.loop.relook_last
    assert last["why"] == "not_in_line" and len(last["lines"]) == 3  # two ways tried, the second no better than the first
    assert [e["reason"] for e in r.loop.session.results] == ["approach_only_done"] * 3
    camera_at_the_stand(r)
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID, goes_on=True)
    assert reply["t"] == "ack", reply
    r.tick()
    assert goes_in(r, 4) == "complete"


def things_in_the_pocket(r, looks):
    """The next C looks: at each True a thing stands in the left pocket on the blade's way, 5 cm in, in every frame."""
    left, read = list(looks), r.loop.recognition.worker._read  # noqa: SLF001

    def seen(fr, spec, stage, params, through):
        got = read(fr, spec, stage, params, through)
        if stage != "C" or not (left.pop(0) if left else False):
            return got
        at = np.random.default_rng(0).uniform(-0.004, 0.004, (30, 2))
        at += (r.reads.ahead + 0.05, r.reads.side + ft.NOMINAL_REAL_FORK["blades"][0][0])
        return [dataclasses.replace(f, low=at) for f in got]

    r.loop.recognition.worker = rr.SyncWorker(read=seen)


def blocked_once(r):
    camera_at_the_stand(r)
    run_until(r, lambda: "blade_way_blocked" in [e["reason"] for e in r.loop.session.results] or notes(r)[-1:] == ["person"], limit=8000)
    assert r.loop.session.results[-1]["reason"] == "blade_way_blocked", r.loop.relook_last


def test_something_seen_in_the_pocket_it_comes_up_again_and_reads_anew():
    """Truck 2026-12-28 m19, m22: the way in ended ``blade_way_blocked`` on returns no thing stood at, and the truck waited."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    things_in_the_pocket(r, [True])
    way = r.plan
    blocked_once(r)
    r.plan = way
    assert arrived_again(r, 3) == ["approach_only_done", "blade_way_blocked", "approach_only_done"]
    again = [e for e in r.got if e.get("t") == "c_relook" and e.get("why") == "blade_way_blocked"]
    assert [e["state"] for e in again] == ["moved", "going"], again
    assert goes_in(r, 4) == "complete"


def in_the_way_at(r, rounds):
    """The looks from the stand just before the insert: at each True a thing in the left pocket, in every frame."""
    tip = r.core.geometry.axle_to_fork_tip_m

    class Look:
        asked = 0

        def start(self, t0_ns, n):
            self.asked += 1
            self.n, self.thing = n, rounds.pop(0) if rounds else False

        def poll(self, now_ns):
            legs = np.random.default_rng(1).uniform(-0.01, 0.01, (150, 2)) + (tip - REAR + 0.32, 0.0)
            at = np.random.default_rng(0).uniform(-0.004, 0.004, (30, 2)) + (tip - REAR + 0.35, r.loop.recognition.s.fork_blades[0][0])
            return [np.vstack((legs, at)) if self.thing else legs] * self.n, [True] * self.n, now_ns

    look = r.loop.recognition.s.way_look = Look()
    return look


def test_seen_just_before_the_forks_go_in_it_comes_up_again_too():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    in_the_way_at(r, [True, True, False, False])
    run_until(r, lambda: len(r.loop.session.results) >= 2, limit=8000)
    assert r.loop.session.results[-1]["reason"] == rl_mod.GO_BLOCKED, r.loop.session.results[-1]
    stood = tuple(r.loop.odom_pose)
    run_until(r, lambda: len([e for e in r.got if e.get("t") == "b_mission"]) >= 2 or notes(r)[-1:] == ["person"], limit=8000)
    again = [e for e in r.got if e.get("t") == "b_mission"][-1]
    assert notes(r)[-1:] != ["person"] and again["start_rear"] == pytest.approx(stood, abs=0.02), r.loop.relook_last


def test_seen_first_as_the_insert_s_first_piece_is_written_it_is_the_person_s():
    """The look gone stale and taken again there: the insert has begun, and its end leaves the field recovery."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    look = in_the_way_at(r, [False, True, True])
    run_until(r, lambda: r.core.ms.phase == "insert", limit=8000)
    assert look.asked == 1
    r.loop._c_way["at_ns"] -= int(3e9)  # noqa: SLF001 -- the first piece waits past the look's hold
    run_until(r, lambda: len(r.loop.session.results) >= 2, limit=8000)
    assert r.loop.session.results[-1]["reason"] == "real:first_byte:blade_way_blocked", r.loop.session.results[-1]
    r.tick(200)
    assert r.core.field_recovery is not None and len([e for e in r.got if e.get("t") == "b_mission"]) == 1


def the_camera_going_in(r, sides, from_m=1.0, deg=0.0, reads=3, to_m=-1.0, nearer_m=0.0):
    """``DeckLook``'s side of the tick: each way in the camera has the forks' middle ``sides``' next m beside the pallet's
    (0 after the last), known from ``from_m`` before the face on, its last read ``to_m`` before it; ``nearer_m``: the face that
    much nearer than the map has it."""
    class Look:
        seen, newest, on, now = None, None, False, 0.0

        def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
            if not self.on:
                self.on, self.now = True, sides.pop(0) if sides else 0.0
            ahead, off = face[0] - tip_x_m, math.radians(deg)
            if ahead > from_m or reads < 3:
                self.newest = None
            else:  # the axle's own side, of the truck's line that has the tips' middle there
                self.newest = (self.now - r.core.geometry.axle_to_fork_tip_m * math.tan(off), off,
                               now_ns if ahead > to_m else self.newest[2],
                               ahead - nearer_m + r.core.geometry.axle_to_fork_tip_m)
            return {"face": list(face), "tip_m": ahead, "side_m": self.now, "gap_m": 0.04, "yaw_deg": deg}

        def end(self):
            self.on, self.newest = False, None

    r.loop.recognition.s.deck_look = Look()


def aside_again(r, n):
    """To the end of the ``n``th job's way in, the camera having it aside; the next approach's way goes back to its stand."""
    way, stood = r.plan, float(r.plan.approach.poses[-1][0])
    camera_at_the_stand(r)
    run_until(r, lambda: len(r.loop.session.results) >= n or notes(r)[-1:] == ["person"], limit=8000)
    assert r.loop.session.results[-1]["reason"] == rl_mod.GO_ASIDE, (r.loop.session.results[-1], r.loop.relook_last)
    r.plan = way
    r.plan.approach = Path_(float(r.loop._rear_now[0]), stood, -1)  # noqa: SLF001


def test_the_camera_has_the_forks_end_at_a_leg_it_stops_before_the_pallet_and_lines_up_again():
    """docs/plans/2026-12-29-lines-up-again.md: six mock ways in had been 9-22 mm farther aside at the face than believed, and
    touched a leg; the camera had it 10 cm before."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2  # the truck's
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036])
    aside_again(r, 2)
    seen = [e for e in r.got if e.get("t") == "insert_aside"]
    assert len(seen) == 1 and 0.0 < seen[0]["tips_to_face_m"] <= r.loop.ASIDE_FROM_M and seen[0]["goes_back"] is True, seen
    assert seen[0]["ends_gap_m"] < r.loop.ASIDE_GAP_M
    assert r.core.field_recovery is None and not r.core.cargo.pocket_entered
    assert r.permit.reason == "mission_end:insert_aside"
    assert arrived_again(r, 3) == ["approach_only_done", "insert_aside", "approach_only_done"]
    again = [e for e in r.got if e.get("t") == "c_relook" and e.get("why") == "insert_aside"]
    assert [e["state"] for e in again] == ["moved", "going"], again
    assert goes_in(r, 4) == "complete"


@pytest.mark.parametrize("says", [dict(sides=[0.036], reads=2), dict(sides=[0.030]), dict(sides=[0.036], from_m=0.0),
                                  dict(sides=[0.036], to_m=0.29), dict(sides=[0.036], from_m=0.07, nearer_m=0.08)],
                         ids=["not read thrice", "room enough", "seen when already in", "not read any more",
                              "in already by the camera, 7 cm before by the map"])
def test_with_no_word_of_the_camera_before_the_face_or_with_room_it_goes_in_as_before(says):
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, **says)
    assert goes_in(r, 2) == "complete"
    assert all(e["goes_back"] is False for e in r.got if e.get("t") == "insert_aside")


def test_what_the_way_s_angle_makes_of_it_at_the_end_counts():
    """15 mm aside now, 4 degrees off: 15 + 275 mm of way in at tan 4 is past the room."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.015], deg=4.0)
    aside_again(r, 2)


def test_with_its_file_there_it_goes_in_all_the_same_and_says_so(tmp_path):
    r = press_rig()
    r.loop.recognition.s.goes_in_aside = tmp_path / "goes_in_aside"
    r.loop.recognition.s.goes_in_aside.touch()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036])
    assert goes_in(r, 2) == "complete"
    seen = [e for e in r.got if e.get("t") == "insert_aside"]
    assert len(seen) == 1 and seen[0]["goes_back"] is False


def test_aside_time_after_time_nobody_is_called_and_from_the_third_way_on_it_lines_up_from_farther_off():
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    asked = approaches_asked(r)
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036] * 4)
    for n in (2, 4, 6, 8):
        aside_again(r, n)
        arrived_again(r, n + 1)
    assert "person" not in notes(r)
    assert [k.get("farther_m") for k in asked] == [None, None, rl_mod.GO_FARTHER_M, rl_mod.GO_FARTHER_M, rl_mod.GO_FARTHER_M]
    assert goes_in(r, 10) == "complete"


def test_the_next_job_lines_up_from_as_near_as_ever_whatever_the_last_one_s_ways_in_were():
    """Codex: the second pallet of the day got the longer way for the first one's two."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036] * 2)
    for n in (2, 4):
        aside_again(r, n)
        arrived_again(r, n + 1)
    assert r.loop._b_inputs_for(PID)["farther_m"] == rl_mod.GO_FARTHER_M  # noqa: SLF001
    assert goes_in(r, 6) == "complete"
    put(r)
    got = r.loop._b_inputs_for(PID)  # noqa: SLF001
    assert not isinstance(got, str) and "farther_m" not in got, got


@pytest.mark.parametrize("fails", [0, 2])
def test_the_way_back_waits_for_the_last_insert_s_record_to_be_closed(monkeypatch, fails):
    """Codex: with that record still open the next start's ARM is an alarm. A write that failed is written again."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036])
    closing = {"under": [], "asked": 0, "state": "durable"}
    aside_again(r, 2)
    mid = r.core.commands.mission_id
    r.loop._insert_record = {"mission_id": mid, "state": "durable", "recovery_id": "rec-1"}  # noqa: SLF001

    def close(now_ns, mission_id):
        assert mission_id == mid
        closing["asked"] += 1
        closing["under"] = ["rec-1"]

    monkeypatch.setattr(r.loop, "closes_under_way", lambda: closing["under"])
    monkeypatch.setattr(r.loop, "_withdrawn_close", close)
    for k in range(fails + 1):
        run_until(r, lambda k=k: closing["asked"] == k + 1, limit=2000)
        n = len(r.loop.session.results)
        r.tick(30)
        assert len(r.loop.session.results) == n and r.core.commands.status not in r.loop.MISSION_ACTIVE
        closing["under"] = []
        if k == fails:
            r.loop._insert_record["state"] = "closed"  # noqa: SLF001
    assert arrived_again(r, 3)[-1] == "approach_only_done" and "person" not in notes(r)


def test_the_last_insert_s_record_is_closed_though_a_stop_ended_the_way_back(monkeypatch):
    """Codex: the close failed once, a STOP came before the next try, and the record stayed open: every later ARM was refused."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036])
    aside_again(r, 2)
    mid, asked = r.core.commands.mission_id, []
    r.loop._insert_record = {"mission_id": mid, "state": "durable", "recovery_id": "rec-1"}  # noqa: SLF001
    monkeypatch.setattr(r.loop, "_withdrawn_close", lambda now_ns, m: asked.append(now_ns))  # each write fails at once
    r.tick(5)
    r.say("stop")
    r.tick(300)
    assert notes(r)[-1:] == ["person"] and 5 <= len(asked) <= 7, (notes(r)[-3:], len(asked))
    r.loop._insert_record["state"] = "closed"  # noqa: SLF001
    n = len(asked)
    r.tick(200)
    assert len(asked) == n


def no_way_in(r, monkeypatch, why):
    """Read in front of it: the way in has none, and the mission of it ends before it moved. The plan as it was, given back."""
    monkeypatch.setattr(Plan, "success", property(lambda self: self.status == "success"))
    way, n = r.plan, len(r.loop.session.results)
    camera_at_the_stand(r)
    r.plan.status, r.plan.approach = why, None
    run_until(r, lambda: len(r.loop.session.results) > n or notes(r)[-1:] == ["person"], limit=8000)
    assert r.loop.session.results[-1]["reason"] == f"prepare:known:{why}", r.loop.relook_last
    r.plan = way


@pytest.mark.parametrize("why", ["approach:invalid_start", "insert:straight_collision", "blocked_by_pallet:P2:approach:no_path"])
def test_with_no_way_in_from_where_it_read_the_pallet_it_comes_up_again(monkeypatch, why):
    """HIL start_by_a_wall, seed 73, 2026-12-31: read from 3.4 m, the way in had none, and the truck stood 1470 s with nobody told."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    no_way_in(r, monkeypatch, why)
    assert arrived_again(r, 3) == ["approach_only_done", f"prepare:known:{why}", "approach_only_done"]
    again = [e for e in r.got if e.get("t") == "c_relook" and e.get("why") == f"prepare:known:{why}"]
    assert [e["state"] for e in again] == ["moved", "going"], again
    assert goes_in(r, 4) == "complete"


def test_with_no_way_in_time_after_time_the_person_is_told(monkeypatch):
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    for n in (2, 4, 6):
        no_way_in(r, monkeypatch, "approach:invalid_start")
        if n < 6:
            arrived_again(r, n + 1)
    r.tick(3)
    last = r.loop.relook_last
    assert last["state"] == "person" and last["why"] == "prepare:known:approach:invalid_start" and last["no_way"] == 3, last
    r.loop._go_again(r.now)  # noqa: SLF001 -- the person's press begins the count anew (Codex)
    assert not r.loop._relook["no_way"]  # noqa: SLF001


def test_an_insert_of_the_operator_s_own_is_not_ended():
    """No start that goes on by itself: nobody would line it up again."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    the_camera_going_in(r, [0.036])
    camera_at_the_stand(r)
    run_until(r, lambda: r.core.ms.phase == "insert", limit=8000)
    r.loop._relook["goes_on"] = False  # noqa: SLF001
    run_until(r, lambda: r.core.ms.phase == "lift", limit=8000)
    assert [e["goes_back"] for e in r.got if e.get("t") == "insert_aside"] == [False]


def test_seen_there_every_time_the_person_is_called_and_a_press_reads_anew():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    things_in_the_pocket(r, [True] * 3)
    for n in (2, 4, 6):
        way = r.plan
        camera_at_the_stand(r)
        run_until(r, lambda: len(r.loop.session.results) >= n, limit=8000)  # noqa: B023
        assert r.loop.session.results[-1]["reason"] == "blade_way_blocked"
        if n < 6:
            r.plan = way
            arrived_again(r, n + 1)
    r.tick(3)
    last = r.loop.relook_last
    assert last["state"] == "person" and last["why"] == "blade_way_blocked" and last["blocked"] == 3, last
    looks = r.loop.recognition.observe["observe_id"]
    r.loop._relook["faces"] = [((9.0, 9.0, 0.0), 15)]  # noqa: SLF001 -- a read of before the person set the pallet right
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID, goes_on=True)
    assert reply["t"] == "ack" and reply["observe_id"] > looks, reply
    assert r.loop._relook["faces"] == []  # noqa: SLF001 -- weighs in no more (Codex 2026-12-28)
    r.tick()
    assert goes_in(r, 7) == "complete"


def test_better_each_time_it_goes_on_as_long_as_it_gets_better():
    """A way that brought it nearer in line is not one of the tries (lead 2026-12-25)."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    for n, side in enumerate((0.09, 0.075, 0.06, 0.045, 0.035), 2):
        off_the_line(r, side)
        arrived_again(r, n)
    assert [e["reason"] for e in r.loop.session.results] == ["approach_only_done"] * 6
    assert goes_in(r, 7) == "complete"


@pytest.mark.parametrize("sides", [(0.15, 0.040, 0.041, 0.039), (0.15, 0.040, 0.055, 0.040)])
def test_the_first_way_that_put_a_wrong_place_right_is_not_one_of_the_tries(sides):
    """UBAI 1176741: the place marked was 15 cm out and put right by the first way; two more no better call the person,
    also where one between them was worse."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    for n, side in enumerate(sides[:3], 2):
        off_the_line(r, side)
        arrived_again(r, n)
    off_the_line(r, sides[3])
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=8000)
    last = r.loop.relook_last
    assert last["why"] == "not_in_line" and [round(abs(x["side_m"]), 3) for x in last["lines"]] == pytest.approx(list(sides), abs=0.004)


def moved_straight(r, step):
    """The loop's own straight move, driven as the plan the rig's worker gives for it."""
    n, x0 = notes(r).count("moved"), float(r.loop.recognition.handoff["end_odom_rear"][0])
    r.plan = Plan(approach_to=x0 + step)
    r.plan.approach = Path_(x0, x0 + step, 1 if step > 0 else -1)
    run_until(r, lambda: notes(r).count("moved") > n or notes(r)[-1:] == ["person"], limit=8000)
    assert notes(r).count("moved") > n, r.loop.relook_last
    assert r.core.hooks.rear()[0] == pytest.approx(x0 + step, abs=0.03)
    return x0


def near_and_off_the_line(r, nearer=0.15, off=-0.10):
    """Not read at the stand and gone ``nearer`` to it: read there, 0.10 m nearer than placed and aside, and no way to it
    starts from here."""
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r, off=1.0)
    steps = r.loop._relook_step  # noqa: SLF001
    r.loop._relook_step = lambda rl: (nearer, None)  # noqa: SLF001
    run_until(r, lambda: "waiting" in notes(r) or notes(r)[-1:] == ["person"], limit=8000)
    assert "waiting" in notes(r), r.loop.relook_last
    moved_straight(r, nearer)
    r.loop._relook_step, way = steps, r.plan  # noqa: SLF001
    camera_at_the_stand(r, off, 0.05)
    r.plan = way


def test_out_of_line_too_near_for_a_way_to_start_it_goes_straight_back_first():
    """UBAI 1174103: up to the pallet to read it, then ``approach:invalid_start`` from inside the approach's own keep-off."""
    r = press_rig()
    near_and_off_the_line(r)
    run_until(r, lambda: notes(r).count("waiting") == 2 or notes(r)[-1:] == ["person"], limit=8000)
    said = r.loop.relook_last
    assert said["state"] == "waiting" and said["why"] == "not_in_line" and said["step_m"] < -0.05, said
    x0 = moved_straight(r, said["step_m"])
    r.plan = Plan(approach_to=x0 - 0.15)
    r.plan.approach = Path_(x0 + said["step_m"], x0 - 0.15, 1 if said["step_m"] < -0.15 else -1)
    assert arrived_again(r, 4) == ["approach_only_done"] * 4  # there, nearer, back, and by the approach again
    assert r.core.targets.pallets[PID].pose.y_m == pytest.approx(0.05, abs=0.005)
    assert goes_in(r, 5) == "complete"


def test_read_with_the_stand_itself_in_the_pallets_reach_it_backs_out_and_calls_nobody():
    """Truck 2026-12-28, three times: ``hull_too_close`` for a move that only leaves the pallet."""
    r = press_rig()
    near_and_off_the_line(r, off=-0.20)
    run_until(r, lambda: notes(r).count("waiting") == 2 or notes(r)[-1:] == ["person"], limit=8000)
    said, rl = r.loop.relook_last, r.loop._relook  # noqa: SLF001
    assert said["state"] == "waiting" and said["step_m"] < -0.05, said
    assert r.loop._relook_free(rl, r.loop.recognition.handoff, 0.05) == (0.0, "hull_too_close")  # noqa: SLF001
    moved_straight(r, said["step_m"])


def test_the_next_way_goes_to_where_the_reads_so_far_have_the_pallet():
    """The reads of the truck's second pallet (2026-12-28 16:27-16:33), 1.6 degrees apart: by their votes -6.7, the angle
    the lead then marked by hand and went straight in with."""
    from forklift_core.live.real_loop import RealLoop

    reads = [((7.022, -1.038, -6.64), 7), ((7.016, -1.032, -7.07), 11), ((7.022, -1.038, -7.60), 6), ((7.038, -1.028, -6.44), 15),
             ((7.045, -1.027, -5.98), 14)]
    rl = {"faces": [((x, y, math.radians(deg)), votes) for (x, y, deg), votes in reads]}

    def after(x, y, deg, votes):
        at = (x, y, math.radians(deg))
        return RealLoop._go_face({"faces": [*rl["faces"], (at, votes)]}, at)  # noqa: SLF001

    got = RealLoop._go_face(rl, rl["faces"][-1][0])  # noqa: SLF001
    assert got[:2] == pytest.approx((7.031, -1.031), abs=0.002) and math.degrees(got[2]) == pytest.approx(-6.6, abs=0.1)
    # put elsewhere, or turned: the reads before it say nothing of it
    assert after(7.12, -1.03, -6.5, 3) == pytest.approx((7.12, -1.03, math.radians(-6.5)))
    assert after(7.03, -1.03, 4.0, 3) == pytest.approx((7.03, -1.03, math.radians(4.0)))


@pytest.mark.parametrize("reads, last, lo, hi", [
    ([(-3.00, 13), (-1.94, 4), (-2.81, 13), (-0.49, 2), (-0.36, 2)], (2.592, -0.572), -2.9, -2.4),
    ([(-2.79, 2), (-3.46, 9), (-3.62, 8), (-0.36, 2)], (7.045, -1.057), -3.6, -3.1)])
def test_a_read_of_two_frames_does_not_turn_the_pallet_the_others_agree_on(reads, last, lo, hi):
    """The truck's own reads of 2026-12-28 23:10-23:25 (the last of the second row put after them)."""
    from forklift_core.live.real_loop import RealLoop

    rl = {"faces": [((*last, math.radians(deg)), votes) for deg, votes in reads]}
    assert lo < math.degrees(RealLoop._go_face(rl, rl["faces"][-1][0])[2]) < hi  # noqa: SLF001


def test_what_is_registered_and_gone_in_on_has_the_angle_of_all_reads():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.0, 2.95)
    run_until(r, lambda: looks_from_here(r), limit=8000)
    r.loop._relook["faces"] = [(f, 2) for f, _ in r.loop._relook["faces"]]  # noqa: SLF001 -- a read of two frames
    assert goes_in(r, 2) == "complete"
    used = [e for e in r.got if e.get("t") == "read_angle"][-1]
    (reg,) = [e for e in r.got if e.get("t") == "recognition_registered" and e["stage"] == "C"]
    assert used["used_deg"] == pytest.approx(2.95 * 2 / (2 + used["votes"]), abs=0.1) and used["read_deg"] == pytest.approx(0.0, abs=0.1)
    assert math.degrees(reg["pose"][2]) == pytest.approx(used["used_deg"], abs=0.01)


@pytest.mark.parametrize("side, goes", [(0.026, True), (0.040, False)])
def test_twelve_millimetres_beside_the_blades_are_room_enough(side, goes):
    """Truck 2026-12-28: five of eight sent back for 0-4 mm of the 20 asked for until then."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r, 0.0, side)
    run_until(r, lambda: "gone_in" in notes(r) or looks_from_here(r) or notes(r)[-1:] == ["person"], limit=8000)
    assert ("gone_in" in notes(r)) is goes, r.loop.relook_last
    if goes:
        placed, was = [], r.core._place_pallet  # noqa: SLF001
        from forklift_core.planning.geometry import Pose2D

        aside, route = [], r.loop.others_on_route

        def others():  # another pallet well away: what the plans are told of the load
            r.core.targets.pallets.setdefault("P-FAR", dataclasses.replace(
                r.core.targets.pallets[PID], pallet_id="P-FAR", pose=Pose2D(50.0, 50.0, 0.0)))
            got = route()
            aside.append(None if got is None else got.load)
            return got

        r.loop.others_on_route = others

        def place(t):
            was(t)
            placed.append(dict(r.core.placed_pallet))

        r.core._place_pallet = place  # noqa: SLF001
        answered_until(r, lambda: ended(r) and len(r.loop.session.results) >= 2)
        got = next(e for e in reversed(r.got) if e.get("t") == "mission_result")
        assert got["reason"] == "complete" and "insert_gap_narrow" in got["c_mission"]["warnings"], got["c_mission"]["warnings"]
        # the pallet put down is marked where it lay on the forks, not in their middle
        end = compose(invert(tuple(placed[-1]["rear"])), tuple(placed[-1]["pose"]))
        rel = got["c_mission"]["insert_end_fit"]["load_rel"]
        assert end[1:] == pytest.approx(rel[1:], abs=1e-6) and abs(end[1]) > 0.02
        assert [a for a in aside if a is not None][-1] == pytest.approx(rel, abs=1e-9)


def approaches_asked(r):
    """The approach jobs' own arguments, as they are sent."""
    asked, request = [], r.core._request  # noqa: SLF001

    def sent(site, job, payload, *a, **k):
        if job == "plan_approach":
            asked.append(payload["kwargs"])
        return request(site, job, payload, *a, **k)
    r.core._request = sent  # noqa: SLF001
    return asked


def test_too_close_with_no_way_it_backs_off_reads_the_pallet_there_and_asks_the_way_anew():
    """docs/plans/2026-12-27-too-close-read-first.md: the place put 5 cm and 3 degrees off had no way with 1.6 m behind."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    asked = approaches_asked(r)
    put(r)
    way = r.plan
    r.plan = Plan(approach_to=-0.40)
    r.plan.approach = Path_(0.0, -0.40, -1)
    pressed(r)
    run_until(r, lambda: asked or ended(r))
    assert asked[0]["read_half_rad"] == pytest.approx(rl_mod.READ_HALF_RAD) and "turns_s" not in asked[0]
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    camera_at_the_stand(r, 0.02, 0.06)
    r.reads.yaw, r.plan = math.radians(3.0), way
    r.plan.approach = Path_(-0.40, r.spot[0] - 0.15 - r.core.geometry.axle_to_fork_tip_m - 0.44)
    run_until(r, lambda: len(asked) >= 2 or notes(r)[-1:] == ["person"], limit=8000)
    assert "read_back" in notes(r) and len(asked) >= 2, r.loop.relook_last
    looks = [e for e in r.got if e.get("t") == "recognition_result"]
    assert asked[1]["turns_s"] == rl_mod.TURNS_S and "read_half_rad" not in asked[1]
    b = r.loop.frozen.b
    assert b["hull_from"] == "near" and b["hull"][:2] == pytest.approx([r.spot[0] + 0.02, r.spot[1] + 0.06], abs=0.02), looks
    assert b["hull"][4] == pytest.approx(math.radians(3.0), abs=0.01)
    assert b["hull"][2:4] == pytest.approx([0.30 + 0.20 + 0.04, 0.42 + 0.20 + 0.03], abs=0.03)


@pytest.mark.parametrize("side", [0.0, 0.06])
def test_what_stands_beside_the_pallet_read_from_where_it_backed_off_is_kept(side):
    """Codex: the read back found another pallet beside it, and the way was asked as if there were none."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    asked = approaches_asked(r)
    put(r)
    rec = r.loop.recognition
    far = rw.SeenPallet("X9", (r.spot[0] - 0.15, r.spot[1] - 1.6, 0.0), 3)
    twice = rw.SeenPallet("X8", (r.spot[0] - 0.15, r.spot[1] + 0.70, 0.0), 3)
    rec.others = {"pallet_id": PID, "deck_depth_m": 0.3, "face_odom": (r.spot[0] - 0.15, r.spot[1], 0.0), "deck_width_m": 0.42,
                  "correction": (0.0, 0.0, 0.0), "rows": (far, twice)}
    way = r.plan
    r.plan = Plan(approach_to=-0.40)
    r.plan.approach = Path_(0.0, -0.40, -1)
    pressed(r)
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    camera_at_the_stand(r, 0.0, side)
    with_others(r, (r.reads.ahead, r.reads.side + 0.60))
    r.plan = way
    if side:
        r.plan.approach = Path_(-0.40, r.spot[0] - 0.15 - r.core.geometry.axle_to_fork_tip_m - 0.44)
    run_until(r, lambda: "read_back" in notes(r) or notes(r)[-1:] == ["person"], limit=8000)
    assert "read_back" in notes(r), r.loop.relook_last
    view = r.loop._rec_view(r.now)  # noqa: SLF001
    ys = sorted(o.y_m for o in rec.others_for(PID, view.correction, r.core.geometry))
    assert ys == pytest.approx([r.spot[1] - 1.6, r.spot[1] + side + 0.60], abs=0.03)  # the one seen before, and the one of now
    if side:
        run_until(r, lambda: len(asked) >= 2 or notes(r)[-1:] == ["person"], limit=8000)
        assert len(asked[1]["others"]) == 2, r.loop.relook_last


def test_the_straight_back_to_read_from_starts_where_the_truck_is_now(monkeypatch):
    """Mock n1_d0_055: a centimetre the localization moved in the 16 s of the search was steered after on 0.17 m of way, and
    the truck stood turned by 1.5 degrees. Any other way is as it was planned."""
    from forklift_core.planning.geometry import Pose2D
    from forklift_core.planning.pallet_mission import MissionPlan, _reversed_by, _straight_path

    r = press_rig()
    old, now = Pose2D(0.0, 0.0, 0.0), (0.011, -0.013, 0.006)
    plan = MissionPlan(True, "approach_only", approach=_straight_path(old, _reversed_by(old, 0.17), -1))
    seen, prep = [], SimpleNamespace(ctx={"kind": "B", "known": True, "inputs": {"b": {}}, "targets_revision": None}, rear=None)
    monkeypatch.setattr(r.core, "_b_adoption_refusal", lambda got, inputs: seen.append(got.approach) or "b_plan_changed")
    monkeypatch.setattr(r.core, "_b_clipped_inputs", lambda inputs, value: inputs)
    monkeypatch.setattr(r.core.commands, "terminate", lambda *a, **k: None)
    monkeypatch.setattr(r.core.hooks, "rear", lambda: now)
    for back in ({"length_m": 0.17, "reads": True}, {"length_m": 0.17}):
        r.core._prepare_answer(prep, None, True, {"result": plan, "b": {"back_off": back}, "trace": []}, 1.0)  # noqa: SLF001
    drawn, as_planned = seen
    assert tuple(drawn.poses[0]) == pytest.approx(now) and drawn.length_m == pytest.approx(0.17) and set(drawn.directions) == {-1}
    assert drawn.poses[-1] == pytest.approx([now[0] - 0.17 * math.cos(now[2]), now[1] - 0.17 * math.sin(now[2]), now[2]])
    assert as_planned is plan.approach


def test_a_look_from_nearer_after_the_read_back_goes_by_the_face_read():
    """Codex: the stand's record made anew after the move had the face where the person put it, 5 cm nearer or farther."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    put(r)
    way = r.plan
    r.plan = Plan(approach_to=-0.40)
    r.plan.approach = Path_(0.0, -0.40, -1)
    pressed(r)
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    camera_at_the_stand(r, -0.05)
    r.plan = way
    run_until(r, lambda: "read_back" in notes(r), limit=8000)
    r.reads.ahead += 1.0  # C has nothing where it looks: nearer, and looked at again
    r.loop._relook_step = lambda rl: (0.10, None)  # noqa: SLF001
    run_until(r, lambda: "waiting" in notes(r) or notes(r)[-1:] == ["person"], limit=8000)
    assert "waiting" in notes(r), r.loop.relook_last
    moved_straight(r, 0.10)
    run_until(r, lambda: r.loop.recognition.handoff is not None, limit=2000)
    assert r.loop.recognition.handoff["b_face_odom"][0] == pytest.approx(r.spot[0] - 0.15 - 0.05, abs=0.01)


def test_backed_off_straight_before_the_pallet_it_looks_and_goes_in_with_no_way_between():
    """Mock e1_d0_075: 0.29 m back, read 10 of 10 and straight before it; the way asked to a stand 4 cm on was refused."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    asked = approaches_asked(r)
    put(r)
    way = r.plan
    r.plan = Plan(approach_to=-0.40)
    r.plan.approach = Path_(0.0, -0.40, -1)
    pressed(r)
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    camera_at_the_stand(r, 0.02)
    r.plan = way
    run_until(r, lambda: notes(r).count("observing") == 2 or notes(r)[-1:] == ["person"], limit=8000)
    said = next(e for e in r.got if e.get("t") == "c_relook" and e["state"] == "read_back")
    assert said["in_line"] is True and abs(said["side_m"]) < 0.005 and len(asked) == 1, r.loop.relook_last
    h = r.loop.recognition.handoff
    assert not h.get("reads_first") and r.loop.recognition.observe["stage"] == "C"
    assert h["b_face_base"][0] == pytest.approx(r.reads.ahead, abs=0.01)  # where it was read, not where it was put


def test_not_read_from_where_it_backed_off_it_comes_up_to_the_place_on_the_map_again():
    """The truck's camera reads to 1.2 m for sure (recorded looks, 2026-12-29), and a way back may end farther off: nearer again,
    where it reads, and not the person at once. Backed off and not read time after time: the person."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    asked = approaches_asked(r)
    put(r)
    way, back = r.plan, Plan(approach_to=-0.40)
    back.approach = Path_(0.0, -0.40, -1)
    r.plan = back
    pressed(r)
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    camera_at_the_stand(r, 9.0)
    r.plan = way
    run_until(r, lambda: len(asked) == 2 or notes(r)[-1:] == ["person"], limit=8000)
    assert len(asked) == 2, r.loop.relook_last
    said = next(e for e in r.got if e.get("t") == "c_relook" and e["state"] == "moved")
    assert said["why"] == "not_read_back" and notes(r).count("observing") == 2 and "person" not in notes(r)
    rl = r.loop._relook  # noqa: SLF001
    assert not rl.get("reads") and rl["unread_back"] == 1  # counted on through the new registration
    assert next(e for e in r.got if e.get("t") == "c_relook" and e["state"] == "going")["why"] == "not_read_back"


def test_not_read_from_where_it_backed_off_for_the_third_time_the_person_is_called():
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2
    put(r)
    r.plan = Plan(approach_to=-0.40)
    r.plan.approach = Path_(0.0, -0.40, -1)
    pressed(r)
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    camera_at_the_stand(r, 9.0)
    r.loop._relook["unread_back"] = 2  # noqa: SLF001
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=8000)
    assert r.loop.relook_last["why"] == "not_read_back" and notes(r).count("observing") == 2


def test_out_of_line_with_no_room_behind_the_person_is_called():
    r = press_rig()
    near_and_off_the_line(r)
    r.loop._relook_free = lambda *a: (0.0, "area_too_close")  # noqa: SLF001
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=8000)
    last = r.loop.relook_last
    assert last["why"] == "area_too_close" and last["lines"][0]["why"] == "gap"
    assert len(r.loop.session.results) == 2


def test_a_way_refused_before_it_starts_calls_the_person_too():
    """The approach drawn again ends too near the pallet: not ``failed`` but ``cancelled``, and as silent before."""
    r = press_rig()
    near_and_off_the_line(r)
    r.loop._go_back_m = lambda *a: 0.0  # noqa: SLF001
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=8000)
    assert r.loop.relook_last["why"] == "b_fork_clearance", r.loop.relook_last


@pytest.mark.parametrize("again", [False, True])
def test_no_way_to_the_pallet_is_told_and_waited_for(monkeypatch, again):
    """UBAI 1174103: the approach ended ``failed`` and the truck stood there with nothing said until the time ran out. Since
    2026-12-29 the job waits for a way (docs/plans/2026-12-29-goes-on-when-cleared.md), the why on the page."""
    r = press_rig()
    put(r)
    if again:
        pressed(r)
        arrived_again(r, 1)
        off_the_line(r, 0.05)
        run_until(r, lambda: "going" in notes(r), limit=8000)
    r.plan.status, r.plan.approach = "approach:invalid_start", None
    monkeypatch.setattr(Plan, "success", property(lambda self: self.status == "success"))
    if not again:
        pressed(r)
    said = lambda: (r.loop.real_status(r.now)["prepare_wait"] or {}).get("no_way")  # noqa: E731
    run_until(r, said, limit=4000)
    assert said()["status"] == "approach:invalid_start"
    n = len(r.loop.session.results)
    r.tick(3000)  # a minute
    assert said()["tries"] >= 5 and "person" not in notes(r) and len(r.loop.session.results) == n


def test_an_approach_that_stopped_on_its_way_is_drawn_again_from_there(monkeypatch):
    """UBAI 1174084: the approach stood out 2.8 cm before a gear change, and the joined start ended with it."""
    r = press_rig()
    put(r)
    pressed(r)
    done = inject(r, monkeypatch, "no_progress", phase="approach")
    assert arrived_again(r, 2) == ["cusp_off_tolerance", "approach_only_done"] and done
    assert goes_in(r, 3) == "complete"


def test_stopped_again_and_again_with_no_ground_gained_the_person_is_called(monkeypatch):
    from forklift_core.live import real_loop

    monkeypatch.setattr(real_loop, "GO_WAY_S", 5.0)
    monkeypatch.setattr(real_loop, "GO_NEARER_M", 100.0)  # nothing counts as nearer
    r = press_rig()
    put(r)
    pressed(r)
    for n in range(1, 6):
        inject(r, monkeypatch, "no_progress", phase="approach")
        run_until(r, lambda n=n: len(r.loop.session.results) >= n or notes(r)[-1:] == ["person"], limit=8000)
        r.tick(5)
        if notes(r)[-1:] == ["person"]:
            break
    assert r.loop.relook_last["why"] == "cusp_off_tolerance" and n >= 2, r.loop.relook_last


def test_the_next_job_counts_the_ground_gained_from_its_own_start(monkeypatch):
    """Slowed camera mock cam3slow (ws1 32814): the second job's first stop was no nearer than the first job had been
    twenty minutes before, and the person was called at once."""
    r = press_rig()
    way = r.plan
    put(r)
    pressed(r)
    inject(r, monkeypatch, "no_progress", phase="approach")
    run_until(r, lambda: len(r.loop.session.results) >= 1, limit=8000)
    run_until(r, lambda: r.core.commands.status == "running", limit=8000)
    assert r.loop._relook["near"] is not None  # noqa: SLF001 -- the loop's own next start goes on counting
    assert arrived_again(r, 2) == ["cusp_off_tolerance", "approach_only_done"]
    assert goes_in(r, 3) == "complete"
    r.tick(200)
    r.plan = way
    assert ask(r, "rearm")[0]["t"] == "ack"
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.commands.status == "running", limit=8000)
    assert r.loop._relook["goes_on"] and r.loop._relook.get("near") is None  # noqa: SLF001


def test_a_stop_of_the_operators_on_the_way_is_not_gone_on_from():
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.commands.status == "running")
    r.tick(20)
    r.say("stop")
    r.tick(400)
    assert len(r.loop.session.results) <= 1 and notes(r) == []


def test_an_approach_the_loop_itself_latched_calls_the_person_with_its_reason(monkeypatch):
    """Codex: a latch counts as a stop, as the operator's does, and the call was held back with it (UBAI 1174181)."""
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.commands.status == "running")  # nothing has moved: the pallet may be registered at once
    monkeypatch.setattr(r.loop.recognition, "registration_why", lambda view: "vehicle_moved")  # its stand ended with it
    r.loop.permit.latch(r.now, "first_drive_unproven")
    r.tick(200)
    assert notes(r)[-1:] == ["person"] and r.loop.relook_last["why"] == "real:first_drive_unproven", r.loop.relook_last


def test_a_way_outside_the_area_drawn_is_drawn_and_taken_by_the_same_press():
    r = press_rig()
    put(r)
    inside, said = r.core._b_adoption_refusal, []  # noqa: SLF001

    def first_outside(plan, inputs):
        if said:
            return inside(plan, inputs)
        said.append(True)
        b = inputs["b"]
        r.core.b_preview = {"hash": "way", "poses": [], "pallet_id": PID, "area": list(b["area"]), "b_key": b.get("key")}
        return "b_plan_changed"

    r.core._b_adoption_refusal = first_outside  # noqa: SLF001
    pressed(r)
    run_until(r, lambda: r.core.commands.end_reason == "approach_only_done" or notes(r)[-1:] == ["person"], limit=6000)
    assert r.core.commands.end_reason == "approach_only_done", (r.loop.relook_last, r.core.commands.end_reason)
    assert notes(r)[0] == "going" and r.loop._relook["goes_on"]  # noqa: SLF001
    camera_at_the_stand(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in", r.loop.relook_last


def test_a_confirmation_without_it_stops_at_the_stand_as_before():
    r = press_rig()
    put(r)
    pressed(r, goes_on=False)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    r.tick(200)
    assert r.loop.recognition.observe is None or r.loop.recognition.observe["stage"] != "C"
    assert len(r.loop.session.results) == 1 and notes(r) == []


def test_not_read_the_person_is_called_and_one_press_goes_on():
    """Nothing is where it was placed: looked for again and from other stands, then the person, the run still open. The
    pallet put right and looked at once more: in it goes."""
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r, off=1.0)
    r.loop._relook_step = lambda rl: (None, "hull_too_close")  # noqa: SLF001 -- no room to move here
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "person", r.loop.relook_last
    assert len(r.loop.session.results) == 1
    camera_at_the_stand(r)
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID, goes_on=True)
    assert reply["t"] == "ack", reply
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in",), limit=4000)
    answered_until(r, lambda: ended(r) and len(r.loop.session.results) >= 2)
    assert r.loop.session.results[-1]["reason"] == "complete"


def unread_at_the_stand(r, step):
    """Come up by one press, nothing to read there; ``step``: what the next move may be."""
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r, off=1.0)
    if step is not None:
        r.loop._relook_step = lambda rl: step  # noqa: SLF001
    run_until(r, lambda: "waiting" in notes(r) or notes(r)[-1:] == ["person"], limit=4000)
    return notes(r).count("observing")


def test_not_read_from_afar_it_goes_nearer_after_one_look():
    """The truck, 2026-12-28: 21 looks from its first stand, the lens 0.9-1.0 m off, gave 0-2 of 15 frames, the second from
    the same place no better than the first; from 0.27 m nearer 11 of 15 looks gave 8 and more."""
    r = press_rig()
    assert unread_at_the_stand(r, (0.27, None)) == 1, notes(r)
    assert notes(r)[-1] == "waiting" and r.loop.relook_last["step_m"] == 0.27


@pytest.mark.parametrize("step", [(-0.10, None), (None, "blade_way_blocked"), (None, "ahead_unseen")])
def test_with_no_way_nearer_it_looks_once_more_from_there_first(step):
    r = press_rig()
    assert unread_at_the_stand(r, step) >= 2, notes(r)


def test_a_stop_while_it_looks_leaves_the_rest_to_the_person():
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    run_until(r, lambda: notes(r)[-1:] == ["observing"], limit=2000)
    camera_at_the_stand(r)
    r.say("stop")
    r.tick(300)
    assert "gone_in" not in notes(r) and len(r.loop.session.results) == 1, notes(r)


def test_the_operators_own_look_keeps_its_candidates():
    r = press_rig()
    put(r)
    reply, _ = ask(r, "recognize", stage="B", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(80)
    st = r.loop.real_status(r.now)["recognition"]
    assert st["observe"]["status"] == "candidate" and len(st["candidates"]) == 1, st


def called_for(r, off=1.0):
    """At the stand with nothing to read and no room to move: the person is called."""
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r, off=off)
    r.loop._relook_step = lambda rl: (None, "hull_too_close")  # noqa: SLF001
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") == "person", limit=4000)


def test_a_look_of_the_persons_own_after_the_call_moves_nothing():
    r = press_rig()
    called_for(r)
    camera_at_the_stand(r)
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(300)
    assert r.loop.recognition.observe["status"] == "c_result"
    assert notes(r)[-1] == "person" and len(r.loop.session.results) == 1, notes(r)


def test_read_after_a_move_of_its_own_it_goes_in():
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r, off=1.0)
    r.loop._relook_step = lambda rl: (-0.10, None)  # noqa: SLF001
    run_until(r, lambda: "waiting" in notes(r) or notes(r)[-1:] == ["person"], limit=4000)
    assert "waiting" in notes(r), r.loop.relook_last
    x0 = float(r.loop.recognition.handoff["end_odom_rear"][0])
    r.plan = Plan(approach_to=x0 - 0.10)
    r.plan.approach = Path_(x0, x0 - 0.10, -1)
    run_until(r, lambda: "moved" in notes(r) or notes(r)[-1:] == ["person"], limit=4000)
    assert "moved" in notes(r), r.loop.relook_last
    camera_at_the_stand(r)
    run_until(r, lambda: notes(r)[-1] in ("gone_in", "person"), limit=4000)
    assert notes(r)[-1] == "gone_in", r.loop.relook_last


def test_a_stop_between_the_registration_and_the_submit_is_gone_on_from_with_one_press():
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    run_until(r, lambda: r.loop.registration_stage(PID) == "C", limit=4000)
    r.say("stop")
    r.tick(20)
    assert notes(r)[-1] == "person" and len(r.loop.session.results) == 1, notes(r)
    reply, _ = ask(r, "rearm")
    assert reply["t"] == "ack", reply
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID, goes_on=True)
    assert reply["t"] == "ack", reply
    run_until(r, lambda: notes(r)[-1] in ("gone_in", "person"), limit=4000)
    assert notes(r)[-1] == "gone_in", r.loop.relook_last


def test_a_drop_put_elsewhere_while_it_looks_calls_the_person():
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    run_until(r, lambda: notes(r)[-1:] == ["observing"], limit=2000)
    at = r.loop.placement.drop["pose"]
    reply, _ = ask(r, "place", item="drop", id=DROP, pose=[at[0], at[1] + 0.3, at[2]])
    assert reply["t"] == "ack", reply
    camera_at_the_stand(r)
    r.tick(300)
    assert notes(r)[-1] == "person" and r.loop.relook_last["why"] == "drop_changed", notes(r)
    assert len(r.loop.session.results) == 1


def test_without_a_camera_the_status_says_so_until_the_person_goes_without_it():
    r = press_rig()
    r.loop.recognition = None
    put(r)
    assert r.loop.real_status(r.now)["placement"]["camera_missing"] is True
    put(r, camera=False)
    assert r.loop.real_status(r.now)["placement"]["camera_missing"] is False


def test_a_pallet_to_take_without_the_camera_is_that_after_a_restart(tmp_path):
    from forklift_core.live import site_placements as sp

    r = press_rig()
    r.loop.placement._writer = sp.PlacementWriter(tmp_path, "m1")  # noqa: SLF001
    put(r, camera=False)
    r.loop.placement._writer.close()  # noqa: SLF001
    saved, why = sp.read_placements(tmp_path, "m1")
    assert why is None and saved["pallet"]["no_camera"] is True
    r2 = press_rig()
    r2.loop.placement._saved = saved  # noqa: SLF001
    r2.loop.placement._kept.update(saved)  # noqa: SLF001
    r2.loop.placement.restore(r2.loop)
    r2.tick(60)
    assert r2.loop.registration_stage(PID) == "A" and r2.loop.placement.pallet["no_camera"]


def test_a_stand_broken_by_a_slow_tick_before_the_way_is_taken_calls_nobody():
    """UBAI 1174081: 160 ms lost while the way was drawn ended the stand the placed pallet was registered from."""
    r = press_rig()
    put(r)
    inside, said = r.core._b_adoption_refusal, []  # noqa: SLF001

    def first_outside(plan, inputs):
        if said:
            return inside(plan, inputs)
        said.append(True)
        b = inputs["b"]
        r.core.b_preview = {"hash": "way", "poses": [], "pallet_id": PID, "area": list(b["area"]), "b_key": b.get("key")}
        r.loop._span_base["bad"] = True  # noqa: SLF001 -- the stand ends with nothing moved, and the next one begins
        return "b_plan_changed"

    r.core._b_adoption_refusal = first_outside  # noqa: SLF001
    pressed(r)
    was = r.loop.recognition.registration.register_serial
    run_until(r, lambda: r.core.commands.end_reason == "approach_only_done" or notes(r)[-1:] == ["person"], limit=6000)
    assert r.core.commands.end_reason == "approach_only_done", (r.loop.relook_last, r.core.commands.end_reason)
    assert r.loop.recognition.registration.register_serial == was  # nothing has moved: the same stand
    camera_at_the_stand(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in", r.loop.relook_last


def stand_broken_while_the_way_is_drawn(r, moved_m=0.0):
    """The stand's record ends after the submit and before the first frame of the way is written."""
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.commands.status in r.loop.MISSION_ACTIVE)
    assert not moving_drives(r)
    r.loop._span_base["bad"] = True  # noqa: SLF001
    if moved_m:
        fz = r.loop.recognition.registration.result.frozen
        object.__setattr__(fz, "start_ref_odom", (fz.start_ref_odom[0] - moved_m, *fz.start_ref_odom[1:]))


def test_a_stand_whose_record_broke_while_the_way_was_drawn_is_still_the_same_stand():
    """UBAI 1174181: half a second lost while a slow computer planned ended the stand on record; the truck had not moved, and
    the way's first frame ended the run (``rec_write:stop_changed``)."""
    r = press_rig()
    stand_broken_while_the_way_is_drawn(r)
    run_until(r, lambda: ended(r), limit=6000)
    assert r.core.commands.end_reason == "approach_only_done", r.core.commands.end_reason


def test_a_truck_moved_while_the_way_was_drawn_does_not_take_it():
    r = press_rig()
    stand_broken_while_the_way_is_drawn(r, moved_m=0.03)
    run_until(r, lambda: ended(r), limit=6000)
    assert "rec_write:stop_changed" in str(r.core.commands.end_reason) and not moving_drives(r)


def record_lapses(r):
    """Half a second lost: the STATEs come late, the stand is not shown for a moment, and the wheels have not turned."""
    r.loop.stand_since_ns = None
    r.loop._span_base["bad"] = True  # noqa: SLF001


def test_a_stand_not_shown_for_a_moment_does_not_end_the_step_the_loop_takes():
    """UBAI 1174251, 1174252: ``rec_write:relook:handoff_gone`` before the step's first frame."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r, off=1.0)
    r.loop._relook_step = lambda rl: (0.15, None)  # noqa: SLF001
    run_until(r, lambda: r.loop.recognition.handoff is not None)
    x0 = float(r.loop.recognition.handoff["end_odom_rear"][0])
    r.plan = Plan(approach_to=x0 + 0.15)
    r.plan.approach = Path_(x0, x0 + 0.15, 1)
    run_until(r, lambda: "submitted" in notes(r) or notes(r)[-1:] == ["person"], limit=8000)
    record_lapses(r)
    run_until(r, lambda: "moved" in notes(r) or notes(r)[-1:] == ["person"], limit=8000)
    assert notes(r)[-1] != "person", r.loop.relook_last
    assert r.core.hooks.rear()[0] == pytest.approx(x0 + 0.15, abs=0.03)


def test_a_stand_not_shown_for_a_moment_does_not_end_the_way_in():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    run_until(r, lambda: "gone_in" in notes(r) or notes(r)[-1:] == ["person"], limit=4000)
    before = len(moving_drives(r))
    assert r.loop.frozen.kind == "C" and r.core.commands.status in r.loop.MISSION_ACTIVE
    record_lapses(r)
    run_until(r, lambda: len(moving_drives(r)) > before or len(r.loop.session.results) >= 2, limit=4000)
    assert goes_in(r, 2) == "complete"


def test_what_a_confirmation_would_bind_is_not_worked_out_again_while_the_truck_drives():
    """UBAI 1174183: at every status, 5 ms of a 20 ms cycle, and the slow cycles let go of the board."""
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: r.core.commands.status == "running")
    before, asked, inputs = r.loop.real_status(r.now)["b_confirm"], [], r.loop._b_inputs_for  # noqa: SLF001
    r.loop._b_inputs_for = lambda *a: asked.append(a) or inputs(*a)  # noqa: SLF001
    r.tick(40)
    assert r.core.commands.status == "running"
    assert r.loop.real_status(r.now)["b_confirm"] == before and asked == []
    arrived_again(r, 1)
    r.tick(5)
    r.loop.real_status(r.now)
    assert asked  # with nothing under way it is drawn from where things are now


def test_an_approach_of_the_loops_own_that_ends_before_its_record_is_made_calls_the_person():
    """Codex: taken, and ended while the record was still the one that asked for it."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.05, 3.0)
    run_until(r, lambda: r.core.commands.status == "running", limit=8000)
    r.loop._relook.update(state="gone_in", step="way")  # noqa: SLF001
    r.loop.permit.latch(r.now, "layer_missing")
    r.tick(200)
    assert notes(r)[-1:] == ["person"] and r.loop.relook_last["why"] == "real:layer_missing", r.loop.relook_last


def test_registered_again_from_where_it_stopped_the_pallets_seen_beside_it_stay():
    """Codex: another registration of the same pallet by the loop itself forgot its neighbours, and with them the room kept to them."""
    r = press_rig()
    put(r)
    rec = r.loop.recognition
    seen = {"pallet_id": PID, "deck_depth_m": 0.3, "face_odom": (1.0, 0.0, 0.0), "deck_width_m": 0.4,
            "correction": (0.0, 0.0, 0.0), "rows": ()}
    rec.others = seen
    assert r.loop.placement.register_from_here(r.loop) is not None and rec.others is seen
    put(r)  # the person's own placement is another place
    assert rec.others is None


def test_the_way_of_a_pallet_the_camera_registered_goes_on_from_a_stop_too(monkeypatch):
    """Codex: only a placed pallet's was registered again; one the camera had read ended at its confirmation."""
    r = press_rig()
    put(r)
    reg = r.loop.recognition.registration
    reg.extra.pop("from_map")  # as read by the camera from this stand
    pressed(r)
    inject(r, monkeypatch, "no_progress", phase="approach")
    run_until(r, lambda: bool(r.loop.session.results), limit=8000)
    run_until(r, lambda: len(r.loop.session.results) >= 2 or notes(r)[-1:] == ["person"], limit=8000)
    assert r.core.commands.end_reason == "approach_only_done", (r.loop.relook_last, r.core.commands.end_reason)


def ended_before_it_moved(r):
    """The way in is submitted and driving is allowed; the truck still stands in front of the pallet as the job ends."""
    put(r)
    pressed(r)
    run_until(r, lambda: len(r.loop.session.results) >= 1, limit=8000)
    camera_at_the_stand(r)
    run_until(r, lambda: notes(r)[-1:] == ["gone_in"] and r.permit.state == "DRIVING", limit=8000)
    assert r.loop.recognition.handoff is not None
    r.loop.permit.latch(r.now, "layer_missing")
    r.tick(200)
    assert [x["reason"] for x in r.loop.session.results] == ["approach_only_done", "real:layer_missing"]


def test_a_way_in_that_ended_before_the_truck_moved_is_started_again_by_one_press():
    """2026-12-26: the stand in front of the pallet was kept, nothing was registered anew, and the press waited for ever."""
    r = press_rig()
    ended_before_it_moved(r)
    beside = r.loop.recognition.others = {"pallet_id": PID, "deck_depth_m": 0.3, "face_odom": (1.0, 0.0, 0.0), "rows": (),
                                          "deck_width_m": 0.4, "correction": (0.0, 0.0, 0.0)}
    assert ask(r, "rearm")[0]["t"] == "ack"
    r.tick(100)
    st = r.loop.real_status(r.now)
    reg = st["recognition"]["registration"]
    assert reg["stage"] == "B" and reg["valid"] and reg["targets_revision"] == st["targets_revision"], reg
    assert st["b_confirm"]["goes_on"] is True and st["recognition_handoff"] is None
    assert r.loop.recognition.others is beside  # Codex: placed again by the page, the pallets seen beside it were forgotten
    r.plan = Plan(approach_to=float(r.core.hooks.rear()[0]) + 0.001)
    n = len(r.loop.session.results)
    pressed(r)
    run_until(r, lambda: len(r.loop.session.results) > n, limit=8000)
    assert goes_in(r, n + 2) == "complete"


@pytest.mark.parametrize("held", ["recovery", "retry", "look"])
def test_with_a_recovery_a_retry_or_a_look_open_the_stand_in_front_of_the_pallet_stays(held):
    """The forks may be in the pallet, or something goes on from there: those keep their own rules."""
    r = press_rig()
    ended_before_it_moved(r)
    assert ask(r, "rearm")[0]["t"] == "ack"
    if held == "recovery":
        r.core.field_recovery = 7
    elif held == "retry":
        r.loop.recognition.c_retry = {"root_serial": 1, "count": 1, "bound_reloc_gen": None, "register_serial": 0}
    else:
        r.loop._relook["state"] = "person"  # noqa: SLF001
    assert not r.loop.map_registration_due(PID)


def arrived_and_not_handed_over(r):
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    assert r.core.commands.end_reason == "approach_only_done" and r.loop._b_done is not None  # noqa: SLF001


@pytest.mark.parametrize("lost, why", [("wheels", "odometry_broken"), ("place", "relocalized"), ("moved", "handoff_gone")])
def test_a_stand_lost_before_the_look_calls_the_person_at_once(lost, why):
    """UBAI, 2026-12-27: the approach done, its stand dropped for a lost place -- the truck stood for 19 min, nobody told."""
    import dataclasses

    from forklift_core.mcu_link.messages import FaultFlag

    r = press_rig()
    arrived_and_not_handed_over(r)
    if lost == "wheels":
        r.mcu.faults = FaultFlag.ENCODER_JUMP_L
    elif lost == "place":
        view_ = r.loop._rec_view  # noqa: SLF001
        r.loop._rec_view = lambda ns: dataclasses.replace(view_(ns), reloc_key=("moved", 1))  # noqa: SLF001
    else:
        r.loop._b_done["arrival_odom_rear"][0] -= 1.0  # noqa: SLF001
    r.tick(60)
    assert notes(r) == ["person"] and r.loop.relook_last["why"] == why, r.loop.relook_last
    assert r.loop.real_status(r.now)["c_relook"]["state"] == "person"
    if lost == "moved":
        starts_again(r)


def test_a_stand_that_is_never_handed_over_calls_the_person_in_time(monkeypatch):
    r = press_rig()
    arrived_and_not_handed_over(r)
    monkeypatch.setattr(r.loop, "_disarm_confirmed", lambda now_ns: False)
    r.tick(int((rl_mod.RELOOK_HANDOFF_S - 2.0) / 0.02))
    assert notes(r) == []
    r.tick(200)
    assert notes(r) == ["person"] and r.loop.relook_last["why"] == "handoff_not_made"
    starts_again(r)


def starts_again(r):
    """One more press, from where it stands: registered anew by the loop, submitted, and under way."""
    assert ask(r, "rearm")[0]["t"] == "ack"
    r.tick(100)
    st = r.loop.real_status(r.now)
    reg = st["recognition"]["registration"]
    assert reg["stage"] == "B" and reg["valid"] and st["b_confirm"].get("refusal") is None, (reg, st["b_confirm"])
    r.plan = Plan(approach_to=float(r.core.hooks.rear()[0]) + 0.001)
    n = len(r.loop.session.results)
    pressed(r)
    run_until(r, lambda: len(r.loop.session.results) > n)
    assert r.core.commands.end_reason == "approach_only_done", r.core.commands.end_reason


def test_a_stand_dropped_by_the_persons_own_new_place_calls_nobody():
    r = press_rig()
    arrived_and_not_handed_over(r)
    r.spot[0] += 0.3
    put(r)
    r.tick(60)
    assert r.loop._b_done is None and notes(r) == []  # noqa: SLF001


def test_a_page_that_comes_back_on_the_way_is_the_same_operators_and_the_camera_is_read():
    """The truck, 2026-12-28 21:06: the page opened again has a new lease, and at the stand the person was called unread."""
    r = press_rig({"reloc": True})
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    put(r)
    pressed(r)
    run_until(r, lambda: r.permit.state == "DRIVING" and r.core.ms.phase == "approach")
    r.tick(20)
    was = r.arbiter.lease.lease_id
    cut(r)
    r.tick(20)
    back(r)
    run_until(r, lambda: ended(r))
    assert r.core.commands.end_reason == "approach_only_done" and r.arbiter.lease.lease_id != was
    camera_at_the_stand(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in", r.loop.relook_last


@pytest.mark.parametrize("away", [1, 400])  # a tick, 8 s: past the look's own 5 s
def test_a_page_lost_while_the_camera_reads_calls_nobody_and_it_reads_again(away):
    """UBAI 1189051, 2026-12-29: the look ended ``lease_changed`` and the person was called, the same page long back."""
    r = press_rig({"reloc": True})
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    run_until(r, lambda: r.loop.recognition.busy(), limit=4000)
    cut(r)
    r.tick(away)
    assert r.loop.recognition.observe["status"] == "lease_changed" and "person" not in notes(r)
    back(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in", r.loop.relook_last


def reading_at_the_stand(r):
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    run_until(r, lambda: r.loop.recognition.busy(), limit=4000)


def test_the_page_away_as_the_camera_reads_is_told_and_asks_for_its_lease_again():
    """Codex: a lease run out over an open connection is asked for by nobody unless the status says it is waited for."""
    r = press_rig({"reloc": True})
    reading_at_the_stand(r)
    lease = r.arbiter.lease
    r.arbiter._lose_lease(r.now / 1e9, "lease_expired", reserve=True)  # noqa: SLF001
    r.tick(20)
    w = r.loop.real_status(r.now)["operator_wait"]
    assert (w["client_id"], w["look"], w["resume"]) == (lease.client_id, True, False) and 290.0 < w["left_s"] < 300.0
    back(r)
    r.tick(2)
    assert r.loop.real_status(r.now)["operator_wait"] is None
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in", r.loop.relook_last


@pytest.mark.parametrize("apart", [0, 60])
def test_a_lease_given_up_as_the_camera_reads_and_taken_again_starts_nothing(apart):
    """Codex: that is an operator who ended it, not a connection that broke."""
    r = press_rig({"reloc": True})
    reading_at_the_stand(r)
    r.arbiter._lose_lease(r.now / 1e9, "lease_released", reserve=False)  # noqa: SLF001
    if apart:
        r.tick(apart)
        assert r.loop.real_status(r.now)["operator_wait"] is None
    back(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert (r.loop.relook_last["state"], r.loop.relook_last["why"]) == ("person", "lease_changed")


def test_the_page_lost_in_the_look_again_has_it_taken_again_not_the_first_ones_word():
    """Codex: read out of line once, the page gone as it was read again: it backed off by the first read."""
    r = press_rig({"reloc": True})
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.0, 2.9)
    run_until(r, lambda: looks_from_here(r) and r.loop.recognition.busy(), limit=8000)
    camera_at_the_stand(r)
    r.reads.yaw = 0.0
    cut(r)
    r.tick(80)
    back(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") in ("gone_in", "person"), limit=4000)
    assert r.loop.relook_last["state"] == "gone_in" and len(r.loop.session.results) == 1, r.loop.relook_last  # no other way there


def test_a_stop_as_the_page_is_away_waits_no_longer():
    r = press_rig({"reloc": True})
    reading_at_the_stand(r)
    cut(r)
    r.tick(20)
    r.arbiter.stop(r.now / 1e9, "operator")
    r.tick(20)
    assert r.loop.real_status(r.now)["operator_wait"] is None and r.loop.relook_last["state"] == "person"


def test_a_page_that_comes_back_as_another_operators_leaves_the_look_to_the_person():
    r = press_rig({"reloc": True})
    r.arbiter.config = dataclasses.replace(r.arbiter.config, auto_lease_loss="wait")
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    run_until(r, lambda: r.loop.recognition.busy(), limit=4000)
    lease = r.arbiter.lease
    cut(r)
    r.arbiter.lease = dataclasses.replace(lease, client_id="another", lease_id="another-1")
    r.tick(20)
    assert r.loop.relook_last["state"] == "person" and r.loop.relook_last["why"] == "lease_changed", r.loop.relook_last


def test_another_operators_lease_is_not_the_one_that_started():
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    r.arbiter.lease = dataclasses.replace(r.arbiter.lease, client_id="another", lease_id="another-1")
    assert r.loop._relook_why(r.loop._relook, r.now) == "lease_changed"  # noqa: SLF001


def test_what_the_last_job_read_is_not_this_ones(monkeypatch):
    r = press_rig()
    put(r)
    r.loop.recognition.observe = {"observe_id": 5, "stage": "C", "status": "c_result", "relook": True, "frames": 0}
    pressed(r)
    monkeypatch.setattr(r.loop, "_relook_why", lambda rl, now: "relocalized")
    run_until(r, lambda: ended(r))
    r.tick(300)
    assert r.loop.relook_last["state"] == "person" and r.loop.relook_last["why"] == "recognize:relocalized", r.loop.relook_last


# --- the map a little late at the way in, and a press after it (docs/plans/2026-12-29-asked-again-after-a-refusal.md) ---
def late_map_at_the_way_in(r, monkeypatch, seconds, why="slam:stale"):
    """The camera has read the pallet and the way in is asked for; from the first asking on ``why`` holds for ``seconds``."""
    from forklift_core.live import real_loop as rl_

    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    ready, since = rl_.ra.auto_ready_refusal, []

    def refusal(now_ns, stage, ev, **kw):
        got = ready(now_ns, stage, ev, **kw)
        rl = r.loop._relook  # noqa: SLF001
        if stage != "submit" or rl is None or rl.get("state") != "going" or rl.get("step") != "in":
            return got
        since.append(now_ns) if not since else None
        return why if now_ns - since[0] < seconds * 1e9 else got

    monkeypatch.setattr(rl_.ra, "auto_ready_refusal", refusal)
    run_until(r, lambda: notes(r)[-1:] in (["gone_in"], ["person"]), limit=8000)
    return since


@pytest.mark.parametrize("why", ["slam:stale", "slam:mode_holding", "snapshot:scan_stale"])
@pytest.mark.parametrize("seconds", [0.05, 1.0, 25.0])
def test_a_map_late_for_a_while_at_the_way_in_is_waited_for(monkeypatch, seconds, why):
    """Mock, 2026-12-29: 0.2 s of it called the person, and the presses after it were refused for 300 s."""
    r = press_rig()
    assert late_map_at_the_way_in(r, monkeypatch, seconds, why)
    assert notes(r)[-1] == "gone_in", r.loop.relook_last


def test_a_map_that_stays_late_calls_the_person_with_its_reason(monkeypatch):
    r = press_rig()
    late_map_at_the_way_in(r, monkeypatch, 40.0)
    assert notes(r)[-1] == "person" and r.loop.relook_last["why"] == "not_ready:slam:stale"


@pytest.mark.parametrize("seen", ["off", "aside"])
def test_pressed_again_after_the_way_in_was_refused_a_look_that_needs_a_move_comes_up_anew(monkeypatch, seen):
    """What the camera read is registered already, and a move of the approach's own registration would be refused at each press."""
    r = press_rig()
    late_map_at_the_way_in(r, monkeypatch, 40.0)
    r.tick(int(35 / 0.02))  # long after the refused start was asked for
    n = len(r.loop.session.results)
    if seen == "off":
        camera_at_the_stand(r, off=1.0)  # not read where it was
    else:
        off_the_line(r, 0.06)
    r.loop._relook_step = lambda rl: (0.10, None)  # noqa: SLF001
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID, goes_on=True)
    assert reply["t"] == "ack", reply
    k = len(notes(r))
    r.plan = Plan(approach_to=float(r.core.hooks.rear()[0]) + 0.001)
    run_until(r, lambda: len(r.loop.session.results) > n or "person" in notes(r)[k:], limit=8000)
    assert "person" not in notes(r)[k:], r.loop.relook_last
    assert goes_in(r, n + 2) == "complete"


# --- whatever the loop was at when it called the person, the press after it gets the truck on (lead 2026-12-29) ---
def presses_as_the_page(r):
    """operate.js: a stop of the loop's own is let go of, then "look and go in" in front of the pallet, "start" elsewhere. What
    the truck answered."""
    if r.loop.link.a.mode == "STOPPED":
        ask(r, "rearm")
        r.tick(20)
    if r.loop.real_status(r.now)["recognition_handoff"] is not None:
        return ask(r, "recognize", stage="C", pallet_id=PID, goes_on=True)[0]
    st = r.loop.real_status(r.now)
    reply, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=st["targets_revision"], register_serial=st["register_serial"],
                   still_serial=st["still_serial"], b_key=(st["b_confirm"] or {}).get("key"), relook=True, goes_on=True)
    return reply if reply["t"] != "ack" else submit_(r, st["targets_revision"], register_serial=st["register_serial"])


def called_at(r, when, monkeypatch, why="slam:stale", for_s=40.0):
    """The person called with the joined start at ``when``, by what does it there: a map late for ``for_s`` at a submit, a refusal
    of what is asked, a mission that ended."""
    from forklift_core.live import real_loop as rl_

    def rl():
        return r.loop._relook or {}  # noqa: SLF001

    submits = {"the way asked": ("going", "way"), "the move asked": ("submitted", None), "the way in asked": ("going", "in")}
    if when in submits:
        state, step = submits[when]
        ready, since = rl_.ra.auto_ready_refusal, []

        def refusal(now_ns, stage, ev, **kw):
            got = ready(now_ns, stage, ev, **kw)
            if stage != "submit" or rl().get("state") != state or step not in (None, rl().get("step")):
                return got
            since.append(now_ns) if not since else None
            return why if now_ns - since[0] < for_s * 1e9 else got

        monkeypatch.setattr(rl_.ra, "auto_ready_refusal", refusal)
    refused = {"registering": "pallet_register", "confirming": "operator_start"}.get(when)
    if refused:
        real, broken = r.loop._real_request_, [True]  # noqa: SLF001
        monkeypatch.setattr(r.loop, "_real_request_", lambda kind, msg, **kw: (
            ("for a test", {}) if broken and kind == refused and rl().get("step") == "in" else real(kind, msg, **kw)))
    if when == "the way taken":  # the layer goes missing as it prepares, before the mission's own record is made (``_tick_auto``)
        judge = r.loop._attempt_judge  # noqa: SLF001

        def missing(now_ns, t):
            judge(now_ns, t)
            if rl().get("state") in ("going", "gone_in") and rl()["step"] == "way" and r.core.commands.status == "accepted" and r.loop.frozen is None:
                r.loop._emergency(now_ns, "prepare:layer:missing")  # noqa: SLF001
                r.loop._end_now(now_ns, "prepare:layer:missing")  # noqa: SLF001

        monkeypatch.setattr(r.loop, "_attempt_judge", missing)
    if when == "not read":
        r.loop._relook_step = lambda rl: (None, "hull_too_close")  # noqa: SLF001
    for _ in range(20000):
        r.tick()
        if when == "moving" and rl().get("state") == "moving" and r.permit.state == "DRIVING":
            r.loop.permit.latch(r.now, "layer_missing")
        if when == "moved" and rl().get("state") == "moved" and "person" not in notes(r):
            r.loop._relook_person(rl(), "handoff_not_made")  # noqa: SLF001
        if notes(r)[-1:] == ["person"]:
            break
    assert notes(r)[-1:] == ["person"], (notes(r), r.loop.relook_last)
    why_ = {"not read": "hull_too_close", "moving": "layer_missing", "moved": "handoff_not_made", "registering": "for a test",
            "confirming": "for a test", "the way taken": "prepare:layer:missing"}.get(when, why)
    assert why_ in r.loop.relook_last["why"], (r.loop.relook_last["why"], [x["reason"] for x in r.loop.session.results])  # by what was meant to, there
    if refused:
        broken.clear()


WHEN = ["not read", "the move asked", "moving", "moved", "registering", "confirming", "the way in asked", "the way asked", "the way taken"]


@pytest.mark.parametrize("then", ["read", "a move first", "out of line"])
@pytest.mark.parametrize("when", WHEN)
def test_the_press_after_the_person_was_called_goes_on_whatever_was_going_on(when, then, monkeypatch):
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2  # the truck's
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    r.loop._relook_step, stand = lambda rl: (0.10, None), float(r.core.hooks.rear()[0])  # noqa: SLF001

    def the_way_on():
        x = float(r.core.hooks.rear()[0])
        to = max(x + 0.02, stand + 0.10)  # no nearer the pallet than one move takes it
        r.plan = Plan(approach_to=to)
        r.plan.approach = Path_(x, to, 1)

    if when in ("the way asked", "the way taken"):
        off_the_line(r, 0.10)
    else:
        camera_at_the_stand(r, off=1.0 if when in ("not read", "the move asked", "moving", "moved") else 0.0)
    if when in ("the move asked", "moving", "moved", "the way asked", "the way taken"):
        the_way_on()
    called_at(r, when, monkeypatch)
    r.loop._relook_step = lambda rl: (0.10, None)  # noqa: SLF001
    r.tick(int(35 / 0.02))  # nobody comes for a while: no clock of what went on before is left running
    n, said, k = len(r.loop.session.results), [r.loop.relook_last["why"]], 0
    for _ in range(2):
        camera_at_the_stand(r, off=1.0 if then == "a move first" else 0.0, side=0.10 if then == "out of line" else 0.0)
        if then != "read" or r.loop.real_status(r.now)["recognition_handoff"] is None:
            the_way_on()
        k = len(notes(r))
        reply = presses_as_the_page(r)
        said.append(reply["t"] if reply["t"] == "ack" else reply["reason"])
        if reply["t"] != "ack":
            r.tick(100)
            continue
        run_until(r, lambda: len(r.loop.session.results) > n or "person" in notes(r)[k:] or "gone_in" in notes(r)[k:], limit=6000)
        said.append((notes(r)[k:], (r.loop.relook_last or {}).get("why")))
        break  # one press that was taken is enough
    assert "ack" in said and "person" not in notes(r)[k:], said
    camera_at_the_stand(r)
    r.reads.yaw = 0.0
    answered_until(r, lambda: (ended(r) and r.loop.session.results[-1]["reason"] == "complete") or notes(r)[k:][-1:] == ["person"])
    assert r.loop.session.results[-1]["reason"] == "complete", (
        said, notes(r)[k:], (r.loop.relook_last or {}).get("why"), [x["reason"] for x in r.loop.session.results], r.plan is not None,
        r.loop.real_status(r.now)["b_confirm"])


def test_a_look_pressed_for_that_its_stand_breaks_off_is_looked_again(monkeypatch):
    """The loop's own look was asked anew after a moment without frames; the person's ended with it."""
    r = press_rig()
    late_map_at_the_way_in(r, monkeypatch, 40.0)
    n = len(r.loop.session.results)
    r.tick(50)
    assert presses_as_the_page(r)["t"] == "ack"
    k = len(notes(r))
    r.loop.recognition.observe["status"] = "frames_short"
    r.loop.recognition._collector = None  # noqa: SLF001
    run_until(r, lambda: len(r.loop.session.results) > n or notes(r)[k:][-1:] in (["person"], ["gone_in"]), limit=8000)
    assert notes(r)[-1] == "gone_in", (notes(r)[k:], r.loop.relook_last)


@pytest.mark.parametrize("then", ["read", "out of line"])
def test_the_way_in_ended_before_it_began_a_press_starts_anew(then):
    """The start was taken and the obstacle layer went missing before the arming: the job is over, and the page has its start."""
    r = press_rig()
    r.core.options.real_b_back_off_m = 1.2  # the truck's
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    run_until(r, lambda: notes(r)[-1:] == ["gone_in"])
    r.loop.permit.latch(r.now, "layer_missing")
    n = len(r.loop.session.results)
    r.tick(int(35 / 0.02))
    x, k, said = float(r.core.hooks.rear()[0]), len(notes(r)), []
    camera_at_the_stand(r, side=0.10 if then == "out of line" else 0.0)
    if then == "out of line" or r.loop.real_status(r.now)["recognition_handoff"] is None:
        r.plan = Plan(approach_to=x + 0.02)
        r.plan.approach = Path_(x, x + 0.02, 1)
    for _ in range(2):
        reply = presses_as_the_page(r)
        said.append(reply["t"] if reply["t"] == "ack" else reply["reason"])
        if reply["t"] == "ack":
            break
        r.tick(100)
    assert "ack" in said, (said, r.loop.session.results[-1])
    run_until(r, lambda: len(r.loop.session.results) > n + 1 or notes(r)[k:][-1:] in (["person"], ["gone_in"]), limit=8000)
    camera_at_the_stand(r)
    answered_until(r, lambda: (ended(r) and r.loop.session.results[-1]["reason"] == "complete") or notes(r)[k:][-1:] == ["person"])
    assert r.loop.session.results[-1]["reason"] == "complete", (said, notes(r)[k:], r.loop.relook_last, r.loop.session.results[-2:])


@pytest.mark.parametrize("seconds", [3.0, 60.0])
def test_a_stand_that_does_not_settle_is_told(seconds, monkeypatch):
    """The first look could not be asked for: waited for, and after 30 s the person is told, never a truck standing without a word."""
    r = press_rig()
    put(r)
    pressed(r)
    real, since = r.loop._real_request_, []  # noqa: SLF001

    def request(kind, msg, **kw):
        since.append(r.now) if kind == "recognize" and not since else None
        return ("not_still", {}) if kind == "recognize" and r.now - since[0] < seconds * 1e9 else real(kind, msg, **kw)

    monkeypatch.setattr(r.loop, "_real_request_", request)
    run_until(r, lambda: ended(r))
    camera_at_the_stand(r)
    run_until(r, lambda: notes(r)[-1:] in (["person"], ["gone_in"]))
    if seconds < 30.0:
        assert notes(r)[-1] == "gone_in", r.loop.relook_last
        return
    assert r.loop.relook_last["why"] == "recognize:not_still" and r.now - since[0] < 32e9, r.loop.relook_last
    r.tick(int(35 / 0.02))
    camera_at_the_stand(r)
    assert presses_as_the_page(r)["t"] == "ack"
    answered_until(r, lambda: ended(r) and r.loop.session.results[-1]["reason"] == "complete")


def test_a_move_not_taken_for_one_sample_of_the_stand_is_asked_again(monkeypatch):
    """Codex: asked again for a late scan, one tick without the stand confirmed called the person at once."""
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    r.loop._relook_step = lambda rl: (0.10, None)  # noqa: SLF001
    camera_at_the_stand(r, off=1.0)
    x = float(r.core.hooks.rear()[0])
    r.plan = Plan(approach_to=x + 0.10)
    r.plan.approach = Path_(x, x + 0.10, 1)
    submit, left = r.loop.link.a.internal_submit, ["not_stopped", "no_feedback:rear_axle_speed"]
    monkeypatch.setattr(r.loop.link.a, "internal_submit", lambda *a, **kw: left.pop(0) if left else submit(*a, **kw))
    run_until(r, lambda: notes(r)[-1:] in (["person"], ["moved"]), limit=8000)
    assert notes(r)[-1] == "moved" and not left, r.loop.relook_last


def test_reads_from_farther_off_begin_anew_with_a_press():
    """Codex: two reads spent before the call left one for the press after it."""
    r = press_rig()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    rl = r.loop._relook  # noqa: SLF001
    rl.update(reads=2, reading=7)
    r.loop._relook_person(rl, "not_read_back")  # noqa: SLF001
    r.tick(50)
    assert presses_as_the_page(r)["t"] == "ack"
    assert not rl.get("reads") and not rl.get("reading")
