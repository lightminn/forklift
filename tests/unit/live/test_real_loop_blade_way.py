"""What stands where the fork blades will pass, in the loop (plan 2026-12-21-recognition-start-over-refusal 2.2-2.3):
judged on the adopted path and once more from the stand before the insert; and the fork fit judged only as deep as the
forks go."""
import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest
from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import FACE_AHEAD_M, c_rig, c_submitted
from test_real_loop_c_observe import N_C

from forklift_core.live import c_region as cr
from forklift_core.live import real_recognition as rr
from forklift_core.live.recognition_worker import c_gate
from forklift_core.perception import bundled_decision as bd
from forklift_core.perception.pallet_geometry import target_insertion_depth_m


@pytest.fixture(autouse=True)
def c_open(monkeypatch):
    monkeypatch.setattr(rr, "C_MISSION_OPEN", True)


SAW = ((200, 0.0, 0, ()), (200, 0.0, 0, ()))


def _block(x, y, n=20):
    return np.random.default_rng(0).uniform(-0.004, 0.004, (n, 2)) + (x, y)


def _legs(x):
    """The pallet's own legs at the blades' height, beside and between the blades: 150 returns."""
    p = np.random.default_rng(1).uniform(-0.01, 0.01, (150, 2))
    return p + (x + 0.02, 0.0) + np.where(np.arange(150)[:, None] % 2, (0.0, 0.0), (0.0, 0.19))


def _rig(thing=None, saw=SAW, frames=range(N_C)):
    """The C rig whose C reads carry the returns at the blades' height; ``thing``: (x past the face, y) in ``frames``."""
    r = c_rig()

    def read(fr, spec, stage, params, through):
        got = r.reads(fr, spec, stage, params, through)
        if stage != "C":
            return got
        out = []
        for k, f in enumerate(got):
            low = _legs(FACE_AHEAD_M)
            if thing is not None and k in frames:
                low = np.vstack((low, _block(FACE_AHEAD_M + thing[0], thing[1])))
            out.append(dataclasses.replace(f, low=low, entries=tuple(dataclasses.replace(e, blockage=saw)
                                                                     for e in f.entries)))
        return out

    r.loop.recognition.worker = rr.SyncWorker(read=read)
    return r


def _blade(r, k=0):
    from forklift_core.live import fork_trial as ft

    return float(ft.NOMINAL_REAL_FORK["blades"][k][0])


# --- the adoption ----------------------------------------------------------------------------------------------------
def _adopted(r):
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    return r


def test_a_clear_way_is_adopted_without_a_word():
    r = _adopted(_rig())
    assert not ended(r), r.core.commands.end_reason
    way = r.core.c_plan["adoption"]["blade_way"]
    assert way["why"] is None and way["warning"] is None and way["seen"] == N_C and way["points"] == [0] * N_C


@pytest.mark.parametrize("k", [0, 1])
def test_a_thing_in_a_pocket_on_the_blades_path_is_not_adopted(k):
    r = _rig()
    y = _blade(r, k)
    r = _rig((0.05, y))
    c_submitted(r)
    run_until(r, lambda: ended(r), limit=600)
    assert r.core.commands.end_reason == "blade_way_blocked", stages(r)
    assert "insert" not in stages(r)


@pytest.mark.parametrize("dx, dy, frames", [(0.05, None, (0, 1)),   # in two of the frames only
                                            (0.27, None, range(N_C)),  # deeper than the forks go
                                            (0.05, 0.0, range(N_C))])  # between the blades
def test_a_thing_the_blades_do_not_meet_does_not_stop_the_mission(dx, dy, frames):
    r = _rig()
    r = _adopted(_rig((dx, _blade(r) if dy is None else dy), frames=frames))
    assert not ended(r), r.core.commands.end_reason


def test_pockets_not_seen_into_go_on_with_a_warning():
    r = _adopted(_rig(saw=((5, 0.0, 0, ()), (200, 0.0, 0, ()))))
    assert not ended(r), r.core.commands.end_reason
    assert "blade_way_unseen" in r.core.c_plan["adoption"]["warnings"]


# --- just before the insert ------------------------------------------------------------------------------------------
class Look:
    """``rounds``: per ask, None (nothing ever comes), a reason, or the frames' returns made at the stand."""

    def __init__(self, r, rounds):
        self.r, self.rounds, self.asked, self.polls = r, list(rounds), [], 0

    def start(self, t0_ns, n):
        self.asked.append((t0_ns, n))
        self.polls = 0

    def poll(self, now_ns):
        assert self.r.core.ms.phase in ("approach", "insert")
        self.polls += 1
        got = self.rounds[min(len(self.asked), len(self.rounds)) - 1]
        if got is None or self.polls < 3:
            return None
        return got if isinstance(got, str) else (got, [True] * len(got), now_ns)


def _at_the_stand(r, rounds):
    look = r.loop.recognition.s.way_look = Look(r, rounds)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    return look


def _stand_frames(r, things):
    """Frames from the approach end, where the tips stand 0.30 m before the face; ``things``: which show the thing."""
    g = r.core.geometry
    face = g.axle_to_fork_tip_m + 0.30 - float(r.loop.recognition.s.rear_offset_m)
    return [np.vstack((_legs(face), _block(face + 0.05, _blade(r)))) if t else _legs(face) for t in things]


def test_a_clear_second_look_lets_the_insert_go_on():
    r = _rig()
    look = _at_the_stand(r, [_stand_frames(r, [0] * 5)])
    assert r.core.ms.phase == "insert", r.core.commands.end_reason
    way = r.core.state["c_mission"]["transition"]["blade_way"]
    assert (way["look"], way["seen"], way["why"], way["warning"]) == ("looked", 5, None, None)
    assert len(look.asked) == 1 and look.asked[0][1] == 5


@pytest.mark.parametrize("second, why", [([0] * 5, None), ([0, 0, 1, 0, 0], None), ([1] * 5, "blade_way_blocked")])
def test_a_thing_seen_once_is_looked_at_again_and_half_of_the_ten_stop_it(second, why):
    r = _rig()
    look = _at_the_stand(r, [_stand_frames(r, [0, 1, 0, 0, 0]), _stand_frames(r, second)])
    assert len(look.asked) == 2 and look.asked[1][0] > look.asked[0][0]
    if why is None:
        assert r.core.ms.phase == "insert", r.core.commands.end_reason
    else:
        run_until(r, lambda: r.loop.session.results, limit=2000)
        assert [(e["outcome"], e["reason"]) for e in r.loop.session.results] == [("cancelled", why)]
        assert "insert" not in stages(r) and r.core.field_recovery is None  # cargo free


def test_a_thing_in_one_frame_is_looked_at_again_though_the_frames_agree_on_thin_returns_elsewhere():
    """Codex 2026-12-28: ten returns at one place in all five frames hid the thing one frame had, and no more were taken."""
    r = _rig()
    first = _stand_frames(r, [1, 0, 0, 0, 0])
    g = r.core.geometry
    thin = _block(g.axle_to_fork_tip_m + 0.30 - float(r.loop.recognition.s.rear_offset_m) + 0.12, _blade(r, 1), 10)
    look = _at_the_stand(r, [[np.vstack((f, thin)) for f in first], _stand_frames(r, [1] * 5)])
    assert len(look.asked) == 2
    run_until(r, lambda: r.loop.session.results, limit=2000)
    assert [e["reason"] for e in r.loop.session.results] == ["blade_way_blocked"]


@pytest.mark.parametrize("got, look", [(None, "timeout"), ("no_reader", "no_reader"), ("failed:X", "failed:X"),
                                       ([None] * 5, "looked")])
def test_no_second_look_is_a_warning_not_a_stop(got, look):
    r = _rig()
    _at_the_stand(r, [got])
    assert r.core.ms.phase == "insert", r.core.commands.end_reason
    cm = r.core.state["c_mission"]
    assert cm["transition"]["blade_way"]["look"] == look and "blade_way_unseen" in cm["warnings"]


# --- C's own gate, and the depth of the fit --------------------------------------------------------------------------
@pytest.mark.parametrize("blocked, frames, why", [(0, 15, None), (1, 15, None), (7, 15, None),
                                                  (8, 15, "opening_blocked"), (1, 1, "opening_blocked"),
                                                  (1, 2, None), (0, 0, None)])
def test_c_refuses_an_opening_blocked_in_most_of_the_frames_only(blocked, frames, why):
    rows = [(k, k < blocked, ()) for k in range(frames)]
    assert c_gate(SimpleNamespace(blockage=rows)) == why
    # a clean read beside the blocked one in the same frame does not outvote it
    assert bd.mostly_blocked(rows + [(k, False, ()) for k in range(blocked)]) is (why is not None)


def test_the_fit_is_judged_as_deep_as_the_forks_go_not_the_whole_deck():
    r = _rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    # the truck's nominal fit reaches the whole deck (``nominal_fork_fit``); the rig's stops at 0.20 m
    fit = rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, depth_line_m=0.30)
    assert fit.basis == "nominal"
    got = r.loop._c_fit(0.03)
    g = r.core.geometry
    deep = target_insertion_depth_m(0.30, g.carriage_limit_m, g.insertion_reserve_m)
    assert got.depth_line_m == pytest.approx(deep + 0.03)
    assert got.depth_line_m < fit.depth_line_m
    rec_.s.fork_fit = dataclasses.replace(fit, basis="trial")
    assert r.loop._c_fit(0.03) is rec_.s.fork_fit  # a measured trial keeps its own line
    # a yaw the whole deck's depth refused fits as deep as the forks really go
    tilt = 0.03
    room = {"m_eff_m": 1.1 * math.tan(tilt) * got.depth_line_m}
    at = {"rear": (-1.4, -1.4 * math.tan(tilt), tilt), "face": (0.0, 0.0, 0.0), "recog": (0.0, 0.0, 0.0)}
    assert cr.fit_check(dataclasses.replace(fit, **room), **at)["why"] is not None
    assert cr.fit_check(dataclasses.replace(got, **room), **at)["why"] is None


# --- Codex stage-2 review round 1 -----------------------------------------------------------------------------------
def test_a_thing_is_counted_however_few_returns_the_frame_has_else():
    """P1-2: frames that saw too little of the legs to call the way clear still stop on what they did see."""
    r = _rig()
    g = r.core.geometry
    face = g.axle_to_fork_tip_m + 0.30 - float(r.loop.recognition.s.rear_offset_m)
    alone = [_block(face + 0.05, _blade(r), 24)] * 5
    _at_the_stand(r, [alone, alone])
    run_until(r, lambda: r.loop.session.results, limit=2000)
    assert [e["reason"] for e in r.loop.session.results] == ["blade_way_blocked"]


def test_a_clear_look_gone_stale_while_waiting_is_taken_again():
    """P1-3: the truck waited after the look (an operator, the layer); the insert asks for new frames first, and
    after ``WAY_LOOK_AGAIN`` such looks it goes on."""
    r = _rig()
    look = r.loop.recognition.s.way_look = Look(r, [_stand_frames(r, [0] * 5), _stand_frames(r, [0] * 5)])
    c_submitted(r)
    orig = r.loop._c_way_before_insert
    held = {"n": 0}

    def late(now_ns, tip, record):
        got = orig(now_ns, tip, record)
        if got is None and not held["n"]:  # looked: a few seconds go by before the insert
            held["n"] += 1
            r.loop._c_way["at_ns"] -= int(3e9)
            return "wait:held"
        return got

    r.loop._c_way_before_insert = late
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert", r.core.commands.end_reason
    assert len(look.asked) == 2


def test_the_adoption_carries_the_points_with_the_registration_s_own_correction():
    """P1-4: a C registered again under a new correction plans to the new pose; the way is judged with it."""
    r = _rig((0.05, _blade(_rig()) + 0.30))  # 0.30 m beside the left blade's way as observed
    r = _adopted(r)
    assert not ended(r), r.core.commands.end_reason
    rec_ = r.loop.recognition
    reg = rec_.registration
    assert tuple(reg.correction) == (0.0, 0.0, 0.0)
    blades, g = rec_.s.fork_blades, r.core.geometry
    assert r.loop._c_way_adopted(r.plan, blades, g)["why"] is None
    # registered again under a correction that carries the odom points 0.30 m right: onto the blade's way
    rec_.registration = dataclasses.replace(reg, correction=(0.0, -0.30, 0.0))
    assert r.loop._c_way_adopted(r.plan, blades, g)["why"] == "blade_way_blocked"


def test_the_fit_depth_follows_tips_already_past_the_target():
    """P2-6: at the insert end with the tips past the target, the line is where they are, not the target."""
    r = _rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, depth_line_m=0.30)
    g = r.core.geometry
    deep = target_insertion_depth_m(0.30, g.carriage_limit_m, g.insertion_reserve_m)
    face = (0.0, 0.0, 0.0)
    at = lambda d: (d - g.axle_to_fork_tip_m, 0.0, 0.0)  # noqa: E731 -- the tips ``d`` behind the face
    assert r.loop._c_fit(0.03, at(0.10), face).depth_line_m == pytest.approx(deep + 0.03)
    assert r.loop._c_fit(0.03, at(0.26), face).depth_line_m == pytest.approx(0.29)
    assert r.loop._c_fit(0.03, at(0.29), face).depth_line_m == pytest.approx(0.30)  # never past the deck


def test_a_c_that_did_not_see_into_the_pockets_warns_on_its_row():
    """P2-7: the operator sees it before registering and can look again."""
    from test_real_loop_c_observe import c_candidate, c_ready

    r = _rig(saw=((5, 0.0, 0, ()), (200, 0.0, 0, ())))
    c_ready(r)
    assert "blade_way_unseen" in c_candidate(r)["warnings"]
    r = _rig()
    c_ready(r)
    assert "blade_way_unseen" not in c_candidate(r)["warnings"]


def test_a_look_read_too_late_or_gone_stale_before_the_first_byte_is_taken_again():
    """Codex round 2: the frames' result came after a wait, or the insert waited before its first moving piece; a
    thing standing there in the new look stops it, cargo free."""
    r = _rig()
    rounds = [_stand_frames(r, [0] * 5), _stand_frames(r, [1] * 5), _stand_frames(r, [1] * 5)]
    look = r.loop.recognition.s.way_look = Look(r, rounds)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert" and len(look.asked) == 1
    r.loop._c_way["at_ns"] -= int(3e9)  # the first piece waits past the look's hold
    run_until(r, lambda: r.loop.session.results, limit=4000)
    assert [e["reason"] for e in r.loop.session.results] == ["real:first_byte:blade_way_blocked"], stages(r)
    assert len(look.asked) >= 2  # in the insert phase: the field recovery, as the first piece's other refusals


def test_a_frame_without_its_own_floor_still_stops_on_what_it_saw():
    """Codex round 2: its points are judged; it does not count as one that saw the way."""
    r = _rig()

    class NoFloor(Look):
        def poll(self, now_ns):
            got = super().poll(now_ns)
            return got if got is None or isinstance(got, str) else (got[0], [False] * len(got[0]), got[2])

    look = r.loop.recognition.s.way_look = NoFloor(r, [_stand_frames(r, [1] * 5), _stand_frames(r, [1] * 5)])
    c_submitted(r)
    run_until(r, lambda: r.loop.session.results, limit=8000)
    assert [e["reason"] for e in r.loop.session.results] == ["blade_way_blocked"]
    assert len(look.asked) == 2


def test_a_passing_look_whose_frames_came_late_is_taken_again():
    """Codex round 3 P1-1: one frame over, five more clear, the frames read 3 s before the result was taken: the
    insert waits for new ones."""
    r = _rig()

    class Late(Look):
        def poll(self, now_ns):
            got = super().poll(now_ns)
            if got is None or isinstance(got, str) or len(self.asked) > 2:
                return got
            return got[0], got[1], now_ns - int(3e9)

    rounds = [_stand_frames(r, [1, 0, 0, 0, 0]), _stand_frames(r, [0] * 5), _stand_frames(r, [0] * 5)]
    look = r.loop.recognition.s.way_look = Late(r, rounds)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert", r.core.commands.end_reason
    assert len(look.asked) == 3


def test_the_look_s_time_starts_again_after_the_loop_stood_elsewhere():
    """Codex round 3 P2-1: an operator wait while the frames were read does not use up the look's 4 s."""
    r = _rig()
    c_submitted(r)
    ready = {"on": False}

    class Held(Look):
        def poll(self, now_ns):
            self.polls += 1
            if not ready["on"] or self.polls < 2:  # the reader starts on the first poll after the wait
                return None
            got = self.rounds[len(self.asked) - 1]
            return got, [True] * len(got), now_ns

    look = r.loop.recognition.s.way_look = Held(r, [_stand_frames(r, [1] * 5), _stand_frames(r, [1] * 5)])
    r.loop._c_way = None
    t0 = int(100e9)
    assert r.loop._c_way_before_insert(t0, -0.30, {}) == "wait:blade_way"  # the tips 0.30 m before the face
    ready["on"], look.polls = True, 0  # the frames are read once the loop comes back 5 s later
    got = [r.loop._c_way_before_insert(t0 + int(5e9) + i * int(0.1e9), -0.30, {}) for i in range(12)]
    assert "blade_way_blocked" in got and len(look.asked) == 2


def test_a_narrow_fit_goes_in_warned():
    """Plan 2026-12-21 2.3: room under 2.5 cm past the budget is warned at the transition, not refused."""
    r = _rig()
    c_submitted(r)
    orig = cr.fit_check

    def narrow(*a, **k):
        got = orig(*a, **k)
        return {**got, "gap_m": 0.01} if got["why"] is None else got

    cr.fit_check, was = narrow, cr.fit_check
    try:
        run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    finally:
        cr.fit_check = was
    assert r.core.ms.phase == "insert", r.core.commands.end_reason
    assert "insert_gap_narrow" in r.core.state["c_mission"]["warnings"]


def test_the_fit_reports_the_room_left():
    fit = SimpleNamespace(ready=True, m_eff_m=0.05, depth_line_m=0.30)
    import forklift_core.live.fork_trial as ft_

    lat = ft_.lateral_fits
    ft_.lateral_fits = lambda result, *, offset_m, yaw_deg, budget_m: (
        abs(offset_m) + math.tan(math.radians(abs(yaw_deg))) * result.depth_line_m + budget_m <= result.m_eff_m)
    try:
        got = cr.fit_check(fit, rear=(-1.0, 0.0, 0.0), face=(0.0, 0.01, 0.0), recog=(0.01, 0.01, 0.0))
    finally:
        ft_.lateral_fits = lat
    assert got["why"] is None and got["gap_m"] == pytest.approx(0.05 - 0.01 - 0.01, abs=1e-9)


@pytest.mark.parametrize("same_stand", [True, False])
def test_what_an_earlier_look_from_this_stand_saw_in_the_way_is_in_c_s_way_too(same_stand):
    """Codex cnr impl round 3 P1: the first look read no pallet but saw a thing before the forks; the loop's own look again
    read the pallet and missed the thing. Seen from another stand it is not held against this one."""
    clear, seen = _rig(), _rig((0.05, _blade(_rig())))
    c_submitted(clear), c_submitted(seen)
    thing, reg = seen.loop.recognition.registration.candidate.low, clear.loop.recognition.registration
    assert thing and reg.candidate.low is not thing
    gen = reg.extra["handoff_gen"]
    clear.loop._relook = {"low": (gen if same_stand else gen - 1, [thing, reg.candidate.low])}  # noqa: SLF001
    run_until(clear, lambda: clear.core.ms.phase == "approach" or ended(clear), limit=600)
    if same_stand:
        assert clear.core.commands.end_reason == "blade_way_blocked", stages(clear)
    else:
        assert not ended(clear), clear.core.commands.end_reason


def test_the_straight_way_in_is_looked_over_under_the_correction_it_was_planned_with():
    """Codex csi round 2 P1: the straight goes from where the truck is now, on its own axis; the points carried by the
    registration's correction lay beside it."""
    r = _adopted(_rig((0.05, _blade(_rig()) + 0.30)))  # 0.30 m beside the left blade's way as registered
    assert not ended(r), r.core.commands.end_reason
    rec_, g = r.loop.recognition, r.core.geometry
    blades = rec_.s.fork_blades
    assert r.loop._c_way_adopted(r.plan, blades, g)["why"] is None
    told = {"why": None, "target": [0.0, 0.0, 0.0], "straight_m": 0.1, "applied": [0.0, -0.30, 0.0]}
    assert r.loop._c_way_adopted(r.plan, blades, g, told)["why"] == "blade_way_blocked"
    # the plan of today keeps the registration's, whatever was tried before it
    assert r.loop._c_way_adopted(r.plan, blades, g, {"why": "not_planned", "applied": [0.0, -0.30, 0.0]})["why"] is None


# --- the deck while the forks go in ----------------------------------------------------------------------------------
class DeckLook:
    """``real_recognition_feed.DeckLook``'s side of the tick; ``fails``: every step raises."""

    def __init__(self, r, fails=False):
        self.r, self.fails, self.steps, self.ends, self.on = r, fails, [], 0, False

    def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
        assert self.r.core.ms.phase == "insert" and odom == self.r.loop.odom_pose and rear_x_m < 0.0 and odom_ns <= now_ns
        self.on, self.pallet = True, self.r.core.pocket["planning_pickup"]
        self.steps.append((face, tip_x_m))
        if self.fails:
            raise ValueError("x")
        return {"face": list(face), "tip_m": face[0] - tip_x_m, "side_m": 0.002, "gap_m": 0.043, "yaw_deg": 0.1} if len(self.steps) % 4 == 0 else None

    def end(self):
        if not self.on:
            return None
        self.on = False
        self.ends += 1
        return {"reads": len(self.steps) // 4, "missed": 0, "deepest": None}


def _inserted(look_of):
    r = _rig()
    r.loop.recognition.s.way_look = Look(r, [_stand_frames(r, [0, 0, 0])])
    look = r.loop.recognition.s.deck_look = look_of(r)
    events, was = [], r.loop.events
    r.loop.events = lambda e: (events.append(e), was(e) if was is not None else None)
    shown, trail = [], []
    c_submitted(r)
    for _ in range(12000):
        r.tick()
        if r.core.ms.phase == "insert":
            shown.append(r.loop.real_status(r.now)["insert_camera"])
            trail.append((float(r.loop._rear_now[0]), r.core.ms.phase))  # noqa: SLF001
        if ended(r) or (trail and r.core.ms.phase != "insert"):
            break
    r.tick()
    return r, look, events, shown, trail


def test_the_camera_on_the_deck_is_recorded_and_shown_and_moves_nothing():
    r, look, events, shown, trail = _inserted(DeckLook)
    tracks = [e for e in events if e["t"] == "deck_track"]
    assert look.steps and look.ends == 1 and len(tracks) == len(look.steps) // 4
    faces = [f[0] - tip for f, tip in look.steps]  # the tips to the face, by the map
    assert 0.0 < faces[0] < 0.35 and faces[-1] < faces[0] - 0.2  # it comes nearer as the forks go in
    assert any(x is not None and x["side_m"] == 0.002 for x in shown)
    assert [e["reads"] for e in events if e["t"] == "deck_track_end"] == [len(tracks)]
    assert r.loop.real_status(r.now)["insert_camera"] is None

    _, _, failed, _, same = _inserted(lambda r: DeckLook(r, fails=True))
    assert same == trail  # nor does its failure
    assert any(e["t"] == "deck_track" and e["why"] == "failed:ValueError" for e in failed)


def test_the_insert_knows_how_deep_it_is_where_only_the_whole_pallet_is_read():
    """Past about 19 cm the deck's edges are under the picture (the truck, 2026-12-28 23:10): the depth went unsaid there."""
    from forklift_core.perception import deck_tracking as dt

    class Whole(DeckLook):
        def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
            if super().step(now_ns, face, tip_x_m, odom, rear_x_m, odom_ns) is None:
                return None
            row = dt.DeckFollow(tip_x_m).took(now_ns / 1e9, dt.DeckRead(None, "no_side_edge", whole=tuple(face)))
            self.told = getattr(self, "told", []) + [(tip_x_m - face[0], row)]
            return row

    seen = []

    def look_of(r):
        look, tick = Whole(r), r.loop._deck_look_tick  # noqa: SLF001
        r.loop._deck_look_tick = lambda *a: (tick(*a), seen.append(r.core.insert_seen_depth_m))[0]  # noqa: SLF001
        return look

    _, look, events, shown, _ = _inserted(look_of)
    assert max(d for d in seen if d is not None) == pytest.approx(max(d for d, _ in look.told), abs=0.003) and look.told[-1][0] > 0.10
    assert all(e["by"] == "whole" for e in events if e["t"] == "deck_track") and any(x is not None for x in shown)


class Steers(DeckLook):
    """The camera has the pallet ``left`` m beside where it was registered, the switch on."""

    def __init__(self, r, left):
        super().__init__(r)
        self.left = left

    @property
    def seen(self):
        x, y, yaw = self.r.loop._rear_now  # noqa: SLF001
        p = self.r.core.pocket["planning_pickup"]
        off = math.remainder(yaw - p.yaw_rad, math.tau)
        return -math.sin(p.yaw_rad) * (x - p.x_m) + math.cos(p.yaw_rad) * (y - p.y_m) - self.left, off


@pytest.mark.parametrize("left", [0.012, -0.012])
def test_with_the_switch_the_insert_goes_to_where_the_camera_has_the_pallet(left):
    def tips(look_of):
        r, look, events, shown, trail = _inserted(look_of)
        assert not ended(r) and trail, r.core.commands.end_reason
        x, y, yaw = r.loop._rear_now  # noqa: SLF001
        p, tip = look.pallet, r.core.geometry.axle_to_fork_tip_m
        x, y = x + tip * math.cos(yaw) - p.x_m, y + tip * math.sin(yaw) - p.y_m
        return -math.sin(p.yaw_rad) * x + math.cos(p.yaw_rad) * y, events, shown

    was, _, _ = tips(DeckLook)
    now, events, shown = tips(lambda r: Steers(r, left))
    assert abs(was) < 0.004 and (now - was) * left > 0.0 and abs(now - left) < 0.006, (was, now)
    assert any(x is not None and x["steers"] for x in shown)
    assert any(e["t"] == "deck_track" and e["steered_by"] is not None for e in events)


def test_the_insert_ends_where_the_camera_has_the_axle_beside_the_way():
    """The truck on its way, the camera having the tips in the pallet's middle and the axle 15 mm beside: the follower does not
    arrive, being told the camera's place -- the insert ends in the last 8 mm all the same: the permission may not let the last
    millimetre be crept, and the truck stood there for good (HIL 33525)."""
    class Beside(DeckLook):
        seen = property(lambda self: (0.015, -0.015 / self.r.core.geometry.axle_to_fork_tip_m))

    r, look, events, shown, trail = _inserted(Beside)
    assert not ended(r) and trail, r.core.commands.end_reason
    assert r.core.trackers["insert"].here_to_goal_m() > 0.002
