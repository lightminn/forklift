"""What B saw beside the registered pallet, from the observation to B's plan and the console (docs/plans/
2026-12-17-other-pallets-as-obstacles.md)."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from forklift_core.live import recognition_worker as rw
from forklift_core.perception import bundled_decision as bd
from forklift_core.planning import plan_worker

from test_real_loop_b_mission import b_rig, b_submitted, run_until
from test_real_loop_recognition import DEPTH, PID, b_registered, set_correction, status


def entry(x, y, *, low=False, reasons=(), yaw=0.0):
    return bd.Entry(x, y, yaw, "unconfirmed" if low or reasons else "confirmed_shape", tuple(reasons), True, x)


def seen(*frames):
    got = bd.seen_pallets([bd.FrameRead(tuple(f)) for f in frames], deck_depth_m=DEPTH)
    return [(s.face, len(s.reads)) for s in got]


def test_every_pallet_read_twice_is_one_wherever_it_stands():
    a, b = entry(1.75, 0.0), entry(1.2, 0.6, low=True)
    got = seen([a, b], [a, entry(1.28, 0.66, low=True)], [a])
    assert [n for _, n in got] == [3, 2] and got[1][0][:2] == pytest.approx((1.24, 0.63))


def test_one_frame_a_wall_and_a_failed_fit_are_no_pallet():
    wall, blocked = entry(1.0, 1.0, reasons=("material_fill",)), entry(1.0, -1.0, reasons=("opening_blocked",))
    assert [f[:2] for f, _ in seen([wall, blocked], [wall, blocked], [entry(3.0, 0.0)])] == [(1.0, -1.0)]


def test_two_side_by_side_in_one_frame_are_two():
    assert len(seen(*[[entry(1.75, 0.0), entry(1.75, 0.505)]] * 3)) == 2
    assert len(seen(*[[entry(1.75, 0.0), entry(1.45, 0.0)]] * 3)) == 2


def test_a_reading_of_one_frame_does_not_move_a_repeated_one():
    """Codex round 3 P1: in whatever order the frame lists them."""
    stray, a = entry(1.43, 0.08), entry(1.25, 0.0)
    for second in ([stray, a], [a, stray]):
        assert seen([a], second, []) == [((1.25, 0.0, 0.0), 2)]


def test_both_of_two_drifting_pallets_stay():
    """Codex round 4 P1-1: the nearest pair first would leave the other two unpaired."""
    got = seen([entry(1.22, 0.0), entry(1.52, 0.0)], [entry(1.06, 0.0), entry(1.36, 0.0)])
    assert sorted(f[0] for f, _ in got) == pytest.approx([1.14, 1.44])


def test_a_reading_in_the_same_place_is_never_given_up_for_more_pairs():
    """Codex round 5 P1-1."""
    got = seen([entry(1.25, 0.0), entry(1.36, 0.14)], [entry(1.25, 0.0), entry(1.36, -0.14)])
    assert [f for f, _ in got] == [pytest.approx((1.25, 0.0, 0.0))]


def test_one_turned_reading_does_not_move_the_place_by_coming_first():
    """Codex round 5 P1-2."""
    import itertools

    reads = [(1.27, -0.085, math.radians(12)), (1.27, 0.085, 0.0), (1.34, 0.0, 0.0)]
    for order in itertools.permutations(reads):
        ((face, n),) = seen(*[[entry(x, y, yaw=a)] for x, y, a in order])
        assert n == 3 and face == pytest.approx((1.27, 0.0, 0.0))


def test_the_pairing_is_the_largest_then_the_nearest():
    import itertools
    import random

    rnd = random.Random(3)
    for _ in range(300):
        n, m = rnd.randint(1, 4), rnd.randint(1, 4)
        cost = {(i, j): rnd.random() for i in range(n) for j in range(m) if rnd.random() < 0.6}
        got = bd._pairs(cost)  # noqa: SLF001
        assert len(set(got.values())) == len(got) and all((i, j) in cost for j, i in got.items())
        every = [[(i, j) for i, j in zip(p, range(m)) if (i, j) in cost]
                 for p in itertools.permutations([*range(n), *[None] * m], m)]
        want = min((-len(q), sum(cost[x] for x in q)) for q in every)
        assert (-len(got), sum(cost[i, j] for j, i in got.items())) == pytest.approx(want)


def test_a_turned_map_gives_the_same_place():
    """Codex round 4 P1-2."""
    frames = [bd.FrameRead((entry(*q),)) for q in ((1.26, -0.085), (1.26, 0.085), (1.34, 0.0))]
    (a,) = bd.seen_pallets(frames, deck_depth_m=DEPTH)
    for turn in (0.5, math.pi / 4, -2.0):
        corr = (0.3, -0.2, turn)
        (b,) = bd.seen_pallets([bd.moved(f, corr) for f in frames], deck_depth_m=DEPTH)
        assert rw.compose(rw.inverse(corr), b.face) == pytest.approx(a.face)


def test_a_row_names_only_the_object_it_shares_readings_with():
    """Codex round 3 P2-3: a row of one frame beside a pallet read twice does not take it."""
    a, b = entry(1.75, 0.0), entry(1.75, 0.19, low=True, yaw=0.7)
    got = bd.seen_pallets([bd.FrameRead((a, b)), bd.FrameRead((b2 := entry(1.75, 0.19, low=True, yaw=0.7),))],
                          deck_depth_m=DEPTH)
    row = SimpleNamespace(reads=((0, a),))
    (s,) = rw.seen_of(got, [("B1", row)], (0.0, 0.0, 0.0))
    assert s.name.startswith("S") and s.frames == 2
    (s,) = rw.seen_of(got, [("B1", row), ("B2", SimpleNamespace(reads=((1, b2),)))], (0.0, 0.0, 0.0))
    assert s.name == "B2"


def test_a_yaw_across_pi_is_not_averaged_to_zero():
    ((face, _),) = seen([entry(1.0, 0.0, yaw=math.pi - 0.01)], [entry(1.0, 0.0, yaw=-math.pi + 0.01)])
    assert abs(math.remainder(face[2] - math.pi, math.tau)) < 0.011


class Beside:
    """The rig's read with other pallets beside the target in every frame."""

    def __init__(self, reads, *more):
        self.reads, self.more = reads, more

    def __call__(self, *a):
        return [bd.FrameRead(f.entries + tuple(entry(*m, low=True) for m in self.more)) for f in self.reads(*a)]


def with_others(r, *more):
    worker = r.loop.recognition.s.worker
    worker._read = Beside(worker._read, *more)  # noqa: SLF001
    return r


def test_a_taped_run_keeps_the_pallet_outside_its_range():
    r = with_others(b_rig(), (1.75, 0.55))
    b_registered(r)
    (o,) = r.loop.recognition.others["rows"]
    st = status(r)
    assert [c["votes"] for c in st["candidates"]] == [3]  # the rows are as before
    assert st["other_pallets"] == [{"id": o.name, "pose": pytest.approx([
        st["candidates"][0]["face_map"][0] + DEPTH / 2, st["candidates"][0]["face_map"][1] + 0.55, 0.0])}]


def test_without_one_everything_is_as_before():
    r = b_rig()
    b_registered(r)
    st = status(r)
    assert st["other_pallets"] == [] and r.loop.others_on_route() is None
    got = r.loop._b_inputs_for(PID)  # noqa: SLF001
    assert "others" not in got and "truck_parts" not in got


def test_they_stay_through_cs_observation_and_go_with_the_registration():
    r = with_others(b_rig(), (1.75, 0.55))
    b_registered(r)
    rec = r.loop.recognition
    rec.discard("observe_again", PID)
    assert status(r)["other_pallets"]
    rec.placement_changed("other")
    assert rec.others is not None
    rec.placement_changed(PID)
    assert rec.others is None and status(r)["other_pallets"] == []
    r = with_others(b_rig(), (1.75, 0.55))
    b_registered(r)
    r.loop.recognition.note_origin(PID, "A", 9, 9)
    assert r.loop.recognition.others is None


def planned(r):
    """The request the loop sent to the worker, planned by the worker's own code."""
    (payload,) = [p for name, p in r.jobs.submitted if name == "plan_approach"]
    return payload, plan_worker._run("plan_approach", payload)  # noqa: SLF001


def test_the_pallet_before_the_chosen_one_refuses_b_by_its_name():
    """Codex #953 round 1 P1: a far pallet chosen, a nearer one on the straight to it."""
    r = with_others(b_rig(), (1.10, 0.0))
    b_submitted(r)
    run_until(r, lambda: any(n == "plan_approach" for n, _ in r.jobs.submitted))
    payload, got = planned(r)
    (o,) = payload["kwargs"]["others"]
    assert not got["result"].success and got["b"]["blocking_pallets"] == [o.name]


@pytest.mark.parametrize("at", [(1.75, 0.50), (1.45, 0.0)])
def test_one_beside_it_or_past_bs_stop_does_not(at):
    """Past B's stop it is C's plan that meets it."""
    r = with_others(b_rig(), at)
    b_submitted(r)
    run_until(r, lambda: any(n == "plan_approach" for n, _ in r.jobs.submitted))
    _, got = planned(r)
    assert got["result"].success and "blocking_pallets" not in got["b"] and got["b"]["other_gaps"]


def test_the_end_reason_names_it():
    r = b_rig()
    core = r.core
    ends = []
    core.commands = SimpleNamespace(terminate=lambda *a, **k: ends.append(a), status="preparing")
    p = SimpleNamespace(ctx={"known": True, "kind": "B"}, wall=0.0)
    bad = SimpleNamespace(success=False, status="approach:no_path")
    core._prepare_answer(p, None, True, {"result": bad, "b": {"blocking_pallets": ["B2", "S3"]}}, 1.0)  # noqa: SLF001
    core._prepare_answer(p, None, True, {"result": bad, "b": {}}, 1.0)  # noqa: SLF001
    assert [e[2] for e in ends] == ["prepare:known:blocked_by_pallet:B2,S3:approach:no_path",
                                    "prepare:known:approach:no_path"]


def test_a_moved_correction_moves_them_in_the_next_request():
    """Codex round 2 P1-1: the frozen submit is asked again under the correction of then."""
    r = with_others(b_rig(), (1.75, 0.50))
    b_submitted(r)
    run_until(r, lambda: any(n == "plan_approach" for n, _ in r.jobs.submitted))
    first = planned(r)[0]["kwargs"]["others"][0]
    corr = (-0.04, 0.01, 0.0)
    set_correction(r, corr)
    asked = []
    r.core.prepare_request = lambda t, rear, inputs, payload, **kw: asked.append(payload)
    r.core.known_pallet_refusal = lambda: None
    r.core.b_approach_request(1.0, (0.0, 0.0, 0.0), {"scenario": r.loop.base_scenario, "pickup_bounds": None},
                              r.loop.frozen.pose, None, r.loop.frozen.b)
    (o,) = asked[0]["kwargs"]["others"]
    assert (o.x_m - first.x_m, o.y_m - first.y_m) == pytest.approx(corr[:2], abs=1e-6)


def test_beside_a_b_that_follows_the_map_they_stay_where_they_stood_beside_it():
    """The way is long and the wheels drift on it: B's target is a place in the map, and so are its neighbours."""
    r = with_others(b_rig(rig_kw={"core_options": {"known_approach_late_hold": True}}), (1.75, 0.50))
    b_submitted(r)
    run_until(r, lambda: any(n == "plan_approach" for n, _ in r.jobs.submitted))
    first = planned(r)[0]["kwargs"]["others"][0]
    corr = (-0.30, 0.10, 0.05)
    set_correction(r, corr)
    asked = []
    r.core.prepare_request = lambda t, rear, inputs, payload, **kw: asked.append(payload)
    r.core.known_pallet_refusal = lambda: None
    r.core.b_approach_request(1.0, (0.0, 0.0, 0.0), {"scenario": r.loop.base_scenario, "pickup_bounds": None},
                              r.loop.frozen.pose, None, r.loop.frozen.b)
    (o,) = asked[0]["kwargs"]["others"]
    was = (first.x_m, first.y_m, first.yaw_rad)
    assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx(was, abs=1e-9)
    (o,) = r.loop.others_on_route().pallets  # a stop's replan asks here
    assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx(was, abs=1e-9)
    rec = r.loop.recognition
    rec.settle_odom(corr)  # B's end: from here they are in the odometry of now, as C reads
    (o,) = rec.others_for(PID, corr, r.core.geometry)
    assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx(was, abs=1e-9)
    (o,) = r.loop.others_on_route().pallets
    assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx(was, abs=1e-9)


def test_a_plan_asked_before_the_core_takes_the_b_puts_them_in_the_map_the_same_way():
    """Codex PR 1110 round 1 P1: the core's kind is "A" until a B's plan is adopted, and again after its end -- when
    C's relook move is asked, on the B's own list and after ``settle_odom``."""
    r = with_others(b_rig(rig_kw={"core_options": {"known_approach_late_hold": True}}), (1.75, 0.50))
    b_submitted(r)
    run_until(r, lambda: any(n == "plan_approach" for n, _ in r.jobs.submitted))
    first = planned(r)[0]["kwargs"]["others"][0]
    was = (first.x_m, first.y_m, first.yaw_rad)
    corr = (0.0, -0.10, 0.02)
    set_correction(r, corr)
    asked = []
    r.core.prepare_request = lambda t, rear, inputs, payload, **kw: asked.append(payload)
    r.core.known_pallet_refusal = lambda: None
    r.core.mission_kind = "A"
    for relook in ({}, {"relook_m": -0.10}):
        r.core.b_approach_request(1.0, (0.0, 0.0, 0.0), {"scenario": r.loop.base_scenario, "pickup_bounds": None},
                                  r.loop.frozen.pose, None, {**r.loop.frozen.b, **relook})
        (o,) = asked[-1]["kwargs"]["others"]
        assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx(was, abs=1e-9)
        (o,) = r.loop.others_on_route().pallets
        assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx(was, abs=1e-9)
        r.loop.recognition.settle_odom(corr)


def test_their_size_is_the_recognised_pallets_not_the_runs_target():
    r = with_others(b_rig(), (1.75, 0.50))
    for kind in list(r.core.targets.shapes):
        r.core.targets.shapes[kind] = (0.60, 0.40)
    b_registered(r)
    (o,) = r.loop._b_inputs_for(PID)["others"]  # noqa: SLF001
    assert (o["depth_m"], o["width_m"]) == (DEPTH, 0.42)


def test_a_second_pallet_read_beside_the_registered_one_is_kept_however_near():
    r = with_others(b_rig(), (1.75, 0.19))
    b_registered(r)
    assert len(r.loop.recognition.others["rows"]) == 1


def test_the_running_bs_close_pass_is_in_the_status():
    r = b_rig()
    r.core.mission_kind, r.core.b_plan = "B", {"warnings": ["other_pallet_close"]}
    assert r.loop.real_status(r.now)["b_mission_warnings"] == ["other_pallet_close"]
    r.core.mission_kind = "A"
    assert r.loop.real_status(r.now)["b_mission_warnings"] == []
