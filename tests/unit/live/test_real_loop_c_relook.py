"""docs/design/2026-12-22-c-relook-mission-path.md, stage 5b-1 (``real_c_relook``): a C observation not read -- or
read with its openings blocked in most frames as its registration's only refusal -- is observed once more from the same
stand by the loop itself, on the widened window about B's pallet centre (+-0.15 m / 15 deg); a read held for not a
pallet, two pallets, a second miss go to the person. Option off: as before."""

from test_real_loop_c_observe import _reads_with, c_ready
from test_real_loop_recognition import PID, ask, rig, status

from forklift_core.perception import bundled_decision as bd

ON = {"rig_kw": {"core_options": {"real_c_relook": True}}}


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
    assert relook(r)["state"] == "person" and relook(r)["why"] == "relook_moves_not_built"


def test_a_read_held_for_not_a_pallet_is_not_looked_at_again():
    from forklift_core.live import real_recognition as rr

    r = watched(**ON)
    fill = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("material_fill",), True, 1.75)
    r.loop.recognition.worker = rr.SyncWorker(read=lambda frames, *a: [bd.FrameRead((fill,)) for _ in frames])
    run(r)
    assert [st for _, st in observed(r)] == ["c_unresolved"]
    assert relook(r)["state"] == "person" and relook(r)["why"] == "c_unresolved"


def test_openings_blocked_in_most_frames_are_looked_at_again():
    r = watched(**ON)
    blocked = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 1.75, blocked=True)
    _reads_with(r, lambda k: (blocked,))
    run(r, 60)
    assert [st for _, st in observed(r)] == ["c_result", "c_result"]
    assert asked(r)[0]["state"] == "observing"
    assert relook(r)["state"] == "person"  # blocked again: the moves are 5b-2


def test_two_pallets_in_the_window_go_to_the_person():
    from forklift_core.live import real_recognition as rr

    r = watched(**ON)
    two = (bd.Entry(1.75, -0.06, 0.0, "confirmed_shape", (), True, 1.75),
           bd.Entry(1.75, 0.06, 0.0, "confirmed_shape", (), True, 1.75))
    r.loop.recognition.worker = rr.SyncWorker(read=lambda frames, *a: [bd.FrameRead(two) for _ in frames])
    run(r)
    assert [st for _, st in observed(r)] == ["c_ambiguous"] and relook(r)["state"] == "person"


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
