"""10b-2 (docs/plans/2026-12-06-recognition-bc-open.md): the B approach-only mission in the rig -- kind per submit,
B's own start reference, the bound operator confirmation, ``plan_approach``, the approach-only install, the end
``done / approach_only_done`` and A's speed cap."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import Disarm, Drive, Mode

from real_loop_rig import Plan
from test_real_loop_console import ask
from test_real_loop_recognition import PID, b_registered, rig, submit_


def run_until(r, cond, limit=4000):
    for _ in range(limit):
        r.tick()
        if cond():
            return
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason} permit {r.permit.state}")


def confirm(r, reg):
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and ok["scope"] == "approach", ok
    return ok


def b_rig(**kw):
    r = rig(**kw)
    r.plan = Plan(approach_to=0.6)  # the fake worker's answer: its approach is what B installs
    return r


def b_submitted(r):
    reg = b_registered(r)
    confirm(r, reg)
    reply = submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])
    assert reply["t"] == "ack", reply
    return reg


def say_submit(r, reg, ticks=5):
    """A submit's refusal: the arbiter's reject reason at receipt, or the reason the preparation ended it with."""
    rid = r.say("mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"])
    for _ in range(ticks):
        r.tick()
        for m in r.console_out:
            if m.get("request_id") == rid and m.get("t") == "reject":
                return m["reason"]
        if r.core.commands.status in ("cancelled", "failed"):
            return r.core.commands.end_reason
    return None


def ended(r):
    return r.core.commands.status in ("done", "failed", "cancelled", "recovery_required")


def stages(r):
    return [e["to"] for e in r.core.state["transitions"]]


def test_a_b_submit_is_accepted_planned_approach_only_and_ends_done_once():
    r = b_rig()
    events = []
    r.loop.events = events.append
    reg = b_submitted(r)
    run_until(r, lambda: ended(r))
    cmds = r.core.commands
    assert (cmds.status, cmds.end_reason) == ("done", "approach_only_done"), (cmds.status, cmds.end_reason)
    assert stages(r) == ["approach", "approach_stopped"]
    jobs = [name for name, _ in r.jobs.submitted]
    assert "plan_approach" in jobs and "plan_transport" not in jobs
    assert set(r.core.paths) == {"approach"} and set(r.core.trackers) == {"approach"}
    assert r.core.state["b_approach"]["kind"] == "B" and "arrival" in r.core.state["b_approach"]
    (ev,) = [e for e in events if e.get("t") == "b_mission"]
    assert ev["register_serial"] == reg["register_serial"] and ev["b"]["c_stop_distance_m"] == pytest.approx(0.8)
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    results = r.loop.session.results
    assert [(e["outcome"], e["reason"]) for e in results] == [("done", "approach_only_done")]


def test_b_never_waits_for_a_d5_first_frame_or_builds_a_pocket_check():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: ended(r))
    assert r.core.pocket.get("check") is None
    assert "first_frame" not in r.core.state.get("pocket_check", {})


def test_nothing_moves_after_the_approach_only_end():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: ended(r))
    k = len(r.transport.sent)
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    sent = [m for _, _, _, m in r.transport.sent[k:]]
    drives = [m for m in sent if isinstance(m, Drive)]
    assert all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives)
    assert any(isinstance(m, Disarm) for _, _, _, m in r.transport.sent[k - 1:]) or r.mcu.mode == Mode.DISARMED


def test_b_runs_at_as_supervised_cap():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.core.mission_kind == "B")
    assert r.loop._speed_cap() == pytest.approx(min(r.loop.max_speed_mps, r.loop.declared_speed_mps))


def test_a_b_submit_needs_the_bound_approach_confirmation_even_with_the_bypass():
    r = b_rig()
    on, _ = ask(r, "check_bypass", check="operator_start", on=True)
    assert on["t"] == "ack"
    r.tick()
    reg = b_registered(r)
    assert say_submit(r, reg) == "operator_start_unconfirmed"  # the bypass skips the receipt check, not this one


def test_a_re_registration_needs_a_new_confirmation():
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    reg2 = b_registered(r)  # observed and registered again at the same pose: a new serial
    assert reg2["register_serial"] != reg["register_serial"]
    assert say_submit(r, reg2) == "not_ready:operator_start:unconfirmed"  # the old one was for serial 1


def test_b_is_refused_off_its_own_start_and_accepted_at_it():
    """B's reference is the range's b_observe_rear (the rig: the stand pose), not the tape start."""
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    row = r.ranges.rows[PID]
    off = (row[2][0] - 0.11, row[2][1], row[2][2])
    r.ranges.rows[PID] = (row[0], row[1], off)
    assert say_submit(r, reg) == "not_at_start"


def test_a_c_registration_submit_stays_closed():
    r = b_rig()
    reg = b_registered(r)
    rec = r.loop.recognition
    o = rec.origin[PID]
    o.stage = "C"
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["reason"] == \
        "c_mission_not_open"


def test_missing_b_clearance_refuses_the_preparation():
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    r.loop.recognition.s.b_clearance_m = None
    assert say_submit(r, reg) == "clearance_unknown"
