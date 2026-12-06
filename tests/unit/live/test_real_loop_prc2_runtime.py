"""PR-c2 D4 (transport plan PR-c): on a full-transport run the submit's ``run_time_short`` is a warning with its
numbers and the run goes on; S10 keeps the refusal. Kept: the insert's minimum-time waits and the absolute deadline
before each write."""

from real_loop_rig import Rig
from test_real_loop_u3b1 import submit


def rig(**kw):
    r = Rig(frames=True, real_requests=True, operating=True, **kw)
    r.start()
    r.console_out.clear()
    return r


def _warnings(r, kind):
    return [w for w in r.loop.warnings if w["kind"] == kind]


def test_a_full_transport_submit_short_of_its_budget_is_accepted_with_a_warning():
    r = rig(full_transport=True)
    budget = r.loop.mission_time_budget_s
    r.loop.run_deadline_ns = r.now + int((budget - 1.0) * 1e9)
    reply = submit(r)
    assert reply["t"] == "ack", reply
    (w,) = _warnings(r, "run_time_short")
    assert w["budget_s"] == budget and 0 < w["remaining_s"] < budget, w


def test_a_full_transport_submit_inside_its_budget_carries_no_warning():
    r = rig(full_transport=True)
    r.loop.run_deadline_ns = r.now + int((r.loop.mission_time_budget_s + 30.0) * 1e9)
    assert submit(r)["t"] == "ack"
    assert _warnings(r, "run_time_short") == []


def test_s10_keeps_the_refusal():
    r = rig()
    r.loop.run_deadline_ns = r.now + int((r.loop.mission_time_budget_s - 1.0) * 1e9)
    reply = submit(r)
    assert reply["t"] == "reject" and reply["reason"] == "run_time_short", reply


def test_a_late_full_transport_submit_is_warned_and_the_deadline_still_stops_every_write():
    r = rig(full_transport=True)
    r.loop.run_deadline_ns = r.now - int(1e9)  # already past
    reply = submit(r)
    assert reply["t"] == "ack", reply
    (w,) = _warnings(r, "run_time_short")
    assert w["remaining_s"] < 0, w
    since = len(r.transport.sent)
    r.tick(150)
    moving = [d for d in r.loop_drives(since) if d.left_wheel_rad_s or d.right_wheel_rad_s]
    assert moving == [], moving


# --- PR-c2 console and records: real_status carries the mode, the live warnings and the precondition scope ----------
def test_real_status_names_the_transport_mode_and_the_precondition_scope():
    full, s10 = rig(full_transport=True), rig()
    st_full, st_s10 = full.loop.real_status(full.now), s10.loop.real_status(s10.now)
    assert st_full["transport_mode"] == "full" and st_s10["transport_mode"] == "s10"
    assert st_full["precondition_scope"] == {"C5": "start_to_insert_corridor", "C11": "test_pallet_mass_lift",
                                             "C13": "unloaded_braking"}
    assert st_s10["precondition_scope"] is None


def test_real_status_carries_the_live_warnings_and_the_zero_cap_now():
    r = rig(full_transport=True)
    r.loop.warn(1.0, "duration_capped", {"computed_s": 4000.0, "applied_s": 3600.0})
    st = r.loop.real_status(r.now)
    assert [w["kind"] for w in st["warnings"]] == ["duration_capped"]
    assert st["warnings"][0]["applied_s"] == 3600.0
    assert st["cap_zero"] is None
    r.loop._cap_zero_note(2.0, ("layer", 1, "occupied", ("k", 1)))  # noqa: SLF001
    assert r.loop.real_status(r.now)["cap_zero"] == {"check": "layer", "direction": 1, "reason": "occupied"}
