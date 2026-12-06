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
