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


def test_a_full_transport_submit_after_the_runs_time_is_not_taken():
    """Map placement D7 (Codex PR-3 round 3 P1): the run's end waits for a mission under way, so one that came within the
    tick the time passed in would drive on."""
    r = rig(full_transport=True)
    r.loop.run_deadline_ns = r.now - int(1e9)
    reply = submit(r)
    assert reply["t"] == "reject" and reply["reason"] == "run_time_short", reply
    assert not r.loop.mission_to_finish()


def test_the_runs_end_does_not_wait_for_a_mission_stopped_before_its_arm():
    """Nothing collects it and it never goes on (round 3 P2): the run ends at its time, as before D7."""
    r = rig(full_transport=True)
    assert submit(r)["t"] == "ack" and r.loop.mission_to_finish()
    r.core.commands.status = "paused"  # as the STOP leaves it between the plan's adoption and the ARM
    assert r.loop.mission_running() and not r.loop.mission_to_finish()
    r.core.cargo.pocket_entered = True  # with the forks in, it waits for the collection
    assert r.loop.mission_to_finish()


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


def test_a_zero_cap_shows_only_while_the_tick_judges_it():
    # Codex PR-c2 impl round 1 P2-8: a tick that returns before the obstacle step (a link or sensor error) leaves the
    # last recorded zero cap behind -- the console shows the one judged this tick, never a stale one
    r = rig(full_transport=True)
    r.loop._cap_zero_note(2.0, ("layer", 1, "occupied", ("k", 1)))  # noqa: SLF001
    assert r.loop.real_status(r.now)["cap_zero"]["reason"] == "occupied"
    head = r.loop._head  # noqa: SLF001

    def emergency_head(now_ns, t, interval, rec):  # the head's emergency branch: the control step is skipped
        head(now_ns, t, interval, rec)
        rec.branch, rec.reason = "emergency", "test:link"

    r.loop._head = emergency_head  # noqa: SLF001
    r.tick(1)
    assert r.loop._cap_zero_last is not None  # noqa: SLF001 -- the record's dedup key stays as it was
    assert r.loop.real_status(r.now)["cap_zero"] is None


def test_the_full_transport_starts_with_the_unapproved_states_named():
    # spec PR-c2 4b: before row 4b's approval, the full transport starts with layer_inside_free_unconfirmed only
    r = rig(full_transport=True)
    r.loop.inside_free_start_check = True  # the operating client's run (real_run sets it)
    r.loop.start_warnings(1.0)
    (w,) = _warnings(r, "layer_inside_free_unconfirmed")
    assert w["states"] == ["loaded", "unloaded"] and w["reasons"] == {"loaded": "no_approval",
                                                                       "unloaded": "no_approval"}
    # the run's end names them (Codex PR-c2 impl round 6 P2: the return's teleop finish is the no-approval day's)
    assert r.loop.inside_free_start_issues == {"loaded": "no_approval", "unloaded": "no_approval"}
    s10 = rig()
    s10.loop.inside_free_start_check = True
    s10.loop.start_warnings(1.0)
    assert _warnings(s10, "layer_inside_free_unconfirmed") == []


def test_approvals_the_board_of_now_cannot_use_are_warned_at_the_start():
    # Codex PR-c2 impl round 2 P2: both states approved, then the MCU rebooted -- the gate is off for both on boot_id
    from forklift_core.live.inside_free_gate import Approval, InsideFreeGate

    r = rig(full_transport=True)
    st = r.loop.host.state
    bind = {"vehicle_calibration": int(st.vehicle_calibration), "boot_id": int(st.boot_id) + 1,
            "lift_origin_count": int(st.lift_origin_count), "lift_epoch": int(st.lift_epoch), "lidar_sha256": "aa"}
    r.loop.inside_free = InsideFreeGate(approvals={s: Approval((0.09, 0.11), bind) for s in ("loaded", "unloaded")},
                                        counts_per_m=1e5, reading_error_m=0.002, speed_bound_mps=0.03,
                                        lidar_sha256="aa")
    r.loop.inside_free_start_check = True
    r.loop.start_warnings(1.0)
    (w,) = _warnings(r, "layer_inside_free_unconfirmed")
    assert w["reasons"] == {"loaded": "binding:boot_id", "unloaded": "binding:boot_id"}
    bind["boot_id"] -= 1
    ok = rig(full_transport=True)
    ok.loop.inside_free = InsideFreeGate(approvals={s: Approval((0.09, 0.11), bind) for s in ("loaded", "unloaded")},
                                         counts_per_m=1e5, reading_error_m=0.002, speed_bound_mps=0.03,
                                         lidar_sha256="aa")
    ok.loop.inside_free_start_check = True
    ok.loop.start_warnings(1.0)
    assert _warnings(ok, "layer_inside_free_unconfirmed") == []
    assert ok.loop.inside_free_start_issues == {}


def test_a_collected_result_goes_out_on_that_ticks_status():
    # Codex PR-c2 impl round 1 P2-6: the next tick may close the session; the console must see the result first
    r = rig()
    r.loop.link.state_due = lambda now: False  # the status period never comes on its own
    r.console_out.clear()
    r.loop.session.results.append({"status": "done", "reason": "complete"})  # as a collection appends it
    r.tick(1)
    assert [m for m in r.console_out if m.get("t") == "real_status"], r.console_out
    r.console_out.clear()
    r.tick(1)
    assert [m for m in r.console_out if m.get("t") == "real_status"] == []  # once per new result


def test_a_play_compensation_not_measured_is_named_at_the_start_once():
    r = rig()
    r.loop.start_warnings(1.0)
    assert _warnings(r, "play_compensation_unmeasured") == []
    r.loop.play_warning = {"half_up_rad": 0.045, "half_down_rad": 0.045, "source": "seen", "outline": "why"}
    r.loop.start_warnings(1.0)
    r.loop.start_warnings(2.0)
    (w,) = _warnings(r, "play_compensation_unmeasured")
    assert w["half_up_rad"] == 0.045 and w["outline"] == "why"
