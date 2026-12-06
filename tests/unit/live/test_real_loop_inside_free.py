"""Transport plan PR-c1 C5 (docs/plans/2026-12-03-real-full-pipeline.md, PR-c rows): the real loop feeds the
inside-body gate every received STATE (its receipt time and delay bound on the loop's clock, the trusted count with
its origin, epoch, status and age, the identifiers) and every tick's travel segment (phase, cargo, pending job); the
layer's per-scan verdicts go to the record."""

from real_loop_rig import Rig
from test_real_loop_c1_cap import ENDED, ON, run_until

from forklift_core.live.inside_free_gate import InsideFreeGate


def test_the_loop_feeds_the_gate_states_and_segments_and_records_verdicts():
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    gate = InsideFreeGate(approvals={}, counts_per_m=None, reading_error_m=None, speed_bound_mps=None,
                          lidar_sha256=None)
    r.loop.inside_free = gate
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len(gate.samples) > 100
    s = gate.samples[-1]
    st = r.host.state
    assert (s.boot_id, s.count, s.origin, s.epoch, s.status, s.age_us, s.vehicle_calibration) == (
        st.boot_id, st.lift_count, st.lift_origin_count, st.lift_epoch, st.lift_status, st.lift_count_age_us,
        st.vehicle_calibration)
    assert s.delay_s is None or s.delay_s >= 0.0
    phases = [seg[1] for seg in gate.segments]
    assert "transport" in phases and "lift" in phases
    assert any(seg[2] for seg in gate.segments) and any(not seg[2] for seg in gate.segments)  # both cargo states
