"""Transport plan PR-c1 C5 (docs/plans/2026-12-03-real-full-pipeline.md, PR-c rows): inside-body FREE only for a scan
taken in one approved travel segment with the lift's possible physical height, over the scan's whole beam span, inside
the range row 4b checked for that cargo state -- the height from the trusted multi-turn count and its own sample age,
each sample's acquisition interval [rx - delay bound - age, rx], widened by the reading error and the measured two-way
axis speed bound; the approval bound to the calibration, boot, count origin, epoch and LiDAR settings it was checked
under. Anything missing -> off (the existing obstacle handling)."""

from forklift_core.live.inside_free_gate import (
    COUNT_TENTATIVE,
    COUNT_VALID,
    Approval,
    InsideFreeGate,
    LiftSample,
)

CPM = 4096 * 4.0  # counts per metre
BIND = {"vehicle_calibration": 7, "boot_id": 11, "lift_origin_count": 1000, "lift_epoch": 2, "lidar_sha256": "aa"}


def gate(**kw):
    args = {"approvals": {"loaded": Approval((0.190, 0.210), BIND), "unloaded": Approval((0.070, 0.090), BIND)},
            "counts_per_m": CPM, "reading_error_m": 0.001, "speed_bound_mps": 0.02, "lidar_sha256": "aa"}
    args.update(kw)
    return InsideFreeGate(**args)


def sample(rx, h, *, delay=0.005, age_us=800, status=COUNT_VALID, **bind):
    b = {**BIND, **bind}
    return LiftSample(rx_s=rx, delay_s=delay, boot_id=b["boot_id"], vehicle_calibration=b["vehicle_calibration"],
                      count=b["lift_origin_count"] + round(h * CPM), origin=b["lift_origin_count"],
                      epoch=b["lift_epoch"], status=status, age_us=age_us)


def fill(g, heights, t0=0.0, dt=0.01, **kw):
    for i, h in enumerate(heights):
        g.note_sample(sample(t0 + i * dt, h, **kw))


def segment(g, t, phase="transport", loaded=True, job=False):
    g.note_segment(t, phase, loaded, job)


def test_a_loaded_transport_scan_at_the_carry_height_frees():
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 30)
    assert g.verdict(0.10, 0.15) == "on"


def test_a_reading_whose_widening_leaves_the_range_is_off():
    g = gate()
    segment(g, 0.0)
    fill(g, [0.2089] * 30)  # 1.1 mm from the top edge: e 1 mm + 20 mm/s over ~16 ms (0.32 mm) leaves it
    assert g.verdict(0.10, 0.15).startswith("off:height")


def test_both_ends_in_range_with_one_middle_sample_out_is_off():
    g = gate()
    segment(g, 0.0)
    hs = [0.200] * 30
    hs[12] = 0.215
    fill(g, hs)
    assert g.verdict(0.10, 0.15).startswith("off:height")


def test_a_stale_repeated_sample_keeps_its_first_interval():
    """The same STATE read again later keeps the interval of its first receipt: a held height from before the scan
    cannot stand for the scan's tail."""
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 10)  # up to 0.09
    s = sample(0.09, 0.200)
    for _ in range(5):
        g.note_sample(s)  # re-read: ignored (same boot and MCU time key -> same interval)
    assert g.verdict(0.10, 0.15).startswith("off:samples"), "no sample after the scan"


def test_a_tentative_or_invalid_count_is_off():
    for status in (0, COUNT_VALID | COUNT_TENTATIVE):
        g = gate()
        segment(g, 0.0)
        fill(g, [0.200] * 30, status=status)
        assert g.verdict(0.10, 0.15).startswith("off:sample"), status


def test_a_saturated_age_or_missing_delay_bound_is_off():
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 30, age_us=0xFFFF)
    assert g.verdict(0.10, 0.15).startswith("off:sample")
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 30, delay=None)
    assert g.verdict(0.10, 0.15).startswith("off:sample")


def test_the_approval_is_bound_to_boot_origin_epoch_calibration_and_lidar():
    for kw in ({"boot_id": 12}, {"lift_origin_count": 1100}, {"lift_epoch": 3}, {"vehicle_calibration": 8}):
        g = gate()
        segment(g, 0.0)
        fill(g, [0.200] * 30, **kw)
        assert g.verdict(0.10, 0.15).startswith("off:binding"), kw
    g = gate(lidar_sha256="bb")
    segment(g, 0.0)
    fill(g, [0.200] * 30)
    assert g.verdict(0.10, 0.15).startswith("off:binding")


def test_unmeasured_inputs_are_off():
    for kw in ({"counts_per_m": None}, {"speed_bound_mps": None}, {"reading_error_m": None}):
        g = gate(**kw)
        segment(g, 0.0)
        fill(g, [0.200] * 30)
        assert g.verdict(0.10, 0.15).startswith("off:unmeasured"), kw


def test_a_scan_across_a_phase_or_cargo_change_is_off():
    g = gate()
    segment(g, 0.0, phase="extract")
    segment(g, 0.12, phase="transport")
    fill(g, [0.200] * 30)
    assert g.verdict(0.10, 0.15).startswith("off:segment")
    g = gate()
    segment(g, 0.0, loaded=False)
    segment(g, 0.12, loaded=True)
    fill(g, [0.200] * 30)
    assert g.verdict(0.10, 0.15).startswith("off:segment")


def test_withdraw_and_lift_phases_and_a_pending_job_are_off():
    for kw in ({"phase": "withdraw"}, {"phase": "lift"}, {"job": True}):
        g = gate()
        segment(g, 0.0, **kw)
        fill(g, [0.200] * 30)
        assert g.verdict(0.10, 0.15).startswith("off:segment"), kw


def test_an_unapproved_cargo_state_is_off():
    g = gate(approvals={"loaded": Approval((0.190, 0.210), BIND)})
    segment(g, 0.0, loaded=False)
    fill(g, [0.080] * 30)
    assert g.verdict(0.10, 0.15) == "off:no_approval"


def test_the_unloaded_state_uses_its_own_range():
    g = gate()
    segment(g, 0.0, phase="approach", loaded=False)
    fill(g, [0.080] * 30)
    assert g.verdict(0.10, 0.15) == "on"


def test_a_sample_gap_is_off():
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 11)  # up to 0.10
    fill(g, [0.200] * 10, t0=0.70)  # nothing between 0.10 and 0.70
    assert g.verdict(0.10, 0.15).startswith("off:sample_gap")  # the missing STATEs themselves (before any widening)


def test_a_segment_counts_only_one_tick_after_its_change():
    """Codex PR-c1 impl round 1 P1-2: a segment is noted at the start of the tick whose control changed it, and its
    commands go out during that tick -- beams before ``t + margin`` are not its evidence."""
    g = gate(transition_margin_s=0.02)
    segment(g, 0.0, phase="extract")
    segment(g, 0.12, phase="transport")
    fill(g, [0.200] * 40)
    assert g.verdict(0.13, 0.18).startswith("off:segment")  # inside the change's tick
    assert g.verdict(0.15, 0.20) == "on"


def test_a_state_gap_inside_the_range_is_still_off():
    """Codex PR-c1 impl round 1 P2-1: two STATEs 80 ms apart at the same height bracket a scan -- the missing STATEs
    are themselves a gap (off), even when the widening would stay inside the range."""
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 11)  # up to 0.10
    fill(g, [0.200] * 10, t0=0.18)  # 80 ms with no STATE
    assert g.verdict(0.11, 0.16).startswith("off:sample_gap")
