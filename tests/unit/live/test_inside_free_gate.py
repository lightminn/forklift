"""Transport plan PR-c1 C5 (docs/plans/2026-12-03-real-full-pipeline.md, PR-c rows): inside-body FREE only for a scan
taken in one approved travel segment with the lift's possible physical height, over the scan's whole beam span, inside
the range row 4b checked for that cargo state -- the height from the trusted multi-turn count and its own sample age,
each sample's acquisition interval [rx - delay bound - age, rx], widened by the reading error and the measured two-way
axis speed bound; the approval bound to the calibration, boot, count origin, epoch and LiDAR settings it was checked
under. Anything missing -> off (the existing obstacle handling)."""

import dataclasses
from pathlib import Path

import pytest

from forklift_core.live.inside_free_gate import (
    COUNT_TENTATIVE,
    COUNT_VALID,
    Approval,
    CleanScanGate,
    InsideFreeGate,
    LiftSample,
)

CPM = 4096 * 4.0  # counts per metre
BIND = {"vehicle_calibration": 7, "boot_id": 11, "lift_origin_count": 1000, "lift_epoch": 2, "lidar_sha256": "aa"}


def gate(**kw):
    """The tests' gate, its segments confirmed up to t = 10 s unless a test confirms less."""
    args = {"approvals": {"loaded": Approval((0.190, 0.210), BIND), "unloaded": Approval((0.070, 0.090), BIND)},
            "counts_per_m": CPM, "reading_error_m": 0.001, "speed_bound_mps": 0.02, "lidar_sha256": "aa"}
    confirmed = kw.pop("confirmed", 10.0)
    args.update(kw)
    g = InsideFreeGate(**args)
    g.confirm(confirmed)
    return g


def sample(rx, h, *, delay=0.005, age_us=800, status=COUNT_VALID, slot=None, **bind):
    b = {**BIND, **bind}
    return LiftSample(rx_s=rx, delay_s=delay, boot_id=b["boot_id"], vehicle_calibration=b["vehicle_calibration"],
                      count=b["lift_origin_count"] + round(h * CPM), origin=b["lift_origin_count"],
                      epoch=b["lift_epoch"], status=status, age_us=age_us, slot=slot)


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


def test_a_scan_past_the_last_confirmed_tick_is_off():
    """Codex PR-c1 impl round 2 P1-2: a scan placed at a tick's head, before that tick's control decided its phase
    and cargo -- only beams up to the tick start (no command of the undecided tick out yet) are confirmed; a span
    widened past it is off, whatever the later record says."""
    g = gate(confirmed=0.149)
    segment(g, 0.0)
    fill(g, [0.200] * 30)
    assert g.verdict(0.10, 0.15).startswith("off:segment")
    g.confirm(0.15)
    assert g.verdict(0.10, 0.15) == "on"


def test_a_skipped_state_slot_is_a_gap_even_inside_the_time_bound():
    """Codex PR-c1 impl round 2 P2-1: at a 10 ms STATE period one missing STATE leaves 20 ms between receipts (inside
    the 30 ms bound) -- the firmware's report slot jumps by two: a gap."""
    g = gate()
    segment(g, 0.0)
    for i in range(30):
        if i == 12:
            continue
        g.note_sample(sample(i * 0.01, 0.200, slot=100 + i))
    assert g.verdict(0.10, 0.15).startswith("off:sample_gap")
    g = gate()
    segment(g, 0.0)
    for i in range(30):
        g.note_sample(sample(i * 0.01, 0.200, slot=(65530 + i) & 0xFFFF))  # the slot wraps at 16 bits
    assert g.verdict(0.10, 0.15) == "on"


def test_every_state_whose_interval_meets_the_span_is_checked_whatever_its_receipt_order():
    """Codex PR-c1 impl round 2 new P1: intervals do not grow with the receipt order (each STATE its own delay bound
    and count age) -- an invalid STATE received after the first right bracket but acquired inside the span is off."""
    g = gate()
    segment(g, 0.0)
    fill(g, [0.200] * 16)  # 0.00 .. 0.15: the right bracket is received at 0.15 (acquired 0.1442 .. 0.15? no: in span)
    g.note_sample(sample(0.16, 0.200))  # acquired 0.1542 .. 0.16: past the span's end 0.149 -- the first bracket
    g.note_sample(sample(0.19, 0.200, delay=0.05, status=0))  # acquired 0.1392 .. 0.19: meets the span, invalid
    assert g.verdict(0.101, 0.149).startswith("off:sample")


# --- Codex PR-c2 impl round 2 P2: what the start can already tell ----------------------------------------------------
def _state(**kw):
    from types import SimpleNamespace

    b = {**BIND, **kw}
    return SimpleNamespace(boot_id=b["boot_id"], vehicle_calibration=b["vehicle_calibration"],
                           lift_origin_count=b["lift_origin_count"], lift_epoch=b["lift_epoch"])


def test_at_the_start_every_cargo_state_the_gate_cannot_use_now_is_named_with_its_reason():
    assert gate().start_issues(_state()) == {}
    assert gate().start_issues(_state(boot_id=12)) == {"loaded": "binding:boot_id", "unloaded": "binding:boot_id"}
    assert gate().start_issues(_state(lift_origin_count=1)) == {"loaded": "binding:lift_origin_count",
                                                                "unloaded": "binding:lift_origin_count"}
    assert gate(lidar_sha256="bb").start_issues(_state()) == {"loaded": "binding:lidar_sha256",
                                                             "unloaded": "binding:lidar_sha256"}
    only = gate(approvals={"loaded": Approval((0.190, 0.210), BIND)})
    assert only.start_issues(_state()) == {"unloaded": "no_approval"}
    assert gate(reading_error_m=None).start_issues(_state()) == {"loaded": "unmeasured", "unloaded": "unmeasured"}
    assert gate().start_issues(None) == {"loaded": "no_state", "unloaded": "no_state"}


def test_count_height_is_modular_and_signed():
    # lift L2a-1 (plan 2.8): the STATE count wraps at 32 bits and count_sign may be -1
    from forklift_core.live.inside_free_gate import count_height_m

    assert count_height_m(2048 + 6400, 2048, 64000.0) == pytest.approx(0.1)
    assert count_height_m(2048 - 6400, 2048, -64000.0) == pytest.approx(0.1)
    assert count_height_m(0x00000010, 0xFFFFFFF0, 32.0) == pytest.approx(1.0)  # across the wrap
    assert count_height_m(0xFFFFFFF0, 0x00000010, 32.0) == pytest.approx(-1.0)
    assert count_height_m(0xFFFFFFF0, 0x00000010, -32.0) == pytest.approx(1.0)


def test_the_height_counts_per_m_carry_count_sign():
    import yaml

    from forklift_core.plant.real_lift import lift_from_mapping

    sec = yaml.safe_load((Path(__file__).resolve().parents[3] / "config/real/vehicle.yaml").read_text())["lift"]
    assert lift_from_mapping(sec).height_counts_per_m() is None  # today: turns_per_m unmeasured
    sec["turns_per_m"]["provenance"]["measured"] = True
    sec["turns_per_m"]["value"] = 40.0
    assert lift_from_mapping(sec).height_counts_per_m() == pytest.approx(40.0 * 4096)
    sec["count_sign"]["value"] = -1
    assert lift_from_mapping(sec).height_counts_per_m() == pytest.approx(-40.0 * 4096)


def bare(phase="approach", loaded=False, job=False, driven=(), until=30):
    """No height reading: STATEs each 10 ms from 0 to ``until`` x 10 ms, the lift driven at the ticks ``driven``."""
    g = CleanScanGate()
    g.confirm(10.0)
    g.note_segment(-5.0, phase, loaded, job)
    for i in range(until):
        g.note_sample(dataclasses.replace(sample(i * 0.01, 0.0, status=0), lift_duty_e4=-3000 if i in driven else 0))
    return g


def test_a_clean_scan_frees_without_any_height_reading():
    """2026-12-24: the truck's lift has no count at all (status 0) -- a travel leg with the lift undriven frees,
    loaded or not (a load in the beams is the layer's own check)."""
    for phase in ("observe", "approach", "return_home"):
        assert bare(phase).verdict(0.10, 0.20) == "on", phase
    assert bare("transport", loaded=True).verdict(0.10, 0.20) == "on"


def test_a_clean_scan_stays_off_in_a_pocket_or_with_the_lift_driven():
    assert bare("extract", loaded=True).verdict(0.10, 0.20) == "off:segment"
    assert bare("insert").verdict(0.10, 0.20) == "off:segment"
    assert bare(job=True).verdict(0.10, 0.20) == "off:segment"
    assert bare(driven=(15,)).verdict(0.10, 0.20) == "off:lift"
    assert bare(until=15).verdict(0.10, 0.20) == "off:samples"  # nothing heard yet past the scan's end
    g = bare(driven=(5,), until=120)
    assert g.verdict(0.40, 0.50) == "off:lift"  # 0.35 s after it was driven
    assert g.verdict(0.80, 0.90) == "on"


def test_a_clean_scan_is_no_row_4b_approval():
    assert CleanScanGate().start_issues(None) == {"loaded": "no_approval", "unloaded": "no_approval"}
