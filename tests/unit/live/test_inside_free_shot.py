"""PR-c2 C-hw row 4b (transport plan PR-c, Cx12-P2, Cx13-P2): one endpoint record per shot pairs a scan whose beam span
the operating ``to_layer_scan`` judged (the SDK's beam times; the launcher's ``raw`` source is refused) with the
trusted STATEs over that span, each with its receipt time and delay bound; a state's approval is written only from its
two endpoint records (``h - 10`` and ``h + 10``), both usable, both seen clean, with the same identifiers and LiDAR
hash. The approved range is the physical heights the two shots actually read (the low shot's highest, the high shot's
lowest), so the per-scan gate's widening is the only allowance added at run time."""

import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from forklift_core.live.inside_free_gate import BINDING_KEYS, LiftSample
from forklift_core.live.inside_free_shot import (
    ShotScan,
    approve,
    layer_evidence,
    layer_mapping,
    returns_inside_body,
    shot_record,
    write_layer_text,
)
from forklift_core.live.real_layer import RealScan, inside_free_gate_from
from forklift_core.mcu_link.messages import LiftStatus

CPM = 4096 * 25.0  # counts per metre
SHA = "c" * 64
BODY = (0.94, 0.17, 0.36)
MOUNT = (0.22, 0.0, 1.05, 0.0)
OK = int(LiftStatus.COUNT_VALID)
E, V = 0.002, 0.03  # row 3b's reading error and two-way axis speed bound
TERMS = {"reading_error_m": E, "speed_bound_mps": V}
LAYER_FILE = Path(__file__).resolve().parents[3] / "config" / "real" / "obstacle_layer_real.yaml"
EVIDENCE = layer_evidence(yaml.safe_load(LAYER_FILE.read_text(encoding="utf-8")))  # the operating layer's own rule


def sample(rx, *, count=10240, boot=5, origin=0, epoch=1, delay=0.004, status=OK, cal=77, slot=None, age=500):
    return LiftSample(rx_s=rx, delay_s=delay, boot_id=boot, vehicle_calibration=cal, count=count, origin=origin,
                      epoch=epoch, status=status, age_us=age, mcu_time_us=int(rx * 1e6), slot=slot)


def states(t0, t1, step=0.02, **kw):
    n = int(round((t1 - t0) / step)) + 1
    return [sample(t0 + k * step, slot=k, **kw) for k in range(n)]


def layer_scan(first, last, ranges=None, self_hit=None, n=8, deadline_last_s=None):
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = np.full(n, 3.0) if ranges is None else np.asarray(ranges, float)
    sh = np.zeros(n, bool) if self_hit is None else np.asarray(self_hit, bool)
    return RealScan(sensor="lidar", first_s=first, last_s=last, angles_rad=a, ranges_m=r, valid=np.isfinite(r),
                    self_hit=sh, limit_m=np.full(n, 5.7), deadline_last_s=deadline_last_s)


def shot(scans, samples, state="unloaded", end="low"):
    return shot_record(scans, samples, state=state, end=end, counts_per_m=CPM, lidar_sha256=SHA, mount=MOUNT,
                       body=BODY, board_calibration=77, evidence=EVIDENCE)


def good(t=10.0, **kw):
    return ShotScan(recv_ns=int((t + 0.12) * 1e9), scan_id=3, frame_sha256="f" * 64, scan=layer_scan(t, t + 0.1),
                    why=None, **kw)


def test_a_still_shot_pairs_the_scan_with_the_trusted_states_over_its_span():
    rec = shot([good()], states(9.8, 10.4))
    assert rec["usable"] is True and rec["reason"] is None, rec
    assert rec["state"] == "unloaded" and rec["end"] == "low"
    assert rec["scan"]["first_s"] == 10.0 and rec["scan"]["last_s"] == 10.1 and rec["scan"]["frame_sha256"] == "f" * 64
    assert rec["height_m"] == [0.1, 0.1]
    assert rec["binding"] == {"vehicle_calibration": 77, "boot_id": 5, "lift_origin_count": 0, "lift_epoch": 1,
                              "lidar_sha256": SHA}
    assert set(rec["binding"]) == set(BINDING_KEYS)
    rx = [s["rx_s"] for s in rec["states"]]
    assert rx[0] < 10.0 and rx[-1] > 10.1  # the bracketing STATEs are kept
    assert all(s["delay_s"] == 0.004 for s in rec["states"])


@pytest.mark.parametrize("why", ["no_acquisition_time", "source_mismatch", "no_beam_timing"])
def test_a_scan_without_the_sdk_beam_times_approves_nothing(why):
    raw = ShotScan(recv_ns=int(10.12e9), scan_id=3, frame_sha256="f" * 64, scan=None, why=why)
    rec = shot([raw], states(9.8, 10.4))
    assert rec["usable"] is False and rec["reason"] == why
    assert rec["refused"] == {why: 1}


@pytest.mark.parametrize("bad,reason", [
    ({"delay": None}, "sample"),                      # no delay bound for the STATE
    ({"status": int(LiftStatus.COUNT_VALID | LiftStatus.COUNT_TENTATIVE)}, "sample"),
    ({"status": 0}, "sample"),                        # count not valid
    ({"age": 0xFFFF}, "sample"),                      # age saturated
])
def test_an_untrusted_state_over_the_span_approves_nothing(bad, reason):
    s = states(9.8, 10.4)
    s[12] = sample(s[12].rx_s, slot=s[12].slot, **bad)  # rx 10.04: inside the span
    rec = shot([good()], s)
    assert rec["usable"] is False and rec["reason"] == reason, rec


def test_identifiers_changing_over_the_span_approve_nothing():
    s = states(9.8, 10.05) + [sample(10.06 + 0.02 * k, boot=6, slot=k) for k in range(10)]
    rec = shot([good()], s)
    assert rec["usable"] is False and rec["reason"] == "identifiers_changed", rec


def test_a_missing_state_over_the_span_is_a_gap():
    s = [x for x in states(9.8, 10.4) if not 10.02 < x.rx_s < 10.08]
    rec = shot([good()], s)
    assert rec["usable"] is False and rec["reason"] == "sample_gap", rec


def test_the_newest_scan_that_pairs_is_taken():
    # the record's last scan has no STATE after it; the one before is bracketed
    rec = shot([good(10.0), good(10.2), good(10.4)], states(9.8, 10.45))
    assert rec["usable"] is True and rec["scan"]["first_s"] == 10.2, rec
    assert rec["refused"] == {"samples": 1}


def test_an_unmeasured_count_scale_approves_nothing():
    rec = shot_record([good()], states(9.8, 10.4), state="loaded", end="high", counts_per_m=None, lidar_sha256=SHA,
                      mount=MOUNT, body=BODY, board_calibration=77, evidence=EVIDENCE)
    assert rec["usable"] is False and rec["reason"] == "counts_per_m_unmeasured"


def test_returns_inside_the_body_are_counted_unless_masked():
    n = 8  # beam 4 points forward (angle 0)
    r = np.full(n, 3.0)
    r[4] = 0.5  # 0.22 + 0.5 = 0.72 m ahead of the axle: inside the 0.94 m body
    r[0] = 0.3  # backward: 0.22 - 0.3 = -0.08, inside too, but masked below
    sc = layer_scan(10.0, 10.1, ranges=r, self_hit=[True] + [False] * 7)
    assert returns_inside_body(sc, MOUNT, BODY) == 1
    rec = shot([ShotScan(int(10.12e9), 3, "f" * 64, sc, None)], states(9.8, 10.4))
    assert rec["usable"] is True and rec["scan"]["returns_inside_body"] == 1


# --- the approval: two endpoint records -----------------------------------------------------------------------------
def rec_at(count_lo, count_hi=None, *, end, state="unloaded", boot=5, returns=0, usable=True):
    count_hi = count_lo if count_hi is None else count_hi
    s = states(9.8, 10.4, count=count_lo)
    s[12] = sample(s[12].rx_s, slot=s[12].slot, count=count_hi, boot=boot)  # rx 10.04: inside the span
    s = [sample(x.rx_s, slot=x.slot, count=x.count, boot=boot) for x in s]
    rec = shot([good()], s, state=state, end=end)
    rec["scan"]["returns_inside_body"] = returns
    if not usable:
        rec.update(usable=False, reason="samples")
    return rec


def test_two_clean_usable_shots_approve_only_the_heights_the_readings_prove():
    lo = rec_at(int(0.090 * CPM), int(0.0905 * CPM), end="low")
    hi = rec_at(int(0.1105 * CPM), int(0.110 * CPM), end="high")
    approval, why = approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, **TERMS)
    assert why is None, why
    # Codex PR-c2 impl round 2 P1-4: each reading may be off by the run-time gate's own band -- e plus the speed
    # bound over the reading's acquisition to the next STATE's receipt (20 ms spacing + 4 ms delay + 0.5 ms age) --
    # so the low end is raised by it and the high end lowered: the range the two shots prove, not the one they read
    band = E + V * (0.02 + 0.004 + 0.0005)
    assert approval["lift_m"] == pytest.approx([0.0905 + band, 0.110 - band], abs=1e-5)
    assert approval["binding"] == lo["binding"] == hi["binding"]


@pytest.mark.parametrize("change,reason", [
    ({"seen_clean": False}, "not_seen_clean"),
    ({"hi_boot": 6}, "binding_differs"),
    ({"hi_returns": 2}, "returns_inside_body"),
    ({"hi_usable": False}, "shot_not_usable"),
    ({"hi_state": "loaded"}, "shot_state_or_end"),
    ({"swap": True}, "shot_state_or_end"),
    ({"hi_count": int(0.08 * CPM)}, "high_end_off_target"),
    ({"hi_count": int(0.300 * CPM)}, "high_end_off_target"),  # ordered, but nowhere near h + 10 mm (round 1 P1-3)
])
def test_anything_short_of_that_approves_nothing(change, reason):
    lo = rec_at(int(0.090 * CPM), end="low")
    hi = rec_at(change.get("hi_count", int(0.110 * CPM)), end="high", boot=change.get("hi_boot", 5),
                returns=change.get("hi_returns", 0), usable=change.get("hi_usable", True),
                state=change.get("hi_state", "unloaded"))
    if change.get("swap"):
        lo, hi = hi, lo
    approval, why = approve("unloaded", lo, hi, seen_clean=change.get("seen_clean", True), travel_height_m=0.100,
                           **TERMS)
    assert approval is None and why == reason


def test_a_lidar_hash_differing_between_the_shots_approves_nothing():
    lo, hi = rec_at(int(0.090 * CPM), end="low"), rec_at(int(0.110 * CPM), end="high")
    hi["binding"]["lidar_sha256"] = "d" * 64
    assert approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, **TERMS) == (None, "binding_differs")


# --- into the layer file: the mapping the operating client reads ----------------------------------------------------
def test_the_mapping_round_trips_through_the_operating_reader_and_keeps_the_other_state():
    lo, hi = rec_at(int(0.090 * CPM), end="low"), rec_at(int(0.110 * CPM), end="high")
    approval, _ = approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, **TERMS)
    m = layer_mapping(False, "unloaded", approval, lift_speed_bound_mps=0.03, reading_error_m=0.002)
    gate = inside_free_gate_from({"grid": {"inside_free_observed": m}}, counts_per_m=CPM, lidar_sha256=SHA)
    assert gate is not None and set(gate.approvals) == {"unloaded"}
    assert gate.approvals["unloaded"].lift_m == tuple(approval["lift_m"])
    loaded = {"lift_m": [0.19, 0.21], "binding": dict(approval["binding"])}
    m2 = layer_mapping(m, "loaded", loaded, lift_speed_bound_mps=0.03, reading_error_m=0.002)
    assert set(m2) == {"lift_speed_bound_mps", "reading_error_m", "unloaded", "loaded"}
    assert m2["unloaded"] == m["unloaded"]


def test_the_layer_text_changes_only_the_one_line_and_keeps_the_comments():
    text = ("grid:\n  # a comment that must stay\n  inside_free_observed: false\n  planning_memory: false    # c\n"
            "permission:\n  latency_s: 0.30\n")
    m = {"lift_speed_bound_mps": None, "reading_error_m": 0.002,
         "unloaded": {"lift_m": [0.09, 0.11], "binding": {k: 1 for k in BINDING_KEYS}}}
    out = write_layer_text(text, m)
    import yaml

    assert yaml.safe_load(out)["grid"]["inside_free_observed"] == m
    assert "# a comment that must stay" in out and "planning_memory: false    # c" in out
    assert out.count("\n") == text.count("\n")
    with pytest.raises(ValueError):
        write_layer_text(text + "  inside_free_observed: true\n", m)  # two such lines: never guess


# --- Codex PR-c2 impl round 1 -----------------------------------------------------------------------------------------
def test_a_scan_with_no_beam_evidence_approves_nothing():
    sc = layer_scan(10.0, 10.1, ranges=np.full(8, np.inf))  # the operating layer drops it (scans_empty)
    rec = shot([ShotScan(int(10.12e9), 3, "f" * 64, sc, None)], states(9.8, 10.4))
    assert rec["usable"] is False and rec["reason"] == "empty_scan"


def test_the_span_is_widened_as_the_run_time_gate_widens_it():
    # the last beam's range (deadline_last_s .. last_s) widens both ends, as real_layer passes it to the gate (P2-4)
    sc = layer_scan(10.0, 10.1, deadline_last_s=10.05)
    s = states(9.8, 10.4)
    s[8] = sample(s[8].rx_s, slot=s[8].slot, delay=None)  # rx 9.96: outside [10.0, 10.1], inside [9.95, 10.15]
    rec = shot([ShotScan(int(10.12e9), 3, "f" * 64, sc, None)], s)
    assert rec["usable"] is False and rec["reason"] == "sample", rec


def test_a_vehicle_file_other_than_the_boards_calibration_approves_nothing():
    # the height is converted with the given vehicle file's counts per metre: it must be the board's (P1-3)
    rec = shot_record([good()], states(9.8, 10.4), state="unloaded", end="low", counts_per_m=CPM, lidar_sha256=SHA,
                      mount=MOUNT, body=BODY, board_calibration=78,
                      evidence=EVIDENCE)
    assert rec["usable"] is False and rec["reason"] == "vehicle_file_differs_from_board"


def test_a_low_end_away_from_h_minus_10_approves_nothing():
    lo, hi = rec_at(int(0.050 * CPM), end="low"), rec_at(int(0.110 * CPM), end="high")
    assert approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, **TERMS) == (None, "low_end_off_target")


def test_a_mapping_spread_over_several_lines_is_never_half_replaced():
    text = ("grid:\n  inside_free_observed:\n    reading_error_m: 0.002\n    lift_speed_bound_mps: null\n"
            "  planning_memory: false\n")
    with pytest.raises(ValueError):
        write_layer_text(text, {"lift_speed_bound_mps": None, "reading_error_m": 0.002})


# --- Codex PR-c2 impl round 2 -----------------------------------------------------------------------------------------
def test_a_scan_the_operating_layer_takes_no_evidence_from_approves_nothing():
    # P1-2 (Codex's case): every return at 0.30 m with a 0.01 m height limit -- valid, unmasked, but the layer neither
    # marks (beyond the limit) nor clears (the ray ends before the bound) along any beam, so it never places the scan
    sc = layer_scan(10.0, 10.1, ranges=np.full(8, 0.30))
    sc = dataclasses.replace(sc, limit_m=np.full(8, 0.01))
    rec = shot([ShotScan(int(10.12e9), 3, "f" * 64, sc, None)], states(9.8, 10.4))
    assert rec["usable"] is False and rec["reason"] == "empty_scan", rec


def test_a_scan_the_layer_refuses_by_its_structure_approves_nothing():
    sc = dataclasses.replace(layer_scan(10.0, 10.1), sensor="front_lidar")
    rec = shot([ShotScan(int(10.12e9), 3, "f" * 64, sc, None)], states(9.8, 10.4))
    assert rec["usable"] is False and rec["reason"] == "unknown_sensor", rec


@pytest.mark.parametrize("terms", [{"reading_error_m": None, "speed_bound_mps": V},
                                   {"reading_error_m": E, "speed_bound_mps": None}])
def test_without_both_error_terms_nothing_is_approved(terms):
    lo, hi = rec_at(int(0.090 * CPM), end="low"), rec_at(int(0.110 * CPM), end="high")
    assert approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, **terms) == (None,
                                                                                         "error_terms_unmeasured")


def test_a_reading_error_wider_than_the_shots_leaves_no_proven_range():
    lo, hi = rec_at(int(0.090 * CPM), end="low"), rec_at(int(0.110 * CPM), end="high")
    assert approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, reading_error_m=0.011,
                   speed_bound_mps=V) == (None, "no_proven_range")


def test_the_run_time_gate_turns_on_only_inside_what_the_shots_proved():
    # Codex's case: e 2 mm, shots read 90 / 110 mm -> the run's 93 mm reading (true height may be 91 mm) is off
    lo, hi = rec_at(int(0.090 * CPM), end="low"), rec_at(int(0.110 * CPM), end="high")
    approval, _ = approve("unloaded", lo, hi, seen_clean=True, travel_height_m=0.100, **TERMS)
    m = layer_mapping(False, "unloaded", approval, lift_speed_bound_mps=V, reading_error_m=E)
    for h, want in ((0.093, "off:height"), (0.100, "on")):
        gate = inside_free_gate_from({"grid": {"inside_free_observed": m}}, counts_per_m=CPM, lidar_sha256=SHA)
        for s in states(9.8, 10.4, count=int(h * CPM)):
            gate.note_sample(s)
        gate.note_segment(0.0, "transport", False, False)
        gate.confirm(20.0)
        assert gate.verdict(10.0, 10.1) == want, h
