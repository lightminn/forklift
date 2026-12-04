"""The vehicle.yaml lift section (lift multi-turn plan 2.7): normalisation, bounds, the build flags."""

import copy
import hashlib

import pytest

from forklift_core.plant.real_lift import (
    EXCEPTION_DECISION,
    MEASURED_ITEMS,
    lift_build_flags,
    lift_from_mapping,
    phase_ok,
    provisional_section,
)

MEASURED = {"source": "test_record", "measured": True, "until": "done"}


def measured_section(**override):
    sec = copy.deepcopy(provisional_section())
    for k in MEASURED_ITEMS:
        sec[k]["provenance"] = dict(MEASURED)
    sec["floor_phase"] = {"value": 2048, "provenance": dict(MEASURED)}
    sec["floor_phase_tol"] = {"value": 200, "provenance": dict(MEASURED)}
    sec.update(override)
    return sec


def test_absent_section_is_the_provisional_one(tmp_path):
    a = lift_from_mapping(None)
    b = lift_from_mapping(provisional_section())
    assert a.section == b.section and a.fingerprint == b.fingerprint
    assert a.value("step_per_ms") == 512 and a.value("gap_us") == 3000 and a.value("zero_near") == 512
    assert a.value("max_duty_e4") == 2000 and a.counts_per_m == 4096 * 4.0
    assert a.value("bundle_max_us") == 200
    assert lift_build_flags(a, tmp_path) == (False, False, False)


def test_measured_needs_every_item(tmp_path):
    assert lift_build_flags(lift_from_mapping(measured_section()), tmp_path) == (True, True, True)
    for k in MEASURED_ITEMS:
        sec = measured_section()
        sec[k]["provenance"]["measured"] = False
        assert lift_build_flags(lift_from_mapping(sec), tmp_path) == (False, False, True), k


@pytest.mark.parametrize(("phase", "tol", "ok"), [
    (2048, 200, True),
    (713, 200, True),  # 713 > 200 + 512
    (712, 200, False),  # on the zero band's edge
    (4096 - 713, 200, True),
    (4096 - 712, 200, False),
    (0, 0, False),
    (2048, None, False),
    (None, 200, False),
])
def test_phase_ok_keeps_the_floor_out_of_the_zero_band(phase, tol, ok):
    sec = measured_section(floor_phase={"value": phase, "provenance": dict(MEASURED)},
                           floor_phase_tol={"value": tol, "provenance": dict(MEASURED)})
    assert phase_ok(lift_from_mapping(sec)) is ok


def test_an_unmeasured_phase_does_not_open(tmp_path):
    sec = measured_section()
    sec["floor_phase"]["provenance"]["measured"] = False
    assert lift_build_flags(lift_from_mapping(sec), tmp_path) == (True, False, False)


def _record(fp, *, decision=EXCEPTION_DECISION, accepted="true", by="lead", body=""):
    return (f"---\nlift_operating_exception:\n  decision: {decision}\n  lift_fingerprint: {fp}\n"
            f"  residual_risk_accepted: {accepted}\n  approved_by: {by}\n---\n{body}")


def _exception(tmp_path, cfg_section, *, text=None):
    fp = lift_from_mapping(cfg_section).fingerprint
    rec = tmp_path / "docs" / "decision.md"
    rec.parent.mkdir(parents=True, exist_ok=True)
    rec.write_text(text if text is not None else _record(fp), encoding="utf-8")
    return {"record": "docs/decision.md", "sha256": hashlib.sha256(rec.read_bytes()).hexdigest()}


NO_PHASE = {"value": None, "provenance": dict(MEASURED)}


def test_the_phase_exception_binds_to_the_record_and_the_section(tmp_path):
    base = measured_section(floor_phase=dict(NO_PHASE))
    ex = _exception(tmp_path, base)
    good = lift_from_mapping({**base, "operating_exception": ex})
    assert lift_build_flags(good, tmp_path) == (True, True, False)
    # an unmeasured section never opens, exception or not
    unmeasured = copy.deepcopy(base)
    unmeasured["turns_per_m"]["provenance"]["measured"] = False
    ex3 = _exception(tmp_path, unmeasured)
    assert lift_build_flags(lift_from_mapping({**unmeasured, "operating_exception": ex3}), tmp_path) == \
        (False, False, False)


def test_phase_values_left_in_an_excepted_section_do_not_turn_the_check_on(tmp_path):
    """Codex lift r19 P2 (L2): the values' presence is not the check -- an approved exception whose phase is
    unmeasured (or inside the zero band) homes without check 4."""
    base = measured_section()
    base["floor_phase"] = {"value": 300, "provenance": dict(MEASURED)}  # inside tol + zero_near: not phase_ok
    ex = _exception(tmp_path, base)
    flags = lift_build_flags(lift_from_mapping({**base, "operating_exception": ex}), tmp_path)
    assert flags == (True, True, False)


@pytest.mark.parametrize("make", [
    # Codex lift r19 P1: a record that forbids, holds or only quotes the waiver approves nothing
    lambda fp: _record(fp, decision="forbid_skip_floor_phase_check"),
    lambda fp: _record(fp, decision="pending"),
    lambda fp: f"lift_fingerprint: {fp}\n위상 검사 생략 금지\n",
    lambda fp: f"> decision: {EXCEPTION_DECISION}\n> lift_fingerprint: {fp}\n",
    lambda fp: _record(fp, accepted="false"),
    lambda fp: _record(fp, by="''"),
    lambda fp: _record("0" * 64),
    lambda fp: _record(fp).replace("  approved_by: lead\n", ""),
    lambda fp: _record(fp).replace("---\n", "", 1),
    # Codex lift r20 P1: a duplicate key is refused whichever value comes last, in the approval and above it
    lambda fp: _record(fp).replace("  decision:", "  decision: forbid_skip_floor_phase_check\n  decision:"),
    lambda fp: _record(fp).replace(f"  decision: {EXCEPTION_DECISION}\n",
                                   f"  decision: {EXCEPTION_DECISION}\n  decision: forbid_skip_floor_phase_check\n"),
    lambda fp: _record(fp).replace("  residual_risk_accepted: true\n",
                                   "  residual_risk_accepted: false\n  residual_risk_accepted: true\n"),
    lambda fp: _record(fp).replace("  residual_risk_accepted: true\n",
                                   "  residual_risk_accepted: true\n  residual_risk_accepted: false\n"),
    lambda fp: _record(fp).replace("---\nlift_operating_exception:",
                                   "---\nlift_operating_exception:\n  decision: forbid_skip_floor_phase_check\n"
                                   "lift_operating_exception:", 1),
    lambda fp: _record(fp).replace("\n---\n", "\nlift_operating_exception:\n  decision: pending\n---\n", 1),
])
def test_a_record_that_does_not_approve_is_refused(tmp_path, make):
    base = measured_section(floor_phase=dict(NO_PHASE))
    ex = _exception(tmp_path, base, text=make(lift_from_mapping(base).fingerprint))
    with pytest.raises(ValueError):
        lift_build_flags(lift_from_mapping({**base, "operating_exception": ex}), tmp_path)


def test_a_named_record_that_moved_or_changed_is_refused_not_ignored(tmp_path):
    """Codex lift r19 P2-1: one calibration ID builds one way -- a named exception that does not hold stops the
    build instead of quietly leaving OPERATING 0."""
    base = measured_section(floor_phase=dict(NO_PHASE))
    ex = _exception(tmp_path, base)
    (tmp_path / "docs" / "decision.md").write_text(_record("1" * 64), encoding="utf-8")
    with pytest.raises(ValueError):
        lift_build_flags(lift_from_mapping({**base, "operating_exception": ex}), tmp_path)
    with pytest.raises(ValueError):
        lift_build_flags(lift_from_mapping({**base, "operating_exception": {**ex, "record": "nope.md"}}), tmp_path)
    changed = copy.deepcopy(base)  # one value changed after the record named the section
    changed["max_duty_e4"]["value"] = 1500
    ex2 = _exception(tmp_path, base)
    with pytest.raises(ValueError):
        lift_build_flags(lift_from_mapping({**changed, "operating_exception": ex2}), tmp_path)


def test_the_fingerprint_leaves_out_only_the_exception(tmp_path):
    a = lift_from_mapping(measured_section())
    ex = _exception(tmp_path, measured_section())
    assert lift_from_mapping({**measured_section(), "operating_exception": ex}).fingerprint == a.fingerprint
    assert lift_from_mapping(measured_section(calibration_id="lift-1")).fingerprint != a.fingerprint


@pytest.mark.parametrize("mutate", [
    lambda s: s.pop("gap_us"),
    lambda s: s.update(extra=1),
    lambda s: s["count_sign"].update(value=0),
    lambda s: s["duty_sign"].update(value=True),
    lambda s: s["travel_m"].update(value=[0.25, -0.01]),
    lambda s: s["max_duty_e4"].update(value=10001),
    lambda s: s["zero_near"].update(value=2048),
    lambda s: s["home_profiles"].update(value=[[600, 1500]] * 2),
    lambda s: s["home_profiles"].update(value=[[801, 1500]]),
    lambda s: s["home_profiles"].update(value=[[600, 1501]]),
    lambda s: s["home_profiles"].update(value=[[1, 1], [2, 2], [3, 3], [4, 4], [5, 5]]),
    lambda s: s["floor_phase_tol"].update(value=513),
    lambda s: s["floor_phase"].update(value=4096),
    lambda s: s["turns_per_m"].update(value=float("nan")),
    lambda s: s["turns_per_m"].pop("provenance"),
    lambda s: s.update(operating_exception={"record": "../x.md", "sha256": "0" * 64}),
    lambda s: s.update(operating_exception={"record": "/abs.md", "sha256": "0" * 64}),
    lambda s: s.update(operating_exception={"record": "x.md", "sha256": "abc"}),
    lambda s: s.update(calibration_id=""),
    # the counter's window: 1536 counts in a gap with zero_near 512
    lambda s: s["step_per_ms"].update(value=513),
    lambda s: s["max_motor_rps"].update(value=125.1),
    # Codex lift r23: the longest read the counter takes -- its lower interval bound is the gap less two reads, so a
    # 1 ms interval keeps a positive bound
    lambda s: s["bundle_max_us"].update(value=0),
    lambda s: s["bundle_max_us"].update(value=500),
    lambda s: (s["gap_us"].update(value=300), s["bundle_max_us"].update(value=150)),
    lambda s: s["zero_near"].update(value=513),
    # Codex lift r18 P2-3: a narrow zero band does not widen the 1536 budget
    lambda s: (s["zero_near"].update(value=0), s["gap_us"].update(value=1000), s["step_per_ms"].update(value=2048),
               s["max_motor_rps"].update(value=100.0)),
    lambda s: (s["zero_near"].update(value=0), s["gap_us"].update(value=1000), s["step_per_ms"].update(value=100),
               s["max_motor_rps"].update(value=500.0)),
])
def test_bad_sections_are_refused(mutate):
    sec = provisional_section()
    mutate(sec)
    with pytest.raises(ValueError):
        lift_from_mapping(sec)


def test_the_window_edge_is_accepted():
    sec = provisional_section()
    sec["gap_us"]["value"] = 1000
    sec["step_per_ms"]["value"] = 1536
    sec["max_motor_rps"]["value"] = 375.0
    assert lift_from_mapping(sec).value("step_per_ms") == 1536
