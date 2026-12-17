"""C14 ``jetson_load`` (docs/plans/2026-12-07-c14-jetson-load-check.md): tools/jetson_load_check.py reads one
operating run's record and judges the 50 Hz tick, the STATE age, the 25 ms send gate over the normal DRIVE candidates
and the layer's deadline events, and proposes the seven binds -- or says it cannot tell."""

import hashlib
import json
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import jetson_load_check as chk  # noqa: E402

MS = 1_000_000
TICK = 20 * MS
IMAGE_ID = "sha256:" + "ab" * 32
NR_HEAD = {"rule": "nr1-sector20-edge1-pad1-v1", "clear_m": 1.5, "self_mask_rad": [[0.1, 0.2]], "band_limit_m": 5.0}
STOP = {n: f"{i:x}" * 64 for i, n in enumerate(("layer", "budget", "odometry_age", "vehicle", "watch"), start=1)}
STANDARD_ANS = 0x81  # lidar.yaml scan_modes.Standard
TAKEN = {f"taken_source:{IMAGE_ID}|{STANDARD_ANS}|nr1": 300}


def lidar_file(tmp_path, *, applies=True):
    raw = yaml.safe_load((ROOT / "config" / "real" / "lidar.yaml").read_text(encoding="utf-8"))
    raw["timing"] = {**(raw.get("timing") or {}), "applies_to": {"image_id": IMAGE_ID} if applies else None}
    p = tmp_path / "lidar.yaml"
    p.write_text(yaml.safe_dump(raw), encoding="utf-8")
    return p, raw


def head(lidar_path, **kw):
    sha = hashlib.sha256(Path(lidar_path).read_bytes()).hexdigest()
    return {"t": "head", "synthetic": False, "start_ns": 0, "hashes": {**STOP, "lidar": sha}, "no_return": NR_HEAD,
            "state_rule": "host_receipt", "state_max_age_s": 0.05, "kernels": {"mode": "numba", "warm_up_s": 1.0},
            **kw}


def run_rows(lidar_path, *, n=600, gate_ms=3.0, state_lag_ms=5.0, late=None, extra=(), head_kw=None,
             verdicts=None, installs=100, end=True, end_kw=None, taken=None, due=True):
    """``n`` 50 Hz ticks, each with a STATE, one queued drive frame and its gate row before the tick row (the loop
    emits during the cycle, the tick row after it). ``late``: {tick index: interval ms} (a slow start);
    ``verdicts``: {tick index: verdict}. Each tick carries the boundary it ran for as real_run schedules it (``nxt``
    one period on, missed boundaries skipped after a tick that ended past it); ``due=False`` leaves it out."""
    rows = [head(lidar_path, **(head_kw or {}))]
    t = 1_000 * MS
    nxt = t
    for k in range(n):
        if k:
            nxt += TICK
            after = t + 4 * MS  # the previous tick's end (elapsed 4 ms)
            if after >= nxt:
                nxt += ((after - nxt) // TICK + 1) * TICK
            t += int((late or {}).get(k, 20) * MS)
        rows.append({"t": "state", "rx_ns": t - int(state_lag_ms * MS), "boot": 1, "mode": "ARMED"})
        seq = k + 1
        rows.append({"t": "frame_queued", "seq": seq, "purpose": "drive", "decided_ns": t})
        ns0 = t + int(gate_ms * MS)
        rows.append({"t": "gate", "seq": seq, "kind": "DRIVE", "continuing": False, "ns0": ns0, "ns": ns0 + 5 * MS,
                     "judged_ns": ns0 + 1 * MS, "verdict": (verdicts or {}).get(k, "pass")})
        rows.append({"t": "tick", "ns": t, "core_t": (t - 1_000 * MS) / 1e9,
                     "interval_s": None if k == 0 else (late or {}).get(k, 20) / 1e3, "elapsed_s": 0.004,
                     **({"due_ns": nxt} if due else {})})
    rows.extend(extra)
    if end:
        rows.append({"t": "end", "reason": "deadline", "closing": "confirmed", "record_incomplete": None,
                     "end_due_ns": (nxt + TICK) if due else None,
                     "layer_counts": {"scans": 300, "installs": installs},
                     "scan_counts": {"delivered": 300, **(TAKEN if taken is None else taken)}, **(end_kw or {})})
    return rows


def write(tmp_path, rows):
    p = tmp_path / "run.jsonl"
    p.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    return p


def judge(tmp_path, rows, lidar_path, **kw):
    return chk.check(write(tmp_path, rows), lidar_path, **kw)


def test_a_run_inside_every_limit_passes_and_proposes_the_six_binds(tmp_path):
    lp, raw = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp), lp)
    assert r["verdict"] == "pass", r["why"]
    assert r["gate"]["candidates"] == 600 and r["gate"]["over_budget"] == 0
    b = r["binds"]
    assert b["stop_files"] == STOP and b["kernels"] == "numba"
    assert b["scan_image_tag"] == raw["scan_image"]["arm64"] and b["scan_mode"] == raw["scan_mode"]
    assert b["scan_image"] == IMAGE_ID and b["scan_ranges"] == "nr1"
    canon = json.dumps(NR_HEAD, sort_keys=True, separators=(",", ":")).encode("utf-8")
    assert b["no_return_policy_sha256"] == hashlib.sha256(canon).hexdigest()
    e = r["proposed_entry"]
    assert e["result"] == "passed" and e["kind"] == "operating" and e["binds"] == b
    assert e["record"]["sha256"] == hashlib.sha256((tmp_path / "run.jsonl").read_bytes()).hexdigest()


def test_the_policy_hash_is_the_preconditions_own_rule():
    """The head's ``no_return`` (policy_head of the run's policy, real_run.prepare_run) hashed by the tool is the
    sha256 the preconditions compute from the same lidar, chassis and layer bytes."""
    from forklift_core.live import real_preconditions as rp
    from forklift_core.plant.real_vehicle import chassis_path_from
    from forklift_core.sensors.lidar_cfg import lidar_config_from, policy_head, run_no_return_policy

    real = ROOT / "config" / "real"
    lidar_bytes = (real / "lidar.yaml").read_bytes()
    vehicle_path = (real / "vehicle.yaml").resolve()
    chassis = yaml.safe_load(chassis_path_from(vehicle_path, yaml.safe_load(vehicle_path.read_text())).read_text())
    layer = yaml.safe_load((real / "obstacle_layer_real.yaml").read_text())
    head_policy = policy_head(run_no_return_policy(lidar_config_from(yaml.safe_load(lidar_bytes)), chassis=chassis,
                                                   layer_cfg=layer))
    head_policy = json.loads(json.dumps(head_policy))  # as the record keeps it
    want = rp.no_return_policy_sha256_of(lidar_bytes, vehicle_path, real / "obstacle_layer_real.yaml")
    assert want is not None and chk.policy_sha256(head_policy) == want


@pytest.mark.parametrize("change, why", [
    ({"late": {300: 45}}, "tick"),               # a skipped 50 Hz boundary
    ({"state_lag_ms": 51.0}, "state"),          # every STATE older than 50 ms at its tick
    ({"gate_ms": 26.0}, "gate"),                # the send gate past 25 ms after the tick's start
    ({"n": 499}, "gate"),                       # fewer than 500 normal DRIVE candidates
    ({"verdicts": {10: "tick_slow:wait"}}, "gate"),
    ({"verdicts": {10: "write_late:alarm"}}, "gate"),
    ({"verdicts": {10: "measurement_stale:alarm"}}, "gate"),
    ({"installs": 0}, "layer"),                 # the layer never installed: nothing was judged on time
    ({"taken": {}}, "layer"),                   # installs without a scan taken (a scanless grid)
    ({"end_kw": {"reason": "link_lost"}}, "state"),
    ({"extra": [{"t": "cause", "ns": 1, "why": "measurement_stale", "where": "send"}]}, "state"),
    ({"verdicts": {10: "evidence_slow:alarm"}}, "gate"),
    ({"extra": [{"t": "tick", "ns": 99_000 * MS, "due_ns": 99_000 * MS, "interval_s": 0.02, "reason": "tick_slow",
                 "branch": "wait"}]}, "gate"),
    ({"end_kw": {"reason": "source_fatal:scan"}}, "end"),       # a run the runner did not end cleanly
    ({"end_kw": {"closing": "disarm_unconfirmed"}}, "end"),
    ({"end_kw": {"end_fields_error": "results"}}, "end"),
    ({"head_kw": {"no_return": {"rule": "nr1-sector20-edge1-pad1-v1", "disabled": True}}}, "layer"),
])
def test_one_breach_fails(tmp_path, change, why):
    lp, _raw = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp, **change), lp)
    assert r["verdict"] == "fail" and any(w.startswith(why) for w in r["why"]), r["why"]


@pytest.mark.parametrize("row", [
    {"t": "cause", "ns": 2_000 * MS, "why": "layer_latency_exceeded", "where": "emergency"},
    {"t": "gate", "seq": 9_999, "kind": "DRIVE", "continuing": False, "ns0": 2_000 * MS, "ns": 2_001 * MS,
     "judged_ns": None, "verdict": "layer_overdue:wait"},
    {"t": "frame_queued", "seq": 9_998, "purpose": "hold", "decided_ns": 2_000 * MS, "why": "layer:layer_overdue"},
    {"t": "tick", "ns": 99_000 * MS, "due_ns": 99_000 * MS, "interval_s": 0.02, "elapsed_s": 0.004,
     "overdue_since": 98.0},
    {"t": "cause", "ns": 2_000 * MS, "why": "layer_worker_dead", "where": "emergency"},
])
def test_a_layer_deadline_event_in_the_judged_window_fails(tmp_path, row):
    lp, _raw = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp, extra=[row]), lp)
    assert r["verdict"] == "fail" and any(w.startswith("layer") for w in r["why"]), r["why"]


def test_hold_and_continuing_frames_are_not_candidates(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    extra = [{"t": "frame_queued", "seq": 5_000, "purpose": "hold", "decided_ns": 1},
             {"t": "gate", "seq": 5_000, "kind": "DRIVE", "continuing": False, "ns0": 1, "ns": 2, "judged_ns": 2,
              "verdict": "pass"},
             {"t": "gate", "seq": 1, "kind": "DRIVE", "continuing": True, "ns0": 1, "ns": 2, "judged_ns": 2,
              "verdict": "pass"}]
    r = judge(tmp_path, run_rows(lp, extra=extra), lp)
    assert r["gate"]["candidates"] == 600


@pytest.mark.parametrize("taken, why", [
    ({f"taken_source:{IMAGE_ID}|{STANDARD_ANS}|nan0": 300}, "binds:scan_ranges"),   # Standard must give nr1
    ({f"taken_source:{IMAGE_ID}|132|nan0": 300}, "binds:scan_mode"),                # an Ultra answer under Standard
    ({f"taken_source:sha256:{'cd' * 32}|{STANDARD_ANS}|nr1": 300}, "binds:scan_image"),  # another image ran
    ({**TAKEN, f"taken_source:{IMAGE_ID}|{STANDARD_ANS}|none": 3}, "binds:scan_source"),  # two kinds in one run
])
def test_the_frames_that_ran_decide_the_scan_binds(tmp_path, taken, why):
    lp, _raw = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp, taken=taken), lp)
    assert r["verdict"] == "undecidable" and any(w.startswith(why) for w in r["why"]), r["why"]


def test_a_state_received_inside_the_tick_is_not_its_age_and_a_gap_between_states_fails(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    rows = run_rows(lp, state_lag_ms=-3.0)  # each STATE read 3 ms after its tick's start (recorded before the tick)
    r = judge(tmp_path, rows, lp)
    assert r["verdict"] == "pass", r["why"]
    assert r["state"]["age"]["max_ms"] == pytest.approx(17.0)  # the previous tick's STATE: never a negative age
    gap = [x for x in rows if not (x.get("t") == "state" and 3_000 * MS < x["rx_ns"] < 3_060 * MS)]
    r = judge(tmp_path, gap, lp)
    assert r["verdict"] == "fail" and any(w.startswith("state") for w in r["why"]), r["why"]


def test_the_closing_schedule_is_not_a_skipped_tick(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    last = 1_000 * MS + 599 * TICK
    closing = {"t": "tick", "ns": last + 7 * MS, "interval_s": 0.007, "elapsed_s": 0.001, "branch": "closing"}
    r = judge(tmp_path, run_rows(lp, extra=[closing]), lp)
    assert r["verdict"] == "pass" and r["ticks"]["skipped"] == 0, r["why"]


def test_a_reused_seq_queued_as_a_hold_is_not_a_candidate(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    extra = [{"t": "frame_queued", "seq": 1, "purpose": "hold", "decided_ns": 1},
             {"t": "gate", "seq": 1, "kind": "DRIVE", "continuing": False, "ns0": 1, "ns": 2, "judged_ns": 2,
              "verdict": "pass"},
             {"t": "tick", "ns": 99_000 * MS, "due_ns": 99_000 * MS, "interval_s": 0.02, "elapsed_s": 0.004}]
    r = judge(tmp_path, run_rows(lp, extra=extra), lp)
    assert r["gate"]["candidates"] == 600


@pytest.mark.parametrize("rows_kw, lidar_kw, why", [
    ({"end": False}, {}, "no_end_row"),
    ({"end_kw": {"record_incomplete": "queue_full"}}, {}, "record_incomplete"),
    ({}, {"applies": False}, "binds"),                      # no timing applies_to: no image ID that ran
])
def test_what_cannot_be_told_is_undecidable(tmp_path, rows_kw, lidar_kw, why):
    lp, _raw = lidar_file(tmp_path, **lidar_kw)
    r = judge(tmp_path, run_rows(lp, **rows_kw), lp)
    assert r["verdict"] == "undecidable" and any(w.startswith(why) for w in r["why"]), r["why"]


def test_the_run_kind_is_named(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    assert judge(tmp_path, run_rows(lp, head_kw={"no_return": None, "synthetic": True}), lp)["kind"] == "hil"
    sha = hashlib.sha256(lp.read_bytes()).hexdigest()
    replay = {"synthetic": True, "hashes": {**STOP, "lidar": sha, "replay_record": "e" * 64}}
    r = judge(tmp_path, run_rows(lp, head_kw=replay), lp)
    assert r["kind"] == "replay_hil" and r["verdict"] == "pass", r["why"]


def test_a_lidar_file_other_than_the_runs_is_undecidable(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    rows = run_rows(lp)
    lp.write_text(lp.read_text(encoding="utf-8") + "\n# edited\n", encoding="utf-8")
    r = judge(tmp_path, rows, lp)
    assert r["verdict"] == "undecidable" and any(w.startswith("lidar") for w in r["why"])


def test_the_cli_exit_codes(tmp_path, capsys):
    lp, _raw = lidar_file(tmp_path)
    p = write(tmp_path, run_rows(lp))
    out = tmp_path / "c14.json"
    assert chk.main([str(p), "--lidar", str(lp), "--json", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["verdict"] == "pass"
    p.write_text("".join(json.dumps(r) + "\n" for r in run_rows(lp, gate_ms=26.0)), encoding="utf-8")
    assert chk.main([str(p), "--lidar", str(lp)]) == 1
    p.write_text("".join(json.dumps(r) + "\n" for r in run_rows(lp, end=False)), encoding="utf-8")
    assert chk.main([str(tmp_path), "--lidar", str(lp)]) == 2  # a run folder is read as its run.jsonl


def test_a_skip_is_told_by_the_runners_boundary_and_a_record_without_it_cannot_tell(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp, late={300: 45}), lp)  # woke 25 ms late, ended past the next boundary
    assert r["ticks"]["skipped"] == 1 and r["ticks"]["late"]["max_ms"] == pytest.approx(25.0), r["ticks"]
    r = judge(tmp_path, run_rows(lp, late={300: 35}), lp)  # late but back before the next boundary: none skipped
    assert r["verdict"] == "pass" and r["ticks"]["skipped"] == 0, r["why"]
    r = judge(tmp_path, run_rows(lp, due=False), lp)
    assert r["verdict"] == "undecidable" and r["ticks"]["skipped"] is None
    assert any(w.startswith("tick:no due_ns") for w in r["why"]), r["why"]
    r = judge(tmp_path, run_rows(lp, due=False, gate_ms=26.0), lp)  # a breach still fails without the schedule
    assert r["verdict"] == "fail", r["why"]


@pytest.mark.parametrize("head_kw, end_kw, why", [
    ({"not_for_judgement": True}, {}, "rehearsal"),           # a config outside config/real (real_run head)
    ({"synthetic_inputs": True}, {}, "rehearsal"),
    ({}, {"results": [{"outcome": "done", "bypassed": ["layer_timing"]}]}, "bypass:layer_timing"),
])
def test_a_record_that_is_no_evidence_is_undecidable_even_with_a_breach(tmp_path, head_kw, end_kw, why):
    lp, _raw = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp, head_kw=head_kw, end_kw=end_kw, gate_ms=26.0), lp)
    assert r["verdict"] == "undecidable" and any(w.startswith(why) for w in r["why"]), r["why"]


def test_layer_events_before_the_first_candidate_are_the_start_up_and_reported_apart(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    early = {"t": "cause", "ns": 500 * MS, "why": "layer_overdue", "where": "send"}  # before the 1000 ms first tick
    rows = run_rows(lp)
    rows.insert(1, early)
    r = judge(tmp_path, rows, lp)
    assert r["verdict"] == "pass", r["why"]
    assert r["layer"]["start_up_events"] == 1 and r["layer"]["recorded_deadline_events"] == 0
    assert r["layer"]["window_start_ns"] == 1_000 * MS


def test_a_map_late_for_over_a_second_before_the_first_candidate_still_fails(tmp_path):
    """Waited for since 2026-12-18; it ended the mission before, and the judgement stays what it was."""
    lp, _raw = lidar_file(tmp_path)
    for since, judged in ((0.0, 0), (-1.2, 1)):
        rows = run_rows(lp)
        start = next(r for r in rows if r.get("start_ns") is not None)["start_ns"]
        rows.insert(1, {"t": "tick", "ns": start + 1 * MS, "overdue_since": since})
        r = judge(tmp_path, rows, lp)
        assert r["layer"]["recorded_deadline_events"] == judged, (since, r["layer"])


def test_a_row_after_the_end_leaves_the_record_unread(tmp_path):
    lp, _raw = lidar_file(tmp_path)
    rows = run_rows(lp) + [{"t": "state", "rx_ns": 99_000 * MS}]
    r = judge(tmp_path, rows, lp)
    assert r["verdict"] == "undecidable" and any(w.startswith("no_end_row") for w in r["why"]), r["why"]


def test_review3_a_latch_before_the_first_candidate_still_fails(tmp_path):
    """Codex impl r3 P2-1: the planning snapshot and the watchdog run before arming; only the transient overdue is the
    start-up's."""
    lp, _raw = lidar_file(tmp_path)
    for why in ("layer_latency_exceeded", "layer_worker_dead"):
        rows = run_rows(lp)
        rows.insert(1, {"t": "cause", "ns": 500 * MS, "why": why, "where": "emergency"})
        r = judge(tmp_path, rows, lp)
        assert r["verdict"] == "fail" and r["layer"]["recorded_deadline_events"] == 1, r["why"]


def test_review3_a_layer_timing_bypass_between_missions_is_no_evidence(tmp_path):
    """Codex impl r3 P2-2: a bypass applied while no mission ran is in no result, only in the session's history."""
    lp, _raw = lidar_file(tmp_path)
    ev = [{"ns": 5_000 * MS, "event": "bypass_on", "check": "layer_timing", "lease_id": 1},
          {"ns": 6_000 * MS, "event": "bypass_off", "check": "layer_timing", "lease_id": 1}]
    r = judge(tmp_path, run_rows(lp, end_kw={"bypass_events": ev}), lp)
    assert r["verdict"] == "undecidable" and any(w.startswith("bypass:layer_timing") for w in r["why"]), r["why"]
    other = [{"ns": 5_000 * MS, "event": "bypass_on", "check": "d5_pocket", "lease_id": 1}]
    assert judge(tmp_path, run_rows(lp, end_kw={"bypass_events": other}), lp)["verdict"] == "pass"


def test_review3_a_skip_after_the_last_tick_is_told_by_the_end_boundary(tmp_path):
    """Codex impl r3 P2-3: the last tick ran past two boundaries and the deadline came before a next tick."""
    lp, _raw = lidar_file(tmp_path)
    last_due = 1_000 * MS + 599 * TICK
    r = judge(tmp_path, run_rows(lp, end_kw={"end_due_ns": last_due + 3 * TICK}), lp)
    assert r["verdict"] == "fail" and r["ticks"]["skipped"] == 2, r["ticks"]


def test_review3_a_cut_last_line_is_undecidable_not_an_exception(tmp_path):
    """Codex impl r3 P2-4."""
    lp, _raw = lidar_file(tmp_path)
    p = write(tmp_path, run_rows(lp))
    p.write_bytes(p.read_bytes() + b'{"t":"en')
    r = chk.check(p, lp)
    assert r["verdict"] == "undecidable" and any(w.startswith("unreadable_lines") for w in r["why"]), r["why"]
    assert chk.main([str(p), "--lidar", str(lp)]) == 2


@pytest.mark.parametrize("kernels", [{"mode": "reference", "warm_up_s": 0.0}, {"mode": "numpy", "warm_up_s": 0.0}, None])
def test_a_run_not_on_numba_is_undecidable(tmp_path, kernels):
    """2026-12-07 (lead): numba on the Jetson; C14 binds the kernels the run computed with."""
    lp, _ = lidar_file(tmp_path)
    r = judge(tmp_path, run_rows(lp, head_kw={"kernels": kernels}), lp)
    assert r["verdict"] == "undecidable" and r["binds"]["kernels"] is None
    assert any(w.startswith("binds:kernels") for w in r["why"])
