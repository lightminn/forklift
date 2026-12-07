"""console/web/js/realpanel.js, #23 C3 (docs/plans/2026-12-07-real-return-progress.md): on the real core a stalled
return no longer ends on a progress judgement; the run's deadline reached in a running return after its withdrawn
answer, with no latch in the mission, is offered the teleop-assisted finish under the same row 4b frame -- any other
end the field recovery or nothing. The two new warnings show their latest row with the mission's count."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js")

DRIVER = """
import * as P from "file://%s";
const snap = (more = {}) => ({cause: "deadline", time_s: 500, mission_id: 2, phase: "return_home", status: "running",
  withdrawn: true, latched_in_mission: false, emergency_queued: false, ...more});
const fin = (more = {}, s = {}) => P.finalText({t: "real_final", exit: 1, verdict: "not_done", reason: "deadline",
  record_complete: true, claim_released: true, closing: "confirmed", insert_record: {state: "closed", mission_id: 2},
  last_result: null, inside_free_unapproved: ["loaded", "unloaded"], end_snapshot: snap(s), stall_warnings: 3, ...more});
const out = {};
out.ok = fin();
out.no = {
  signal: fin({reason: "signal"}, {cause: "signal"}),
  latched: fin({}, {latched_in_mission: true}),
  queued: fin({}, {emergency_queued: true}),
  cancelling: fin({}, {status: "cancelling"}),
  transport: fin({}, {phase: "transport"}),
  not_withdrawn: fin({}, {withdrawn: false}),
  unconfirmed: fin({closing: "disarm_unconfirmed"}),
  incomplete: fin({record_complete: false, exit: 3, verdict: "record_incomplete"}),
  kept: fin({claim_released: false}),
  open: fin({insert_record: {state: "durable", mission_id: 2}}),
  other_mission: fin({insert_record: {state: "closed", mission_id: 1}}),
  approved: fin({inside_free_unapproved: ["loaded"]}),
  no_snapshot: fin({end_snapshot: null}),
};
const drop = (key, where = "snap") => {  // a field deleted, not given a refusing value (Codex #23 impl round 1 P2-1)
  const f = {t: "real_final", exit: 1, verdict: "not_done", reason: "deadline", record_complete: true,
    claim_released: true, closing: "confirmed", insert_record: {state: "closed", mission_id: 2}, last_result: null,
    inside_free_unapproved: ["loaded", "unloaded"], end_snapshot: snap(), stall_warnings: 3};
  if (where === "snap") delete f.end_snapshot[key]; else delete f.insert_record[key];
  return P.finalText(f);
};
out.dropped = {latched: drop("latched_in_mission"), queued: drop("emergency_queued"), withdrawn: drop("withdrawn"),
  snap_mid: drop("mission_id"), ir_mid: drop("mission_id", "ir")};
const both = {t: "real_final", exit: 1, verdict: "not_done", reason: "deadline", record_complete: true,
  claim_released: true, closing: "confirmed", insert_record: {state: "closed"}, last_result: null,
  inside_free_unapproved: ["loaded", "unloaded"], end_snapshot: snap(), stall_warnings: 3};
delete both.end_snapshot.mission_id;
out.dropped.both_mid = P.finalText(both);
const st = (warnings, counts, mid = 2) => ({t: "real_status", warnings, warning_counts: counts,
  mission: {status: "running", mission_id: mid}});
out.rows = P.runWarningRows(st([
  {kind: "progress_stalled", mission_id: 2, phase: "return_home", stalled_s: 60.1, remaining_m: 5.2, best_m: 5.2},
  {kind: "tracking_slow", mission_id: 2, phase: "return_home", elapsed_s: 30, limit_s: 30, remaining_m: 4.0, count: 1},
  {kind: "progress_stalled", mission_id: 2, phase: "return_home", stalled_s: 61.0, remaining_m: 4.8, best_m: 4.9},
  {kind: "duration_capped", computed_s: 4000, applied_s: 3600}], {progress_stalled: 4, tracking_slow: 1}));
out.otherMission = P.runWarningRows(st([
  {kind: "progress_stalled", mission_id: 1, phase: "return_home", stalled_s: 60.1, remaining_m: 5.2, best_m: 5.2}],
  {}, 3));
console.log(JSON.stringify(out));
"""


def run(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    return json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)


def test_a_clean_deadline_in_the_return_is_offered_the_teleop_finish(tmp_path):
    out = run(tmp_path)
    assert "원격조종으로 귀환을 마치고" in out["ok"] and "현장 복구" not in out["ok"]
    assert "3" in out["ok"]  # the stall evidence shown


def test_every_missing_condition_is_the_field_recovery_or_nothing(tmp_path):
    for name, text in run(tmp_path)["no"].items():
        assert "원격조종으로 귀환을 마치고" not in text, name


def test_a_missing_piece_of_evidence_is_not_a_pass(tmp_path):
    for name, text in run(tmp_path)["dropped"].items():
        assert "원격조종으로 귀환을 마치고" not in text, name


def test_an_earlier_missions_progress_warning_is_not_shown_as_this_ones(tmp_path):
    assert run(tmp_path)["otherMission"] == []


def test_the_progress_warnings_show_their_latest_row_and_the_missions_count(tmp_path):
    rows = run(tmp_path)["rows"]
    keys = [r["key"] for r in rows]
    assert keys == ["tracking_slow", "progress_stalled", "duration_capped"]  # one row per new kind, latest kept
    stalled = rows[1]["text"]
    assert "4.8" in stalled and "4회" in stalled
    assert "1회" in rows[0]["text"]
