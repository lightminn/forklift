"""console/web/js/realpanel.js, 17-a (docs/plans/2026-12-08-real-raised-surface-17a.md): a raised pick names the support
and its carry height on the pallet confirmation, asks whether the pallet left the support (not the floor) and shows the
raised-surface warning rows with what is not yet proven."""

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
const st = (extra = {}) => ({t: "real_status", session_epoch: 3, permit: {state: "OFF"}, mission: {status: "idle"},
  bypassed: [], ...extra});
const load = {lift_target_m: 0.2, test_pallet: "bundled", pallet_mass_kg: 1.2};
const out = {};
out.floor = P.palletConfirmTexts(st({register_serial: 2, preconditions: {load}}))[3];
out.raised = P.palletConfirmTexts(st({register_serial: 2,
  preconditions: {load: {...load, carry_m: 0.24, pick_surface_m: 0.13}}}))[3];
const lifted = (extra) => st({transport_mode: "full", operator_request: {kind: "lifted", serial: 4, ...extra}});
out.req = [P.requestText(lifted({pick_surface_m: 0.13})), P.requestText(lifted({})),
           P.requestText(lifted({pick_surface_m: 0}))];
out.warn = P.runWarningRows(st({warnings: [
  {kind: "raised_surface_real", pick_m: 0.13, carry_command_m: 0.24,
   unproven: ["d5_floor_based", "no_s9a_tip_test", "conveyor_sweep_assumed", "lift_rate_above_board"]},
  {kind: "insert_clearance_unmeasured"}]}));
console.log(JSON.stringify(out));
"""


def test_the_raised_pick_texts(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert "승강 목표 0.2 m" in out["floor"] and "받침" not in out["floor"]
    assert "받침 0.13 m" in out["raised"] and "운반 높이 0.24 m" in out["raised"]
    raised, floor, zero = out["req"]
    assert "받침(컨베이어)에서 떨어졌는지" in raised and "전체 운반" in raised
    assert "바닥에서" in floor and "받침" not in floor and zero == floor
    surface, clearance = out["warn"]
    assert surface["key"] == "raised_surface_real" and surface["cls"] == "note"
    for word in ("0.13", "0.24", "D5", "S9a", "받침 아래", "보드 한도"):
        assert word in surface["text"], word
    assert clearance["key"] == "insert_clearance_unmeasured" and "포켓 여유" in clearance["text"]
