"""console/web/js/realpanel.js, hardware-day item 7 plan 1.6: the [포크 빼기] button only while ``assist_withdraw`` is
available (its round sent once), and the withdraw_blocked row saying the button is there; without it the row is as
before."""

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
const st = (extra = {}) => ({t: "real_status", session_epoch: 3, permit: {state: "DRIVING"},
  mission: {status: "running", mission_id: "m7"}, bypassed: [], ...extra});
const on = {available: true, offer: 2, remaining_m: 0.3456};
const out = {};
out.views = [P.assistView(st({assist_withdraw: on}), null), P.assistView(st({assist_withdraw: on}), 2),
             P.assistView(st({assist_withdraw: on}), 1),
             P.assistView(st({assist_withdraw: {available: false, offer: null, remaining_m: 0.3}}), null),
             P.assistView(st(), null), P.assistView(null, null)];
out.rows = [P.runWarningRows(st({assist_withdraw: on, warnings: [{kind: "withdraw_blocked", stage: "after_settled"}]})),
            P.runWarningRows(st({warnings: [{kind: "withdraw_blocked", stage: "before_lower"}]}))]
  .map((rs) => rs.map((r) => r.text));
out.cleared = [P.runWarningRows(st({assist_withdraw: {available: false, offer: null, remaining_m: 0.3,
                                                      cleared_occupied: 7}})).map((r) => r.text),
               P.runWarningRows(st({assist_withdraw: {available: false, offer: null, remaining_m: 0.3,
                                                      cleared_occupied: 0}})).map((r) => r.text)];
console.log(JSON.stringify(out));
"""


def test_the_button_and_its_row(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    fresh, sent, older, closed, none_, null_ = out["views"]
    assert fresh == {"show": True, "enabled": True, "offer": 2, "mission_id": "m7",
                     "label": "포크 빼기 (남은 35 cm)"}
    assert sent["show"] and not sent["enabled"]  # this round sent once: no second press
    assert older["show"] and older["enabled"]  # a new round after an earlier one
    assert not closed["show"] and not none_["show"] and not null_["show"]
    (with_button,), (without,) = out["rows"]
    assert "[포크 빼기]" in with_button and "놓은 팔레트" in with_button
    assert without == "포크 빼기 경로가 막혔습니다 · 포크가 물린 채라 현장 복구 절차로 마칩니다"


def test_the_occupied_cells_the_assisted_withdraw_cleared_are_shown(tmp_path):
    """Lead 2026-12-08: a count of exempted cells that were OCCUPIED, so the operator can tell something besides the
    pallet was cleared; none shown at 0."""
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    shown, quiet = out["cleared"]
    assert len(shown) == 1 and "7" in shown[0] and "팔레트" in shown[0]
    assert quiet == []
