"""console/web/js/realpanel.js (docs/plans/2026-12-18-approach-stop-replan.md, lead 2026-12-18): a stop replan's way
that starts in reverse is shown in one line -- no wait or confirmation; only the running mission's latest."""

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
const st = (warnings, mid = 2, phase = "approach") => ({t: "real_status", warnings,
  mission: {status: "running", mission_id: mid, phase}});
const w = (mid, m) => ({kind: "stop_replan_reverse", mission_id: mid, phase: "approach", reverse_m: m});
console.log(JSON.stringify({
  one: P.runWarningRows(st([w(2, 0.34)])).map((r) => r.text),
  latest: P.runWarningRows(st([w(2, 0.34), w(2, 0.81)])).map((r) => r.text),
  other: P.runWarningRows(st([w(1, 0.34)])).map((r) => r.text),
  later: P.runWarningRows(st([w(2, 0.34)], 2, "insert")).map((r) => r.text),
}));
"""


def rows(tmp_path):
    script = tmp_path / "drive.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    return json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)


def test_a_replanned_way_starting_in_reverse_is_one_line_of_this_mission(tmp_path):
    got = rows(tmp_path)
    assert len(got["one"]) == 1 and "후진으로 다시 출발합니다" in got["one"][0] and "0.34 m" in got["one"][0]
    assert len(got["latest"]) == 1 and "0.81 m" in got["latest"][0]  # the latest only
    assert got["other"] == []  # an earlier mission's is not this one's
    assert got["later"] == []  # gone once the stage it started in is over (Codex impl r2 P3-3)
    assert not any(word in got["one"][0] for word in ("확인", "누르"))  # nothing asked of the person
