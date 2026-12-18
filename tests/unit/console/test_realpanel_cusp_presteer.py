"""console/web/js/realpanel.js (docs/plans/2026-12-19-cusp-presteer.md): a leg that stood to steer before it drove off is
shown in the console's own words; the time limit says the run goes on."""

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
const st = (warnings) => ({t: "real_status", warnings, mission: {status: "running", mission_id: 2, phase: "transport"}});
const out = %s.map((w) => P.runWarningRows(st([{kind: "cusp_presteer", mission_id: 2, phase: "return_home", leg: 1,
                                                 elapsed_s: 3.24, ...w}])).map((r) => r.text));
console.log(JSON.stringify(out));
"""


@pytest.mark.parametrize("status, words", [("install", "서서 조향"), ("steered", "3.2 s"), ("timeout", "계속 진행"),
                                           ("ended", "그만둡니다")])
def test_each_end_of_the_stand_is_one_line_in_words(tmp_path, status, words):
    script = tmp_path / "drive.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js", json.dumps([{"status": status}])))
    got = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)[0]
    assert len(got) == 1 and words in got[0] and "2번째 구간" in got[0]
    assert "cusp_presteer" not in got[0]
