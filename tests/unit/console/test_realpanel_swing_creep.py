"""console/web/js/realpanel.js (docs/plans/2026-12-18-swing-creep.md, lead 2026-12-18): a leg whose halved creep stalled
and went back to its creep is shown as a warning the run goes on with -- nothing asked of the person."""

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
const w = {kind: "swing_creep_stalled", mission_id: 2, phase: "return_home", leg: 1, remaining_m: 2.34};
console.log(JSON.stringify(P.runWarningRows(st([w])).map((r) => r.text)));
"""


def test_a_halved_leg_given_its_creep_back_is_one_warning_line(tmp_path):
    script = tmp_path / "drive.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    got = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert len(got) == 1 and "원래 속도" in got[0] and "계속 진행" in got[0]
    assert "swing_creep_stalled" not in got[0]  # the console's own words, not the kind
    assert not any(word in got[0] for word in ("확인", "누르"))
