"""console/web/js/survey.js (the survey card; docs/plans/2026-12-03-real-survey-map.md 2.1): its view and requests
under Node's test runner (console/web/test/survey.test.mjs), and the page wiring -- the office-survey desk rehearsal
(2026-12-07) found the bridge's survey requests had no buttons on the page."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
WEB = ROOT / "console" / "web"


@pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/survey.js")
def test_the_survey_card_helpers_pass_under_node():
    out = subprocess.run([NODE, "--test", str(WEB / "test" / "survey.test.mjs")], capture_output=True, text=True,
                         timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_page_has_the_card_and_sends_its_presses():
    html = (WEB / "index.html").read_text(encoding="utf-8")
    for ident in ("survey", "survey-state", "survey-buttons", "survey-counts", "survey-result",
                  "survey-explorer"):
        assert f'id="{ident}"' in html
    main = (WEB / "js" / "main.js").read_text(encoding="utf-8")
    wire = main[main.index('$("survey-buttons").addEventListener'):]
    wire = wire[:wire.index("\n});\n")]
    assert "surveyRequest(e.target?.dataset)" in wire and "req(r.kind, r.fields)" in wire
    ui = (WEB / "js" / "ui.js").read_text(encoding="utf-8")
    body = ui[ui.index("export function render(m) {"):]
    assert 'explorer.textContent = card.explorer?.text ?? "";' in ui
    assert "renderSurvey(m, st);" in body[:body.index("\n}\n")]


def test_the_recorder_view_names_the_marks_the_buttons_offer(tmp_path):
    from forklift_core.live.survey_record import SurveyRecorder

    site = tmp_path / "site_record.yaml"
    site.write_bytes((ROOT / "config" / "real" / "site" / "example_site_record.yaml").read_bytes())
    rec = SurveyRecorder.open(tmp_path, "hall-a", site_record=site, header={"tool": "test"}, state_row=lambda s: {})
    try:
        view = rec.view()
        assert view["mark_ids"] == ["M1", "M2", "M3"] and view["state"] == "ready"
    finally:
        rec.close(0)


def test_every_end_the_explorer_can_have_has_its_words_on_the_card():
    """The ends are read from the source: the scenario's own (``end = "..."``, its helpers' returns, a leg's that ends
    the survey) and the explorer's (``self.end = "..."``). A new one fails here until the card says it."""
    import re

    probe = (ROOT / "tools" / "live_console_probe.py").read_text(encoding="utf-8")
    body = probe[probe.index("async def explore_scenario("):]
    body = body[:body.index("\n# --- R1")]
    ends = set(re.findall(r'(?:\bend|\bwhy|halt\[0\]) = "([a-z_]+)"', body))
    ends |= set(re.findall(r'return None, None, "([a-z_]+)"', body))
    ends |= {w for line in body.splitlines() if "return None, None, " in line or 'return "closed" if' in line
             for w in re.findall(r'"([a-z_]+)"', line)}
    ends |= set(re.findall(r'return "(survey_[a-z_]+)"', body))
    legs = re.search(r'leg_end in \(([^)]*)\)\):\n\s+end = f"drive:', body)
    ends |= set(re.findall(r'"([a-z_]+)"', legs[1]))
    explore = (ROOT / "src" / "forklift_core" / "survey" / "explore.py").read_text(encoding="utf-8")
    ends |= set(re.findall(r'self\.end = "([a-z_]+)"', explore)) | set(re.findall(r'(?:result: str = |"all_seen", )"([a-z_]+)"', explore))
    assert {"no_scans", "match_lost", "left_teleop", "handoff_timeout", "no_start_pose", "aborted", "partial", "complete",
            "state_stale"} <= ends
    card = (WEB / "js" / "survey.js").read_text(encoding="utf-8")
    # the bridge's own state always carries these: an explorer it started cannot end on them
    ends -= {"no_survey", "survey_without_explore"}
    assert not [e for e in sorted(ends) if f"{e}:" not in card and f'"{e}"' not in card]
