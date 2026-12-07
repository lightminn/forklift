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
    for ident in ("survey", "survey-state", "survey-buttons", "survey-counts", "survey-result"):
        assert f'id="{ident}"' in html
    main = (WEB / "js" / "main.js").read_text(encoding="utf-8")
    wire = main[main.index('$("survey-buttons").addEventListener'):]
    wire = wire[:wire.index("\n});\n")]
    assert "surveyRequest(e.target?.dataset)" in wire and "req(r.kind, r.fields)" in wire
    ui = (WEB / "js" / "ui.js").read_text(encoding="utf-8")
    body = ui[ui.index("export function render(m) {"):]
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
