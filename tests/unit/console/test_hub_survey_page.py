"""console/web/js/hub.js + survey.js (drive-to-spot plan D7, PR-E): the hub's survey -> map -> drive flow on the page
-- the entries, the build's card, the variant on the mode bar and the survey card's [지도 만들기] through the hub --
run through Node's test runner (console/web/test/hubsurvey.test.mjs); the page wiring is pinned here."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
WEB = ROOT / "console" / "web"


@pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/hub.js")
def test_the_survey_flow_and_the_build_button_pass_under_node():
    out = subprocess.run([NODE, "--test", str(WEB / "test" / "hubsurvey.test.mjs")], capture_output=True, text=True,
                         timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_page_has_the_entries_and_the_build_card_and_routes_the_build_to_the_hub():
    html = (WEB / "index.html").read_text(encoding="utf-8")
    for el in ("hub-survey", "hub-survey-name", "hub-survey-explore", "hub-survey-go", "hub-drive-go", "hub-survey-site", "hub-build",
               "hub-build-line", "hub-build-warn", "hub-build-drive", "hub-build-again"):
        assert f'id="{el}"' in html
    dom = (WEB / "js" / "hub_dom.js").read_text(encoding="utf-8")
    assert ('send("mode", "teleop", { teleop: surveyVariant($("hub-survey-name").value, '
            '$("hub-survey-explore").checked) })') in dom
    assert 'send("mode", "teleop", { teleop: { kind: "drive" } })' in dom
    assert 'send("survey_build", null, { folder: again.folder })' in dom
    assert 'send("drive_map", null, { build: go.build })' in dom and "return { get status() { return st; }, send };" in dom
    main = (WEB / "js" / "main.js").read_text(encoding="utf-8")
    assert ".then((hub) => { m.hub = hub; })" in main and "m.hub?.send(r.kind, null, r.fields)" in main
    ui = (WEB / "js" / "ui.js").read_text(encoding="utf-8")
    assert "hubBuild: Boolean(hubSurvey && !hubSurvey.problem)" in ui and 'data-folder="${esc(card.folder)}"' in ui
