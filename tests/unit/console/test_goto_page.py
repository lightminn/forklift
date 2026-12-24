"""console/web/js/goto.js + goto_dom.js (drive-to-spot plan D9, PR-D): the goto card, the pick from a press and a
drag, the reasons in words, the watch / release / reclaim decisions and the drawing -- run through Node's test runner
(console/web/test/goto.test.mjs); the page wiring is pinned here."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
WEB = ROOT / "console" / "web"


@pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/goto.js")
def test_the_goto_card_and_its_decisions_pass_under_node():
    out = subprocess.run([NODE, "--test", str(WEB / "test" / "goto.test.mjs")], capture_output=True, text=True,
                         timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_page_binds_the_card_draws_it_and_routes_the_map_presses_to_it_first():
    main = (WEB / "js" / "main.js").read_text(encoding="utf-8")
    assert 'import { bindGoto, drawGoto } from "./goto_dom.js";' in main
    assert "m.goto = bindGoto(" in main and "m.goto.render()" in main and "drawGoto(" in main
    assert "m.link.lastStateAt = m.stateAt" in main  # the link chip's state age
    html = (WEB / "index.html").read_text(encoding="utf-8")
    for el in ("goto", "goto-state", "goto-top", "goto-lines", "goto-buttons"):
        assert f'id="{el}"' in html


def test_the_link_chip_and_the_top_reason_come_from_the_goto_module():
    ui = (WEB / "js" / "ui.js").read_text(encoding="utf-8")
    assert 'import { linkChip } from "./goto.js";' in ui
    assert 'chip($("link-chip"), ...linkChip(' in ui
    assert "renderWhy(st, m.goto?.top?.() ?? null, " in ui


def test_a_drive_session_draws_the_truck_at_the_goto_pose_over_its_own_map():
    """The demo (PR-F) showed the truck hidden: the odometry grid, not drawn in a drive session, still judged the map
    frame of the goto pose. In a drive session neither the grid nor its frame take part."""
    main = (WEB / "js" / "main.js").read_text(encoding="utf-8")
    assert "gridFrame: driveSession ? null : grid?.head.frame ?? null" in main
    assert "grid: driveSession ? null : grid," in main
    assert 'frame: "map", x_m: gp[0], y_m: gp[1], yaw_rad: gp[2]' in main
