"""console/web/js/gridimage.js (teleop console (a)): the grid drawn from one image built per grid, rows flipped, and a
map draw whose throw stays inside the frame -- run through Node's test runner (console/web/test/gridimage.test.mjs)."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")

pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/gridimage.js")


def test_the_grid_image_and_safe_call_pass_under_node():
    out = subprocess.run([NODE, "--test", str(ROOT / "console" / "web" / "test" / "gridimage.test.mjs")],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_frame_loop_schedules_itself_before_anything_can_throw_and_guards_the_map():
    src = (ROOT / "console" / "web" / "js" / "main.js").read_text(encoding="utf-8")
    body = src[src.index("function frame(now) {"):]
    body = body[:body.index("\n}\n")]
    first = [ln.strip() for ln in body.splitlines()[1:] if ln.strip() and not ln.strip().startswith("//")][0]
    assert first == "requestAnimationFrame(frame);"
    assert body.count("requestAnimationFrame(frame)") == 1
    assert "safeCall(() => drawMap(" in body


def test_the_survey_map_page_helpers_pass_under_node():
    """Teleop console (c): view_gen matching, the one fetch per map id, the site map drawn only in the map view and its
    health row (console/web/test/sitemap.test.mjs)."""
    out = subprocess.run([NODE, "--test", str(ROOT / "console" / "web" / "test" / "sitemap.test.mjs")],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr
