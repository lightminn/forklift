"""console/web/js/depthview.js (teleop console (d)): the depth window's legend, frame order and status row -- run
through Node's test runner (console/web/test/depthview.test.mjs) -- and the page wiring it relies on: its own window
beside the colour camera and its own media connection, opened only while the window is open."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
MAIN = (ROOT / "console" / "web" / "js" / "main.js").read_text(encoding="utf-8")


@pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/depthview.js")
def test_the_depth_view_helpers_pass_under_node():
    out = subprocess.run([NODE, "--test", str(ROOT / "console" / "web" / "test" / "depthview.test.mjs")],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_colour_connection_never_subscribes_the_depth():
    """Codex plan review P2: a slow depth frame must not share (and close) the colour picture's socket."""
    sub = MAIN[MAIN.index("function subscribeMedia() {"):]
    sub = sub[:sub.index("\n}\n")]
    assert "camera_depth" not in sub
    dep = MAIN[MAIN.index("function subscribeDepth() {"):]
    dep = dep[:dep.index("\n}\n")]
    assert "camera_depth" in dep and "camera_rgb" not in dep and "scan" not in dep


def test_the_depth_window_is_its_own_and_never_draws_on_the_colour_camera():
    """Codex plan review P1: the colour camera (#cam, which the video mode reads) is never hidden or drawn over."""
    html = (ROOT / "console" / "web" / "index.html").read_text(encoding="utf-8")
    assert 'id="p-depth"' in html and '<canvas id="depth">' in html
    body = MAIN[MAIN.index("function drawDepth() {"):]
    body = body[:body.index("\n}\n")]
    assert '$("depth")' in body and '$("cam")' not in body
    window = MAIN[MAIN.index("// ------------------------------------------------------------------ depth window"):]
    window = window[:window.index('$("depth-toggle").onclick')]
    assert '"cam"' not in window and "p-cam" not in window


def test_the_frame_loop_clears_a_stale_depth_picture():
    body = MAIN[MAIN.index("function frame(now) {"):]
    body = body[:body.index("\n}\n")]
    assert "cameraExpired(m.depth, performance.now())" in body
    assert "clearDepth(true)" in body  # Codex depth r1 P3: expiry keeps the order a late decode is judged by
