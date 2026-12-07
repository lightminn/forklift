"""console/web/js/camerafresh.js (teleop console (b)): a camera picture timed by its age at send and cleared once
stale, an item without age_s untouched -- run through Node's test runner (console/web/test/camerafresh.test.mjs)."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")


@pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/camerafresh.js")
def test_the_camera_picture_age_and_expiry_pass_under_node():
    out = subprocess.run([NODE, "--test", str(ROOT / "console" / "web" / "test" / "camerafresh.test.mjs")],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_page_times_and_clears_the_picture_with_it():
    src = (ROOT / "console" / "web" / "js" / "main.js").read_text(encoding="utf-8")
    assert "lastAt: cameraTakenAt(performance.now(), head.age_s)" in src
    body = src[src.index("function frame(now) {"):]
    body = body[:body.index("\n}\n")]
    assert "cameraExpired(m.camera, performance.now())" in body
