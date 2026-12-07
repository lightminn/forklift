"""Teleop console (e) designs 5 and 6 (docs/plans/2026-12-07-teleop-video-mode.md): no re-arm confirmation on any
console, video only while offered and watched, and video lost zeroes the commands until a new ARM -- run through
Node's test runner (console/web/test/gate_confirm.test.mjs, with final_review.test.mjs whose old confirmation tests
it replaces)."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")

pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/gate.js")


@pytest.mark.parametrize("name", ["gate_confirm.test.mjs", "final_review.test.mjs"])
def test_the_gate_tests_pass_under_node(name):
    out = subprocess.run([NODE, "--test", str(ROOT / "console" / "web" / "test" / name)],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_video_button_is_disabled_unless_video_is_ready():
    src = (ROOT / "console" / "web" / "js" / "ui.js").read_text(encoding="utf-8")
    assert '$("m-video").disabled = gate.mode !== "video" && !m.teleop.videoReady;' in src


def test_keys_held_through_a_video_loss_never_drive_after_the_next_arm():
    """Codex impl r2 P2-1, r3 P2-2: the loss latches every input held then, each on its own (inputs.test.mjs)."""
    src = (ROOT / "console" / "web" / "js" / "main.js").read_text(encoding="utf-8")
    assert 'inputs.latch("video_lost");' in src.split("function videoLostNow")[1].split("\n}")[0]


def test_the_vehicles_display_off_ends_the_picture_for_the_session():
    """Codex impl r2 P2-4: a picture arriving after the vehicle turned the display off is not drawn."""
    src = (ROOT / "console" / "web" / "js" / "main.js").read_text(encoding="utf-8")
    assert 'cameraWithdrawn("카메라 표시 꺼짐", true)' in src
    assert "if (m.cameraOff) return;" in src
    # Codex impl r3 P2-3: only for that session -- a new session's picture is drawn again
    assert "m.cameraOff = false;" in src.split("msg.session_epoch !== m.mediaEpoch")[1].split("\n    }")[0]
