"""console/web/js/hub.js (console hub PR-2): the mode bar, the top row and the requests, under Node's test runner
(console/web/test/hub.test.mjs); the page wires it in only through the hub's status."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")


@pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js/hub.js")
def test_the_hub_bar_passes_under_node():
    out = subprocess.run([NODE, "--test", str(ROOT / "console" / "web" / "test" / "hub.test.mjs")],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr


def test_the_page_draws_the_bar_only_from_the_hubs_status():
    dom = (ROOT / "console" / "web" / "js" / "hub_dom.js").read_text(encoding="utf-8")
    assert 'fetch("/hub/status"' in dom and 'first.t !== "hub_status"' in dom and "/hub/api" in dom
    main = (ROOT / "console" / "web" / "js" / "main.js").read_text(encoding="utf-8")
    assert "startHub({ clientId, leaseId: () => m.session.generations.lease_id, log, onEntered: openEnteredView })" in main
    assert "hubGate(m.session.benchState?.handover ?? null)" in main
    # a bench switch this page asked opens the bench screen (its free-lease take runs): one press (Codex PR-2 r1 P2-4)
    assert 'document.getElementById("bn-rail")' in main and "rail.click()" in main
    # ... only while no later switch began, and a console reported late keeps the intent (Codex PR-2 r2 P2-1, P2-2)
    assert "if (!current()) return;" in main
    assert "onEntered(mode, () => live && st.epoch === epoch)" in dom
    assert 'msg.why === "start" && mode && st.child && st.child.mode === mode' in dom
    # ... for that run only, across a reopened socket (Codex PR-2 r3 P2-1, P2-2)
    assert "st.child?.pid !== lateStart.pid" in dom and "lateStart = { mode, epoch: st.epoch, pid: st.child.pid }" in dom
    close = dom[dom.index("ws.onclose"):]
    assert "lateStart = null" not in close[:close.index("};")]
    # requests are held from a closed socket until the new one's first status (Codex PR-2 r1 P2-3)
    assert "if (!live || !ws" in dom and "live = false;" in dom
    html = (ROOT / "console" / "web" / "index.html").read_text(encoding="utf-8")
    # the hub's top row sits with the stop reason, above the bar
    assert html.index('id="hub-why"') < html.index('id="why-banner"') < html.index('id="hub-bar"')


def test_the_firmware_control_reads_the_list_on_each_open_and_sends_the_shown_hash():
    dom = (ROOT / "console" / "web" / "js" / "hub_dom.js").read_text(encoding="utf-8")
    assert 'fetch("/hub/firmware", { cache: "no-store" })' in dom
    assert "send(c.kind, null, { label: img.label, sha256: img.sha256, jobId: c.jobId })" in dom
    # a retry goes through the list (the image may have to change), a cancel straight to the hub
    assert 'v.action.kind === "flash_retry" ? openFirmware()' in dom
    # the list is bound to the job and the request kind it was opened for (Codex 3a-2 r1 P2, r2 P2)
    assert "if (firmware && firmwareKey() !== firmwareFor) firmware = null;" in dom
    html = (ROOT / "console" / "web" / "index.html").read_text(encoding="utf-8")
    for el in ('id="hub-action2"', 'id="hub-fw-open"', 'id="hub-fw-image"', 'id="hub-fw-go"'):
        assert el in html
