"""console/web: the DEGRADE parts table's off buttons (teleop degraded parts plan 2.7). ui.js renderParts rewrites
the table on every STATE, so a click (mouse down and up on the same element) never lands; the 2026-12-08 floor run
sent no parts_set at all. The page acts on the press instead."""

from __future__ import annotations

from pathlib import Path

WEB = Path(__file__).resolve().parents[3] / "console" / "web"


def test_the_off_buttons_act_on_the_press_not_on_a_click():
    main = (WEB / "js" / "main.js").read_text(encoding="utf-8")
    start = main.index('$("parts-table").addEventListener(')
    wire = main[start:main.index("\n});\n", start)]
    assert wire.startswith('$("parts-table").addEventListener("pointerdown"')
    assert "e.button !== 0" in wire and 'req("parts_set", fields)' in wire


def test_the_table_is_still_rebuilt_on_every_render():
    """What makes a click unreliable: if this ever stops being true, a click would do again."""
    ui = (WEB / "js" / "ui.js").read_text(encoding="utf-8")
    body = ui[ui.index("function renderParts(m, st) {"):]
    assert '$("parts-table").innerHTML = ' in body[:body.index("\n}\n")]
