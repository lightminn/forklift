"""The console's page of 2026-12-24 (console/web/page.html): its rules under Node's test runner
(console/web/test/page.test.mjs), the addresses the two pages are served at, and what the page may not lose."""

import asyncio
import re
import shutil
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from console import wire
from tools import console_hub as ch

ROOT = Path(__file__).resolve().parents[3]
WEB = ROOT / "console" / "web"
NODE = shutil.which("node")


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_the_pages_rules():
    out = subprocess.run([NODE, "--test", str(WEB / "test" / "page.test.mjs")], capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr


def _get(path):
    seen = {}
    conn = SimpleNamespace(respond=lambda status, text: SimpleNamespace(status_code=int(status), headers={}, body=text.encode()))
    resp = wire.static_response(conn, SimpleNamespace(path=path, headers={}), WEB)
    seen.update(status=int(resp.status_code), body=resp.body)
    return seen


def test_both_pages_have_an_address():
    new, old = (WEB / "page.html").read_bytes(), (WEB / "index.html").read_bytes()
    assert _get("/new")["body"] == new and _get("/new?test")["body"] == new
    assert _get("/old")["body"] == _get("/")["body"] == _get("/index.html")["body"] == old  # a back end by itself
    assert _get("/page.css")["status"] == 200 and _get("/js/page.js")["status"] == 200
    assert _get("/page.html")["status"] == 404 and _get("/js/../page.html")["status"] == 404


def test_the_hub_opens_on_the_new_page():
    hub = ch.Hub({}, device="/nonexistent", child_port=1, web_root=WEB, origins=frozenset())
    conn = SimpleNamespace(respond=lambda status, text: SimpleNamespace(status_code=int(status), headers={}, body=text.encode()))
    body = lambda path: asyncio.run(hub.process_request(conn, SimpleNamespace(path=path, headers={}))).body  # noqa: E731
    assert body("/") == (WEB / "page.html").read_bytes()
    assert body("/old") == (WEB / "index.html").read_bytes()


def test_stop_is_on_the_page_whatever_it_shows():
    html = (WEB / "page.html").read_text(encoding="utf-8")
    assert html.index('id="stop"') > html.index('id="card"')  # outside the card that is drawn again
    assert not re.search(r'id="stop"[^>]*(hidden|disabled)', html)
    page = (WEB / "js" / "page.js").read_text(encoding="utf-8")
    assert not re.search(r"stop[\"')]*\)?\.(disabled|hidden)", page)
    for name in ("page.js", "cards.js", "hands.js", "moves.js", "surveys.js", "task.js"):
        assert not re.search(r"\b(confirm|alert|prompt)\(", (WEB / "js" / name).read_text(encoding="utf-8"))


def test_no_file_is_named_like_an_advertisement():
    """The user's Chrome held back js/pageview.js (an ad blocker's list of names), and with it the whole page (2026-12-24)."""
    seen, todo = set(), ["page.js"]
    while todo:
        name = todo.pop()
        if name not in seen:
            seen.add(name)
            todo += re.findall(r'from "\./([\w.-]+)"', (WEB / "js" / name).read_text(encoding="utf-8"))
    bad = re.compile(r"page.?view|analytic|track|beacon|\bstats?\b|\bads?\b|advert|banner|telemetry|pixel|metric", re.IGNORECASE)
    assert len(seen) > 10 and [n for n in seen if bad.search(n)] == []


def test_a_page_whose_code_does_not_come_says_so():
    html = (WEB / "page.html").read_text(encoding="utf-8")
    assert "화면을 불러오지 못했습니다" in html and "다시 불러오기" in html
    assert html.index("pageStarted") < html.index('type="module"')  # it watches from before the code is asked for
    assert "window.pageStarted = true" in (WEB / "js" / "page.js").read_text(encoding="utf-8")


def test_both_themes_name_every_colour_and_no_colour_is_written_elsewhere():
    css = (WEB / "page.css").read_text(encoding="utf-8")
    dark, light = (re.search(re.escape(at) + r" \{(.*?)\n\}", css, re.DOTALL) for at in (":root", ':root[data-theme="light"]'))
    names = lambda m: set(re.findall(r"(--[\w-]+):", m[1]))  # noqa: E731
    assert names(dark) - names(light) == {"--go", "--stop-deep", "--face"}  # the same in both: yellow is the truck's, always
    rest = css.replace(dark[0], "").replace(light[0], "")
    assert set(re.findall(r"#[0-9a-fA-F]{3,8}\b", rest)) <= {"#fff"}  # on the red
    html = (WEB / "page.html").read_text(encoding="utf-8")
    assert html.index('localStorage.getItem("page.theme")') < html.index('rel="stylesheet"')
