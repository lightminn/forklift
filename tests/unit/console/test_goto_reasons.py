"""Every reason a goal can end with, or the truck cannot go for, has words on the page (lead 2026-12-22: four of five bad
ends showed their code). The codes are read from the sources that make them."""

import ast
import re
from pathlib import Path

from forklift_core.live import stop_why
from forklift_core.mcu_link.messages import Mode

ROOT = Path(__file__).resolve().parents[3]


def _tree(rel):
    return ast.parse((ROOT / rel).read_text(encoding="utf-8"))


def _texts(node) -> list:
    """The string literals an expression can be (either side of a condition; an f-string by its head)."""
    if isinstance(node, ast.IfExp):
        return _texts(node.body) + _texts(node.orelse)
    if isinstance(node, ast.JoinedStr) and node.values and isinstance(node.values[0], ast.Constant):
        return [str(node.values[0].value).split(":")[0]]
    return [node.value] if isinstance(node, ast.Constant) and isinstance(node.value, str) else []


def _page_words() -> set:
    js = (ROOT / "console/web/js/goto.js").read_text(encoding="utf-8")
    block = js[js.index("export const REASON_TEXT = {"):]
    return set(re.findall(r"^  (\w+): \"", block[:block.index("\n};")], flags=re.M))


def client_codes() -> set:
    """goto_drive.py's ends, and its legs' own (TourDriver.step)."""
    codes = set()
    for node in ast.walk(_tree("tools/goto_drive.py")):
        if isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef) and node.name == "enter":
            codes |= {c for r in ast.walk(node) if isinstance(r, ast.Return) and r.value for c in _texts(r.value)}
        if isinstance(node, ast.Return) and isinstance(node.value, ast.Tuple) and len(node.value.elts) == 3 \
                and _texts(node.value.elts[0]) in (["failed"], ["stopped"]):
            codes |= set(_texts(node.value.elts[1]))
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Tuple) and isinstance(node.value, ast.Tuple) \
                and [getattr(t, "id", None) for t in node.targets[0].elts][:2] == ["end", "reason"]:
            codes |= set(_texts(node.value.elts[1]))
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == "leg_end":
            codes |= set(_texts(node.value))
    driver = next(n for n in ast.walk(_tree("tools/survey_tour.py")) if isinstance(n, ast.ClassDef) and n.name == "TourDriver")
    for node in ast.walk(driver):
        if isinstance(node, ast.Return) and isinstance(node.value, ast.Tuple) and len(node.value.elts) == 2:
            codes |= set(_texts(node.value.elts[1]))
    return codes - {"look", "at_goal", "arrived"}  # a leg's ordinary ends


def bridge_codes() -> set:
    """What the bridge stops the truck for: its core, its safety watch, the goto session."""
    codes, teleop = set(), _tree("src/forklift_core/live/real_teleop.py")
    for node in ast.walk(teleop):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", None) in ("_stop", "_pause") and len(node.args) >= 2:
            codes |= set(_texts(node.args[1]))
    assert {c for c in codes if c.endswith("_")} == {"port_", "video_brake_"}  # f"port_{kind}", f"video_brake_{why}"
    codes -= {"port_", "video_brake_"}
    codes |= {f"mcu_{m.name.lower()}" for m in Mode if m is not Mode.ARMED} | {"mcu_link", "mcu_arm_refused"}  # ``what``
    codes |= {"not_stopped"}  # the arbiter's own, in TELEOP too: no feedback and no stand in time
    port = (ROOT / "src/forklift_core/plant/port.py").read_text(encoding="utf-8")
    codes |= {f"port_{k}" for k in re.findall(r"PortResult\(\"(\w+)\"", port)} - {"port_queued"}
    brake = next(n for n in ast.walk(teleop) if isinstance(n, ast.FunctionDef) and n.name == "_video_brake_step")
    codes |= {f"video_brake_{c}" for n in ast.walk(brake) if isinstance(n, ast.Assign)
              and getattr(n.targets[0], "id", None) == "why" for c in _texts(n.value)}
    for rel in ("src/forklift_core/live/real_teleop.py", "src/forklift_core/safety/real_watch.py"):
        codes |= set(re.findall(r"\"(watch_\w+)\"", (ROOT / rel).read_text(encoding="utf-8")))
    codes |= set(re.findall(r"\"(goto_\w+_(?:lost|gone))\"", (ROOT / "src/forklift_core/live/goto_session.py").read_text(encoding="utf-8")))
    return codes


def test_every_end_the_client_reports_has_words():
    codes = client_codes()
    assert {"stalled", "tracker_failed", "not_standing", "state_stale", "lost", "teleop_refused", "disarmed"} <= codes
    assert codes - _page_words() == set()


def test_every_stop_of_the_bridge_has_words():
    codes = bridge_codes()
    assert {"speed_invalid", "loop_slow", "goto_watch_lost", "watch_current", "video_brake_timeout",
            "port_blocked", "port_refused"} <= codes
    assert {c for c in codes if stop_why.stop_text(c) == c} == set()


def test_who_pressed_stop_is_said():
    sources = set()
    for f in (ROOT / "console/web/js").glob("*.js"):
        sources |= set(re.findall(r"pressStop\(\"(\w+)\"\)", f.read_text(encoding="utf-8")))
    assert {"goto_cancel", "key", "gamepad", "console"} <= sources
    assert sources - set(stop_why.STOP_SOURCE) == set()
    assert stop_why.stop_text("stop:key") == "STOP 버튼(키보드)" and stop_why.stop_text("stop:new") == "STOP 버튼(new)"
