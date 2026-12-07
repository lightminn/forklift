"""Refusal bundle 1, plan 2.6: a SLAM failure ends the run with a classified cause and one console line."""
from __future__ import annotations

import ast
from pathlib import Path

import pytest

from forklift_core.live import real_slam_end as se
from forklift_core.live.real_slam_source import SlamSourceFatal

REPO = Path(__file__).resolve().parents[3]

LINK = ["link: send: [Errno 32] Broken pipe", "link: recv: [Errno 104] reset",
        "link: a scan frame not written whole within 0.5 s", "the bridge closed the connection",
        "scan 12: no reply within 1.0 s", "seed s3: no end state within 20.0 s", "cancel of s3 not sent within 1.0 s",
        "no void for s3 within 2.0 s of its cancel", "a scan frame not written whole within 0.5 s"]
INTEGRITY = ["link: a frame written over another", "link: a frame of 9999999 bytes", "link: a malformed frame: x",
             "link: 70000 bytes behind", "protocol: unexpected frame Foo from the bridge",
             "protocol: a malformed reply 'x'", "bridge failed scan 4: no_odom", "bridge fault: crash",
             "slam_laser_unchecked: ready of s1 carries None, not this run's", "seed while the HIL check is lost",
             "seed while a start or seed has no end state", "start_check_generation_changed",
             "start_check_hil_check_lost"]


@pytest.mark.parametrize("text", LINK)
def test_link_causes(text):
    assert se.classify_text(text) == "link"


@pytest.mark.parametrize("text", INTEGRITY)
def test_integrity_causes(text):
    assert se.classify_text(text) == "integrity"


def _fatal_texts():
    """Every literal (or f-string's literal head) the source raises SlamSourceFatal or calls _fatal with."""
    tree = ast.parse((REPO / "src/forklift_core/live/real_slam_source.py").read_text())
    out = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        name = getattr(node.func, "id", None) or getattr(node.func, "attr", None)
        if name not in ("SlamSourceFatal", "_fatal") or not node.args:
            continue
        arg = node.args[0]
        if isinstance(arg, ast.Constant):
            out.append(str(arg.value))
        elif isinstance(arg, ast.JoinedStr):
            # the f-string with each placeholder as "X": enough of its fixed text to classify
            out.append("".join(v.value if isinstance(v, ast.Constant) else "X" for v in arg.values))
    return out


def test_every_fatal_text_the_source_raises_has_a_class():
    texts = _fatal_texts()
    assert len(texts) >= 25
    unclassified = [t for t in texts if se.classify_text(t) == "other" and t != "why"]
    assert unclassified == []


def test_classify_reads_the_exception_through_a_scan_side_wrapper():
    try:
        try:
            raise SlamSourceFatal("the bridge closed the connection")
        except SlamSourceFatal as inner:
            raise RuntimeError("generation callback failed") from inner
    except RuntimeError as outer:
        got = se.classify("scan:RuntimeError:generation callback failed", outer)
    assert got == {"cause": "the bridge closed the connection", "class": "link",
                   "reason": "slam_link_lost:the bridge closed the connection"}


def test_classify_from_the_guards_text_and_the_stale_timeout():
    got = se.classify("slam:replies:SlamSourceFatal:protocol: a malformed reply 'x'")
    assert got["class"] == "integrity" and got["reason"].startswith("slam_integrity:")
    assert se.classify("slam_stale_timeout") == {"cause": "slam_stale_timeout", "class": "link",
                                                 "reason": "slam_stale_timeout"}
    other = se.classify("slam:seed:ValueError:bad")
    assert other["class"] == "other" and se.end_line(other, {}) == se.LINE_OTHER


def test_a_lidar_or_other_source_keeps_its_own_reason():
    assert se.classify("scan:OSError:socket closed") is None
    assert se.classify("anchor:KeyError:x") is None
    assert se.classify(None) is None


GOOD = {"claim_released": True, "disarm_confirmed": True, "field_recovery_open": False, "insert_record": None,
        "restored_open": False, "fork_in_pocket": False, "loaded": False}


def test_the_teleop_line_only_with_every_item_of_evidence():
    link = se.classify("slam_stale_timeout")
    assert se.end_line(link, GOOD) == se.LINE_LINK
    assert se.end_line(link, {**GOOD, "insert_record": {"state": "closed"}}) == se.LINE_LINK
    for key, bad in (("claim_released", False), ("claim_released", None), ("disarm_confirmed", None),
                     ("field_recovery_open", True), ("insert_record", {"state": "open"}), ("restored_open", True),
                     ("fork_in_pocket", True), ("fork_in_pocket", None), ("loaded", True), ("loaded", None)):
        assert se.end_line(link, {**GOOD, key: bad}) == se.LINE_RECOVERY, key


def test_an_integrity_fault_asks_for_the_record_whatever_the_evidence():
    got = se.classify("slam:replies:SlamSourceFatal:bridge fault: crash")
    assert se.end_line(got, GOOD) == se.LINE_INTEGRITY
    assert se.end_line(None, GOOD) is None


def test_bundle1_the_final_verdict_carries_the_slam_end_with_the_runs_release():
    from forklift_core.live import real_run as rr

    ev = {k: v for k, v in GOOD.items() if k != "claim_released"}
    end = {"reason": "source_fatal:slam_stale_timeout", "claim_released": True,
           "slam_end": {**se.classify("slam_stale_timeout"), "evidence": ev}}
    got = rr.final_verdict(1, True, end)["slam_end"]
    assert got["line"] == se.LINE_LINK and got["evidence"]["claim_released"] is True
    assert rr.final_verdict(1, True, {**end, "claim_released": False})["slam_end"]["line"] == se.LINE_RECOVERY
    assert rr.final_verdict(0, True, {"reason": "mission_done"})["slam_end"] is None


def test_bundle1_the_loop_keeps_the_first_fatal_cause_with_its_exception():
    from types import SimpleNamespace

    from forklift_core.live.real_loop import RealLoop

    loop = SimpleNamespace(fatal_source=None, _fatal_exc=None)
    first = SlamSourceFatal("the bridge closed the connection")
    RealLoop.mark_fatal(loop, "slam:replies:SlamSourceFatal:the bridge closed the connection", first)
    RealLoop.mark_fatal(loop, "scan:OSError:later", OSError("later"))
    assert loop.fatal_source.startswith("slam:replies") and loop._fatal_exc is first
