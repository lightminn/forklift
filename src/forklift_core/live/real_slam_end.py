"""The end of a run on a SLAM failure (refusal bundle 1, docs/plans/2026-12-07-slam-refusal-to-warning.md 2.6): the
run ends as before -- the next run starts a new bridge -- and its end carries the classified cause and one console
line. A link failure (the bridge gone, a frame not written whole, no reply or end state in time, the stale wait run
out) gets the teleop line only with the end's evidence that nothing on the forks is open; an integrity fault (a
protocol breach, a malformed or oversized frame, a bridge fault) asks for the record first."""
from __future__ import annotations

LINE_LINK = "SLAM 연결 끊김 -- 원격조종으로 시작점에 옮긴 뒤 자율을 다시 시작"
LINE_INTEGRITY = "SLAM 브리지 오류 -- 기록을 확인한 뒤 다시 시작"
LINE_OTHER = "SLAM 오류 -- 기록을 확인한 뒤 다시 시작"
LINE_RECOVERY = "포크 상태 확인 -- 기록의 복구 절차를 따른 뒤 다시 시작"
STALE_TIMEOUT = "slam_stale_timeout"

# the source's fatal texts (real_slam_source.py), integrity first: "a frame written over another" also starts "link:"
_INTEGRITY = ("written over another", "link: a frame of ", "malformed", "bytes behind", "protocol:",
              "slam_laser_unchecked", "bridge fault", "bridge failed scan", "seed while", "start_check_")
_LINK = ("link: send:", "link: recv:", "not written whole", "the bridge closed the connection", "no reply within",
         "no end state within", "not sent within", "no void for")


def _slam_fatal(exc) -> BaseException | None:
    """The SLAM source's own exception in ``exc``'s chain (a scan-side wrapper keeps it as its cause), or None."""
    seen = set()
    while exc is not None and id(exc) not in seen:
        seen.add(id(exc))
        if type(exc).__name__ == "SlamSourceFatal":
            return exc
        exc = exc.__cause__ or exc.__context__
    return None


def classify_text(text: str) -> str:
    """``link``, ``integrity`` or ``other`` for a SLAM source's fatal text."""
    s = str(text)
    if any(p in s for p in _INTEGRITY):
        return "integrity"
    if any(p in s for p in _LINK):
        return "link"
    return "other"


def classify(fatal_source: str | None, exc=None) -> dict | None:
    """The SLAM end of a run whose first fatal cause was ``fatal_source`` (with its exception when the loop kept it):
    {"cause", "class", "reason"} -- None when the cause is not SLAM's (a LiDAR or other source keeps its reason)."""
    if fatal_source is None:
        return None
    if str(fatal_source) == STALE_TIMEOUT:
        return {"cause": STALE_TIMEOUT, "class": "link", "reason": STALE_TIMEOUT}
    src = _slam_fatal(exc)
    if src is not None:
        text = str(src)
    elif str(fatal_source).startswith("slam:"):
        # the guard's text "slam:<call>:<type>:<message>": the message after the exception's type
        parts = str(fatal_source).split(":", 3)
        if len(parts) == 4 and parts[2] == "SlamSourceFatal":
            text = parts[3]
        else:
            return {"cause": str(fatal_source), "class": "other", "reason": f"slam_error:{fatal_source}"}
    else:
        return None
    cls = classify_text(text)
    reason = {"link": "slam_link_lost", "integrity": "slam_integrity", "other": "slam_error"}[cls]
    return {"cause": text, "class": cls, "reason": f"{reason}:{text}"}


def handoff_ok(evidence: dict) -> bool:
    """The teleop line's evidence (plan 2.6), every item explicit: the device released, the MCU's DISARM confirmed,
    no field recovery, this claim's insert record absent or closed, no restored open record, forks out and unloaded."""
    e = evidence or {}
    ir = e.get("insert_record")
    return (e.get("claim_released") is True and e.get("disarm_confirmed") is True
            and e.get("field_recovery_open") is False and (ir is None or ir.get("state") == "closed")
            and e.get("restored_open") is False and e.get("fork_in_pocket") is False and e.get("loaded") is False)


def end_line(slam_end: dict | None, evidence: dict) -> str | None:
    """The console line for a run that ended on SLAM: the link line only with ``handoff_ok``, else the recovery
    line; an integrity fault or an unclassified SLAM error asks for the record."""
    if slam_end is None:
        return None
    if slam_end["class"] == "integrity":
        return LINE_INTEGRITY
    if slam_end["class"] == "other":
        return LINE_OTHER
    return LINE_LINK if handoff_ok(evidence) else LINE_RECOVERY
