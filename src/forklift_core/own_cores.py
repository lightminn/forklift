"""The operating run has two of the truck computer's six cores to itself; what it starts gets the other four.

2026-12-23, on the truck: the camera's three reading processes, nice 10 and free to run anywhere, held the bridge's 20 ms
cycle over 40 ms two or three times in a second, and it stopped the truck (``loop_slow``). With the bridge on cores 1 and 2
and the readers off them, the rest of the round went by without one (39.8 ms at most). Nothing is changed on a computer
that does not have just those six cores to give: a laptop, a node, a share of one."""
from __future__ import annotations

import os
import re
from contextlib import contextmanager

ALL, RUN = frozenset(range(6)), frozenset((1, 2))


def _whole() -> frozenset:
    return frozenset(range(os.cpu_count() or 0))


def take() -> list | None:
    """Every thread of this process, and those it makes from here on, onto the run's cores. They, or None: left alone."""
    if _whole() != ALL or os.sched_getaffinity(0) != ALL:
        return None
    for tid in os.listdir("/proc/self/task"):
        try:
            os.sched_setaffinity(int(tid), RUN)
        except OSError:  # a thread that ended meanwhile
            continue
    return sorted(RUN)


def _taken() -> bool:
    return _whole() == ALL and os.sched_getaffinity(0) == RUN


@contextmanager
def elsewhere():
    """What this thread starts in here is on the other cores (a child has its starter's); nothing without ``take``."""
    if not _taken():
        yield
        return
    os.sched_setaffinity(0, ALL - RUN)
    try:
        yield
    finally:
        os.sched_setaffinity(0, RUN)


def others_text() -> str | None:
    """The other cores as docker takes them, None without ``take``."""
    return ",".join(str(c) for c in sorted(ALL - RUN)) if _taken() else None


def slam_text(asked: str) -> str | None:
    """The SLAM bridge's cores as docker takes them (``--slam-cores``): ``others``, ``any`` (None), or a list."""
    if asked in ("others", "any"):
        return others_text() if asked == "others" else None
    if not re.fullmatch(r"\d+(,\d+)*", asked):
        raise ValueError(f"slam cores: others, any or a list such as 3,4: {asked!r}")
    return asked


__all__ = ["take", "elsewhere", "others_text", "slam_text"]
