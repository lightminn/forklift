"""Hardware day: the teleop bridge has two of the truck computer's six cores to itself while the pallet tools work.

2026-12-23: the camera's three reading processes, nice 10 and free to run anywhere, held the bridge's 20 ms cycle at 40 to 45 ms
three times in a second, and the bridge stopped the truck (loop_slow). With the bridge on cores 1 and 2 and everything else on the
other four, every later look and the rest of the round went by without one cycle over 40 ms. Nothing is changed on a computer
that does not have just those six cores to give (a laptop, a node's share of one), and nothing outlasts the processes."""
import os
from pathlib import Path

ALL, BRIDGE = frozenset(range(6)), frozenset((1, 2))
NAME = b"teleop_bridge.py"
AGAIN_S = 5.0  # a console started again since, or a child of it, is found this late at most


def keep_off():
    """This process, and what it starts from here on, off the bridge's cores. True: done."""
    if os.sched_getaffinity(0) != ALL:
        return False
    os.sched_setaffinity(0, ALL - BRIDGE)
    return True


def _tasks(root, pid):
    try:
        return [int(t.name) for t in (root / str(pid) / "task").iterdir()]
    except OSError:
        return []


def _below(parent, top):
    """The processes under ``top`` ({pid: its parent})."""
    out, new = set(), {top}
    while new:
        new = {p for p, up in parent.items() if up in new} - out - {top}
        out |= new
    return out


def split(proc_root="/proc", put=os.sched_setaffinity, get=os.sched_getaffinity):
    """Every running bridge on its own two cores, the processes it started on the others. What was moved, {pid: cores}."""
    root, parent, tops, moved = Path(proc_root), {}, set(), {}
    for p in root.iterdir():
        if not p.name.isdigit():
            continue
        try:
            stat, args = (p / "stat").read_text(), (p / "cmdline").read_bytes().split(b"\0")
        except OSError:  # it ended meanwhile
            continue
        parent[int(p.name)] = int(stat.rsplit(")", 1)[1].split()[1])
        if any(x.rsplit(b"/", 1)[-1] == NAME for x in args[1:3]):  # python [-u] .../teleop_bridge.py
            tops.add(int(p.name))
    for top in tops:
        for pid, cores in [(top, BRIDGE), *((c, ALL - BRIDGE) for c in _below(parent, top) - tops)]:
            for tid in _tasks(root, pid):
                try:
                    if get(tid) in (ALL, ALL - cores):  # not one somebody has placed otherwise
                        put(tid, cores)
                        moved[pid] = cores
                except OSError:  # ended, or not ours to move
                    continue
    return moved
