"""Hardware day: the teleop bridge has two of the truck computer's six cores to itself while the pallet tools work.

2026-12-23: the camera's three reading processes, nice 10 and free to run anywhere, held the bridge's 20 ms cycle at 40 to 45 ms
three times in a second, and the bridge stopped the truck (loop_slow). With the bridge on cores 1 and 2 and everything else on the
other four, every later look and the rest of the round went by without one cycle over 40 ms. Nothing is changed on a computer
that does not have just those six cores (a laptop, a node), and nothing outlasts the processes."""
import os
from pathlib import Path

ALL, BRIDGE, CAMERA = frozenset(range(6)), frozenset((1, 2)), frozenset((3, 4, 5))  # as the first whole round ran
NAME = b"teleop_bridge.py"
AGAIN_S = 5.0  # how often a console started again since, or a child of it, is looked for


def here():
    """The computer has just those six cores."""
    return os.cpu_count() == len(ALL)


def keep_off(cores=ALL - BRIDGE):
    """This process, and what it starts from here on, on ``cores`` of those it has now. Refused, it runs on as it did."""
    try:
        now = os.sched_getaffinity(0)
        if here() and now & cores and now != now & cores:
            os.sched_setaffinity(0, now & cores)
    except OSError as exc:
        print(f"코어를 못 나눔: {exc}", flush=True)


def _script(args):
    """The script a python runs, by its name, started as the console starts its own: ``python [-u] script ...``; else None."""
    if not args[0].rsplit(b"/", 1)[-1].startswith(b"python"):
        return None
    rest = args[2:] if args[1:2] == [b"-u"] else args[1:]
    return rest[0].rsplit(b"/", 1)[-1] if rest and not rest[0].startswith(b"-") else None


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
            stat, args = (p / "stat").read_bytes(), (p / "cmdline").read_bytes().split(b"\0")
        except OSError:  # it ended meanwhile
            continue
        parent[int(p.name)] = int(stat.rsplit(b")", 1)[1].split()[1])
        if _script(args) == NAME:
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
