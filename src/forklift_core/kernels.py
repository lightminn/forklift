"""Which implementation the hot obstacle and permission kernels use (real-time plan D2,
docs/plans/2026-10-17-realtime-sim.md).

- ``reference``: the original NumPy code, kept as the oracle every other implementation is compared with;
- ``numpy``: the vectorised NumPy code (S1), bit for bit the reference's results;
- ``numba``: compiled kernels (S3) where they exist, the ``numpy`` code elsewhere; needs the optional ``numba``.

``FORKLIFT_KERNELS`` picks one. Unset (or ``auto``) a process uses ``reference``, so a judged batch run computes
as before -- its planners spend wall-clock budgets, and faster kernels could let them weigh other candidates (Codex
real-time round 6 P2); a real-time run calls ``prefer_fast`` to take ``numba`` (or ``numpy`` without it). ``set_mode``
changes it in a running process (tests and ``tools/perf_bench.py``).
"""

from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

MODES = ("reference", "numpy", "numba")


_PKG = Path(__file__).resolve().parent
# the modules whose kernels numba compiles with cache=True (their cache files sit in each one's __pycache__)
NUMBA_MODULES = ("control/permission_numba.py", "control/shadow_numba.py", "perception/grid_numba.py",
                 "planning/arc_numba.py")


def find_numba() -> bool:
    return importlib.util.find_spec("numba") is not None


def _fastest() -> str:
    return "numba" if find_numba() else "numpy"


def _resolve(name: str) -> str:
    if name == "auto":
        return "reference"
    if name not in MODES:
        raise ValueError(f"FORKLIFT_KERNELS must be one of auto, {', '.join(MODES)}: {name!r}")
    if name == "numba" and importlib.util.find_spec("numba") is None:
        raise ValueError("FORKLIFT_KERNELS=numba but numba is not installed")
    return name


_ASKED = os.environ.get("FORKLIFT_KERNELS", "auto")
_mode = _resolve(_ASKED)


def mode() -> str:
    return _mode


def set_mode(name: str) -> str:
    """Set the implementation; returns the one it replaced."""
    global _mode
    previous, _mode = _mode, _resolve(name)
    return previous


def prefer_fast() -> str:
    """The fastest implementation here, unless FORKLIFT_KERNELS names one (a real-time run's default)."""
    if _ASKED == "auto":
        set_mode(_fastest())
    return _mode


# the recorded name of the numba mode when numba runs its kernels as plain Python (its JIT off by NUMBA_DISABLE_JIT or
# a .numba_config.yaml): not the load C14 measured (Codex item 19 r1-r2 P2)
NUMBA_NOJIT = "numba-nojit"


def numba_compiles() -> bool:
    """The kernels are numba's compiled dispatchers in this process -- asked of a kernel itself, so every way numba's
    JIT can be switched off (environment, config file) is seen; with the JIT off ``njit`` returns the Python
    function."""
    try:
        from numba.core.dispatcher import Dispatcher

        from forklift_core.control import permission_numba as pn

        return isinstance(pn.walk, Dispatcher)
    except Exception:  # noqa: BLE001 -- numba missing or broken: not compiled
        return False


def recorded(name: str) -> str:
    """The kernels a run records for ``name``: ``numba`` whose kernels are not compiled is :data:`NUMBA_NOJIT`."""
    return NUMBA_NOJIT if name == "numba" and not numba_compiles() else name


def run_mode() -> str:
    """The mode ``prefer_fast`` takes, without taking it, as a run records it (the operating preconditions compare it
    with C14's kernels: hardware-day review item 19)."""
    return recorded(_fastest() if _ASKED == "auto" else _mode)


def prefer_compiled() -> str:
    """numba when installed, unless FORKLIFT_KERNELS names one; otherwise the mode stays as it is. The teleop
    bridge's choice (2026-12-07): on its permit path the numpy kernels are no faster than the reference (a bundle
    of two arcs both ways 63 ms against 54 ms on a laptop, numba 4.3 ms)."""
    if _ASKED == "auto" and _fastest() == "numba":
        set_mode("numba")
    return _mode


def route_search() -> str:
    """What this process's route searches check a motion with, for the records: ``compiled`` or ``python`` (slower)."""
    on = _mode == "numba" and getattr(sys.modules.get("forklift_core.planning.arc_numba"), "ready", False)
    return "compiled" if on else "python"


def cache_state() -> dict:
    """The compiled modules' on-disk numba cache before a warm-up: per module an index file (``*.nbi``) in its
    ``__pycache__``, and whether one is newer than its source. numba drops an entry whose source file's time or size
    changed -- a deploy that writes the tree again (git archive gives every file the commit's time) means a full
    compile at the next warm-up; the same commit written again keeps the cache when ``__pycache__`` is left."""
    with_index = fresh = 0
    writable = True
    for rel in NUMBA_MODULES:
        src = _PKG / rel
        cache = src.parent / "__pycache__"
        writable = writable and os.access(cache if cache.exists() else src.parent, os.W_OK)
        try:
            src_t = src.stat().st_mtime
        except OSError:
            continue
        try:
            idx_t = [i.stat().st_mtime for i in cache.glob(f"{src.stem}.*.nbi")] if cache.exists() else []
        except OSError:  # an index removed between the listing and its time: this module's cache is not known
            continue
        with_index += bool(idx_t)
        fresh += any(t >= src_t for t in idx_t)
    return {"modules": len(NUMBA_MODULES), "with_index": with_index, "fresh": fresh, "writable": writable}


def warm_up() -> float:
    """Compile (or load from the on-disk cache) every numba kernel now, on tiny inputs, so no compilation happens
    in a real-time run's control loop (real-time plan D3). Returns the seconds it took; 0 unless numba is chosen."""
    if _mode != "numba":
        return 0.0
    import time

    import numpy as np

    from forklift_core.control import permission_numba as pn
    from forklift_core.perception import grid_numba as gn

    start = time.perf_counter()
    one = np.ones(1)
    parts = (one * 1.0, one * 0.2, one * 0.3, one * 0.0, one * 0.0)
    state = np.ones((8, 8), dtype=np.uint8)
    stamp = np.full((8, 8), 0.5)
    box = pn.own_lookup(0.0, 0.0, 0.05, 8, 8, 0.2, 0.2, 1.0, 0.0, *parts)
    pn.walk(state, stamp, 0.0, 0.0, 0.05, one * 0.2, one * 0.2, one, one * 0.0, one * 0.0, one * 0.01, 1, False,
            *parts, True, box[0], box[1], box[2], box[3], box[4], box[5], box[6], True, np.zeros((8, 8), dtype=bool))
    mask = np.zeros((8, 8), dtype=bool)
    gn.ray_mask(8, 8, 0.0, 0.0, 0.05, 0.2, 0.2, one, one * 0.0, one * 0.1, np.arange(0.0, 0.1, 0.025))
    gn.line_close(mask, 2, 1)
    offsets = np.zeros((1, 2), dtype=np.int64)
    gn.erode(mask, offsets), gn.dilate(mask, offsets)
    rows = gn.row_intervals(offsets)
    gn.erode_rows(mask, rows), gn.dilate_rows(mask, rows)
    # real-time plan 5.26 G3-1b: the beam-cell erosion test (used only with FORKLIFT_GRID_CLEAR_KERNEL=1)
    ci = np.zeros(1, dtype=np.int64)
    gn.cells_eroded_rows(gn.next_off(mask), ci, ci, rows), gn.cells_eroded(mask, ci, ci, offsets)
    from forklift_core.control import shadow_numba as sn  # plan 5.27: the arrays apply() hands it

    cells = np.zeros(1, dtype=np.int64)
    sn.retained(cells, cells, one * 0.1, mask, stamp, mask, cells, cells, one * 0.05)
    warm_route_search()
    return time.perf_counter() - start


def warm_route_search() -> str:
    """The route search's check alone compiled (or read from its cache), for a client that searches ways and runs no
    permission; without it a search goes on as before, slower. Returns ``route_search()``."""
    if _mode == "numba":
        try:
            from forklift_core.planning import arc_numba

            arc_numba.warm()
        except Exception as exc:  # noqa: BLE001 -- not compiled here
            print(f"route search not compiled, the Python check is used: {type(exc).__name__}: {exc}"[:400], file=sys.stderr)
    return route_search()


__all__ = ["MODES", "NUMBA_MODULES", "cache_state", "find_numba", "mode", "prefer_compiled", "prefer_fast",
           "route_search", "set_mode", "warm_route_search", "warm_up"]
