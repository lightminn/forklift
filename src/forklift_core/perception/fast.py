"""Whether this process reads a pallet with the compiled steps (``fast_numba``): only one that asked for them at its start.

The control loop's process never does: compiling holds every thread of it for seconds."""
from __future__ import annotations

import numpy as np

_KERNELS = None
MANY, CELL_M = 8000, 0.005  # a line's points are counted by cells from so many on: a wall close by has 150 000 in a few thousand


def warm_up() -> bool:
    """Compiled, or loaded from the cache on the disk, and used from here on. False: no working numba here, read by numpy as before."""
    global _KERNELS
    try:
        from forklift_core.perception import fast_numba

        if fast_numba.compiled():
            fast_numba.warm_up()
            _KERNELS = fast_numba
    except Exception:  # noqa: BLE001 -- numba missing or not loadable here
        _KERNELS = None
    return _KERNELS is not None


def kernels():
    """``fast_numba`` once ``warm_up`` found it, else None."""
    return _KERNELS


def off() -> None:
    """By numpy again (a check of the two against each other)."""
    global _KERNELS
    _KERNELS = None


def _counts(counted, cen, nor, valid, tol):
    from forklift_core.perception import ransac_gpu as rg

    if any(a.dtype != np.float64 for a in (counted, cen, nor)):
        return rg.cpu_counts(counted, cen, nor, valid, tol)
    inside, band = np.zeros(len(valid), np.int64), np.zeros(len(valid), np.int64)
    # the band twice the GPU's: its own width is rounded here to the nearest, not up
    counted, by = np.ascontiguousarray(counted), (cen, nor, valid, float(tol), 2 * rg.BAND_K * rg.U, 2 * rg.BAND_ABS, inside, band)
    p, mid, begin = _KERNELS.cells(counted, CELL_M) if len(counted) >= MANY else (None, (), None)
    if len(mid):
        _KERNELS.counts_by_cells(p, mid, begin, CELL_M, *by)
    else:
        _KERNELS.counts(counted, *by)
    return rg.settle(counted, cen, nor, valid, tol, inside, band)


def zone(depth, k, rot, t, x0, x1, half_y, z0, z1):
    """``fast_numba.zone``'s points of a picture, or None: numpy's way (no kernels here, or a point right at the zone's edge, where the
    two may round to its other sides)."""
    if _KERNELS is None:
        return None
    # one kind of array: a read-only one is another type to numba, compiled for again at the first look
    depth, rot, t = (np.require(a, np.float64, ("C", "W")) for a in (depth, rot, t))
    p, clear = _KERNELS.zone(depth, float(k.fx), float(k.fy), float(k.cx), float(k.cy), rot, t, x0, x1, half_y, z0, z1)
    return p if clear else None


def counter():
    """``fit_faces``'s ``counter`` (see ``ransac_gpu.counter``), or None: its own loop."""
    return None if _KERNELS is None else _counts
