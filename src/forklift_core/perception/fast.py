"""Whether this process reads a pallet with the compiled steps (``fast_numba``): only one that asked for them at its start.

The control loop's process never does: compiling holds every thread of it for seconds."""
from __future__ import annotations

import numpy as np

_KERNELS = None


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
    _KERNELS.counts(np.ascontiguousarray(counted), cen, nor, valid, float(tol), 2 * rg.BAND_K * rg.U, 2 * rg.BAND_ABS, inside, band)
    return rg.settle(counted, cen, nor, valid, tol, inside, band)


def counter():
    """``fit_faces``'s ``counter`` (see ``ransac_gpu.counter``), or None: its own loop."""
    return None if _KERNELS is None else _counts
