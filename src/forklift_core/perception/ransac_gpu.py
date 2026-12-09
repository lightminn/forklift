"""RANSAC inlier counts of ``instance_fit.fit_faces`` on the GPU, equal to the CPU counts by construction
(plan docs/plans/2026-12-09-gpu-ransac-count.md).

The CPU count of a drawn line (centre ``c``, unit normal ``n``) is ``int((np.abs((counted - c) @ n) < tol).sum())``.
The differences ``dx, dy`` are correctly rounded on both sides, so they are bit-equal; only the two-term dot product
``dx*nx + dy*ny`` may round differently (two products and a sum, or an FMA, in either order). Every such evaluation is
within ``(2u + u^2) S`` of the exact value, ``u = 2^-53``, ``S = |dx*nx| + |dy*ny|``, so two of them differ by at most
``4u S (1 + u/2)`` -- in round-to-nearest, NumPy's and CUDA's default, with normal numbers. A subnormal product or sum
adds at most half of ``ETA = 2^-1074`` per rounding (three per evaluation), so ``BAND_ABS = 4 ETA`` covers that too
(Codex plan round 1 P2-1: with ``dx = dy = ETA`` and ``tol = 2 ETA`` the relative band alone is 0 and two
evaluations split). A point whose GPU residual is farther than ``BAND_K u S + BAND_ABS`` from the threshold
(``BAND_K = 8``: twice the relative bound) is on the same side of ``tol`` under any of them. The GPU counts both the inliers and the points inside that band;
a candidate with any band point (or a non-finite residual, which the band test takes in) is counted again on the CPU
with the original expression over the whole array -- not over the band points alone, since numpy's matmul on a subset
can take another kernel path. Every count is then the CPU's.

CuPy is imported on first use, so importing this module makes no CUDA context (a forking tool's parent stays clean).
``counter()`` is None when the GPU cannot be used (``status()`` says why, logged once per process); a GPU failure
during a call counts that call on the CPU from the same draws and turns the GPU off for the process.
"""
from __future__ import annotations

import logging

import numpy as np

U = 2.0 ** -53
BAND_K = 8.0
ETA = 2.0 ** -1074
BAND_ABS = 4 * ETA

_log = logging.getLogger(__name__)
_state: dict = {"status": "unused", "kernel": None, "cp": None}
STATS = {"calls": 0, "candidates": 0, "band_candidates": 0, "band_points": 0, "cpu_calls": 0}

KERNEL = r"""
extern "C" __global__ void counts(const double* pts, const int n, const double* cen, const double* nor,
                                  const int* valid, const int m, const double tol, const double band_k,
                                  const double band_abs,
                                  int* inside, int* band) {
    __shared__ int a_in[256];
    __shared__ int a_band[256];
    const int k = blockIdx.x;
    const int t = threadIdx.x;
    int s_in = 0, s_band = 0;
    if (k < m && valid[k]) {
        const double cx = cen[2 * k], cy = cen[2 * k + 1], nx = nor[2 * k], ny = nor[2 * k + 1];
        for (int i = t; i < n; i += blockDim.x) {
            const double dx = __dsub_rn(pts[2 * i], cx);
            const double dy = __dsub_rn(pts[2 * i + 1], cy);
            const double px = __dmul_rn(dx, nx), py = __dmul_rn(dy, ny);
            const double r = __dadd_rn(px, py);
            const double s = __dadd_rn(fabs(px), fabs(py));
            s_in += fabs(r) < tol ? 1 : 0;
            const double w = __dadd_ru(__dmul_ru(band_k, s), band_abs);  /* rounded up: never narrower */
            s_band += (fabs(__dsub_rn(fabs(r), tol)) > w) ? 0 : 1;  /* NaN, inf: in the band */
        }
    }
    a_in[t] = s_in;
    a_band[t] = s_band;
    __syncthreads();
    for (int w = blockDim.x / 2; w > 0; w >>= 1) {
        if (t < w) { a_in[t] += a_in[t + w]; a_band[t] += a_band[t + w]; }
        __syncthreads();
    }
    if (k < m && t == 0) { inside[k] = a_in[0]; band[k] = a_band[0]; }
}
"""
THREADS = 256


def cpu_count(counted, c, n, tol) -> int:
    """The CPU loop's own count of one line (instance_fit.fit_faces)."""
    return int((np.abs((counted - c) @ n) < tol).sum())


def cpu_counts(counted, cen, nor, valid, tol) -> np.ndarray:
    out = np.full(len(valid), -1, dtype=np.int64)
    for k in np.flatnonzero(valid):
        out[k] = cpu_count(counted, cen[k], nor[k], tol)
    return out


def band_test(r, s, tol):
    """The kernel's per-point decision in numpy (for checks): (inside ``|r| < tol``, inside the band)."""
    r, s = np.asarray(r, dtype=float), np.asarray(s, dtype=float)
    with np.errstate(invalid="ignore", over="ignore"):
        return np.abs(r) < tol, ~(np.abs(np.abs(r) - tol) > (BAND_K * U) * s + BAND_ABS)


def settle(counted, cen, nor, valid, tol, inside, band) -> np.ndarray:
    """Counts from residuals evaluated elsewhere (``inside`` per candidate) made the CPU's: every valid candidate with
    a band point is counted again on the CPU over the whole array; invalid ones are -1."""
    ok = np.asarray(valid).astype(bool)
    out = np.where(ok, np.asarray(inside, dtype=np.int64), -1)
    again = np.flatnonzero(ok & (np.asarray(band) > 0))
    for k in again:
        out[k] = cpu_count(counted, cen[k], nor[k], tol)
    STATS["band_candidates"] += len(again)
    STATS["band_points"] += int(np.asarray(band)[ok].sum())
    return out


def _init() -> None:
    try:
        import cupy as cp

        if cp.cuda.runtime.getDeviceCount() < 1:
            raise RuntimeError("no CUDA device")
        mod = cp.RawModule(code=KERNEL, options=("--fmad=false",))
        _state.update(status="ready", kernel=mod.get_function("counts"), cp=cp)
    except Exception as exc:  # noqa: BLE001 -- any reason the GPU cannot be used leaves the CPU path
        _state["status"] = f"unavailable:{type(exc).__name__}:{exc}"
        _log.warning("ransac_count_gpu: GPU not used, counting on the CPU (%s)", _state["status"])


def status() -> str:
    """unused (never asked), ready, unavailable:<why> or failed:<why> (a call failed; the CPU counts from then on)."""
    return _state["status"]


def _gpu_counts(counted, cen, nor, valid, tol) -> np.ndarray:
    STATS["calls"] += 1
    STATS["candidates"] += int(np.count_nonzero(valid))
    arrays = (counted, cen, nor)
    if _state["status"] != "ready" or any(np.asarray(a).dtype != np.float64 for a in arrays) \
            or np.asarray(counted).ndim != 2 or np.asarray(counted).shape[1] != 2 or len(counted) >= 2 ** 31:
        STATS["cpu_calls"] += 1
        return cpu_counts(counted, cen, nor, valid, tol)
    cp = _state["cp"]
    m = len(valid)
    try:
        pts = cp.asarray(np.ascontiguousarray(counted))
        inside = cp.zeros(m, dtype=cp.int32)
        band = cp.zeros(m, dtype=cp.int32)
        _state["kernel"]((m,), (THREADS,), (pts, np.int32(len(counted)), cp.asarray(np.ascontiguousarray(cen)),
                                            cp.asarray(np.ascontiguousarray(nor)),
                                            cp.asarray(np.ascontiguousarray(valid, dtype=np.int32)), np.int32(m),
                                            np.float64(tol), np.float64(BAND_K * U), np.float64(BAND_ABS), inside,
                                            band))
        inside_h, band_h = cp.asnumpy(inside), cp.asnumpy(band)
    except Exception as exc:  # noqa: BLE001 -- the same draws are counted on the CPU; the GPU is off from here
        _state["status"] = f"failed:{type(exc).__name__}:{exc}"
        _log.warning("ransac_count_gpu: GPU call failed, counting on the CPU from now on (%s)", _state["status"])
        STATS["cpu_calls"] += 1
        return cpu_counts(counted, cen, nor, valid, tol)
    return settle(counted, cen, nor, valid, tol, inside_h, band_h)


def counter():
    """The GPU counting function ``(counted, cen, nor, valid, tol) -> counts`` (-1 = invalid), or None when the GPU
    cannot be used in this process -- or NumPy is set to raise or call on a floating-point error, where the CPU
    loop's matmul could raise and the GPU's would not (Codex plan round 1 P3); the CPU loop then runs as before."""
    if not set(np.geterr().values()) <= {"ignore", "warn"}:
        return None
    if _state["status"] == "unused":
        _init()
    return _gpu_counts if _state["status"] == "ready" else None


__all__ = ["BAND_ABS", "BAND_K", "ETA", "STATS", "U", "band_test", "counter", "cpu_count", "cpu_counts", "settle", "status"]
