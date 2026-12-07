#!/usr/bin/env python3
"""(c) GPU smoke on the Jetson (plan docs/plans/2026-12-07-read-frame-speed.md 12): N processes each import CuPy,
make the CUDA context, run one elementwise kernel and hold, while the parent reads the system's MemAvailable before
and with all N holding -- so a 1-process and a 3-process run say what each read-pool child's context would cost
(Codex GPU r1 P2-3: a single process's RSS mixes the context with the allocations, and a later ``free -m`` runs after
the context is gone). Each child also reports the CUDA libraries it actually loaded (``/proc/self/maps``) and the
NVRTC version, since ``runtimeGetVersion`` is CuPy's statically linked number (P2-2).

One JSON line on stdout. Exit 0: every child ran the kernel, its result matched and it was still holding when the
memory was read; 1: a child failed after import or had gone; 2: the import failed (nothing installed, or CUDA not
found); 3: not every child reported within --timeout-s (the reports that came are in the line).

  PYTHONPATH=src .venv/bin/python tools/hwday/gpu_smoke.py --procs 1
  PYTHONPATH=src .venv/bin/python tools/hwday/gpu_smoke.py --procs 3
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import queue
import sys
import time

LIBS = ("libcuda.so", "libnvrtc", "libcudart", "libnvrtc-builtins")


def mem_available_mib(text: str | None = None) -> float:
    """MemAvailable from /proc/meminfo (or ``text``) in MiB."""
    if text is None:
        with open("/proc/meminfo") as f:
            text = f.read()
    for line in text.splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / 1024
    raise ValueError("no MemAvailable line")


def _rss_mib() -> float:
    with open(f"/proc/{os.getpid()}/status") as f:
        return int(f.read().split("VmRSS:")[1].split()[0]) / 1024


def loaded_libs(maps: str | None = None) -> list[str]:
    """Paths of the CUDA libraries mapped into this process (or in ``maps``)."""
    if maps is None:
        with open(f"/proc/{os.getpid()}/maps") as f:
            maps = f.read()
    out = set()
    for line in maps.splitlines():
        parts = line.split()
        if parts and parts[-1].startswith("/") and any(n in os.path.basename(parts[-1]) for n in LIBS):
            out.add(parts[-1])
    return sorted(out)


def child(module: str, ready, go, hold_s: float) -> None:
    rep: dict = {"pid": os.getpid(), "rss_mib": {"start": round(_rss_mib(), 1)}}
    try:
        cp = __import__(module)
    except Exception as exc:  # noqa: BLE001 -- reported, the parent decides
        rep.update(stage="import", error=f"{type(exc).__name__}: {exc}")
        ready.put(rep)
        return
    try:
        import numpy as np

        rep["rss_mib"]["imported"] = round(_rss_mib(), 1)
        cp.cuda.Device(0).synchronize()  # the primary context, nothing allocated
        rep["rss_mib"]["context"] = round(_rss_mib(), 1)
        rt = cp.cuda.runtime
        rep.update(cupy=cp.__version__, runtime_static=rt.runtimeGetVersion(), driver=rt.driverGetVersion(),
                   nvrtc=list(cp.cuda.nvrtc.getVersion()), device=rt.getDeviceProperties(0)["name"].decode())
        a = cp.arange(1 << 20, dtype=cp.float32)
        k = cp.ElementwiseKernel("float32 x", "float32 z", "z = x * x + 1.0f", "fk_smoke")
        times = []
        for _ in range(2):
            t = time.perf_counter()
            z = k(a)
            cp.cuda.Device(0).synchronize()
            times.append(round((time.perf_counter() - t) * 1e3, 2))
        ok = bool(np.allclose(z[:5].get(), np.arange(5, dtype=np.float32) ** 2 + 1))
        rep.update(kernel_ms_first_second=times, kernel_ok=ok, libs=loaded_libs())
        rep["rss_mib"]["kernel"] = round(_rss_mib(), 1)
        rep["stage"] = "done" if ok else "kernel_wrong"
    except Exception as exc:  # noqa: BLE001
        rep.update(stage="cuda", error=f"{type(exc).__name__}: {exc}")
    ready.put(rep)
    # hold the context until the parent has read the memory and lets go; hold_s is only a backstop for a parent
    # that died (the parent terminates whatever is still alive when it is done)
    go.wait(hold_s)


def run(procs: int, module: str = "cupy", timeout_s: float = 300.0) -> tuple[int, dict]:
    """Exit 0 / 1 / 2 as in the module doc, 3 when not every child reported within ``timeout_s`` (one deadline for
    the whole run; the reports that came are kept). The memory is read only while every child that ran the kernel
    is still alive, and that is checked (Codex GPU round 2 P2)."""
    ctx = mp.get_context("spawn")
    ready, go = ctx.Queue(), ctx.Event()
    before = mem_available_mib()
    kids = [ctx.Process(target=child, args=(module, ready, go, 3 * timeout_s)) for _ in range(procs)]
    for p in kids:
        p.start()
    reps, holding, alive, timed_out = [], None, None, False
    deadline = time.monotonic() + timeout_s
    try:
        while len(reps) < procs:
            left = deadline - time.monotonic()
            if left <= 0:
                timed_out = True
                break
            try:
                reps.append(ready.get(timeout=left))
            except queue.Empty:
                timed_out = True
                break
        if not timed_out:
            holding = mem_available_mib()
            alive = sum(p.is_alive() for p in kids)
    finally:
        go.set()
        for p in kids:
            p.join(timeout=10)
        for p in kids:
            if p.is_alive():
                p.terminate()
                p.join(timeout=5)
            if p.is_alive():  # a child that ignores SIGTERM would hold the interpreter's exit (Codex GPU r3 P2)
                p.kill()
                p.join(timeout=5)
    out = {"procs": procs, "reports": len(reps), "timed_out": timed_out,
           "mem_available_mib": {"before": round(before, 1),
                                 "all_holding": None if holding is None else round(holding, 1)},
           "per_process_mib": None if holding is None else round((before - holding) / procs, 1),
           "alive_at_sample": alive, "children": reps}
    if timed_out:
        return 3, out
    if any(r.get("stage") == "import" for r in reps):
        return 2, out
    done = sum(r.get("stage") == "done" for r in reps)
    return (0 if done == procs and alive == procs else 1), out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--procs", type=int, default=1)
    ap.add_argument("--module", default="cupy", help=argparse.SUPPRESS)  # tests: a module that is not there
    ap.add_argument("--timeout-s", type=float, default=300.0)
    a = ap.parse_args(argv)
    if a.procs < 1:
        ap.error("--procs must be at least 1")
    code, out = run(a.procs, a.module, a.timeout_s)
    out["exit"] = code
    print(json.dumps(out, ensure_ascii=False))
    return code


if __name__ == "__main__":
    sys.exit(main())
