#!/usr/bin/env python3
"""What this computer's Python gives the truck's programs, asked of the paths the truck waits for (truck day 2026-12-22:
no scipy on the Jetson, a standing look on the plain search took 26-40 s and no check had said so). Run with the
truck's own Python after its setup or a sync:

    PYTHONPATH=src .venv/bin/python tools/hwday/runtime_env_check.py

Prints the packages' versions, the search the standing look and the insert-depth check run on, and the seconds one of
each takes. It compiles the numba kernels on its way (a kernel is compiled again once its source file's time or size
changed, as a sync of a new version makes it), so the first look of the day does not. Exit 3 when a path is on its slow
form -- it works, and the setup scripts warn and go on; exit 1 when the kernels do not start at all, which would end a
run's preparation too. Nothing moves and no device is opened.
"""

from __future__ import annotations

import importlib
import math
import platform
import sys
import time

import numpy as np

PACKAGES = ("numpy", "yaml", "websockets", "PIL", "numba", "scipy", "cupy", "pyrealsense2")


def versions() -> dict:
    out = {}
    for name in PACKAGES:
        try:
            out[name] = str(getattr(importlib.import_module(name), "__version__", "installed"))
        except ImportError:
            out[name] = None
        except Exception as exc:  # noqa: BLE001 -- installed and not loadable: said, not raised
            out[name] = f"broken: {type(exc).__name__}: {exc}"[:200]
    return out


def look_seconds() -> tuple:
    """(search, seconds of its compile and the reference's fit, seconds of one look) in a made-up room of about 3,000 wall points."""
    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher, prepare

    half_x, half_y = 7.0, 5.0
    x, y = np.arange(-half_x, half_x, 0.05), np.arange(-half_y, half_y, 0.05)
    walls = np.concatenate([np.column_stack(c) for off in (0.0, 0.05, 0.1) for c in (
        (x, np.full(x.size, half_y + off)), (x, np.full(x.size, -half_y - off)),
        (np.full(y.size, half_x + off), y), (np.full(y.size, -half_x - off), y))])
    a = np.linspace(-math.pi, math.pi, 1600, endpoint=False)
    with np.errstate(divide="ignore"):
        ranges = np.minimum(half_x / np.abs(np.cos(a)), half_y / np.abs(np.sin(a)))
    m = StandingMatcher(Footprint(1.29, 0.17, 0.36), (0.0, 0.0, 0.0), StandingMatchConfig(range_max_m=14.0,
                                                                                         agree_m=0.06))
    start = time.monotonic()
    prepare()
    m.preset(walls)
    m.fit()
    fitted = time.monotonic()
    m.look((0.04, -0.03, 0.01), [(ranges, float(a[0]), float(a[1] - a[0]))] * 3, 0.0, commit=False)
    return m.search, fitted - start, time.monotonic() - fitted


def main() -> int:
    from forklift_core import kernels
    from forklift_core.live.insert_depth_real import warm

    slow, broken = [], False
    print(f"python {platform.python_version()} {platform.machine()}")
    print("packages " + ", ".join(f"{k} {v or '-'}" for k, v in versions().items()))
    try:
        kernels.prefer_fast()
        seconds = kernels.warm_up()
        mode = kernels.recorded(kernels.mode())
    except Exception as exc:  # noqa: BLE001 -- numba installed and not loadable
        mode, seconds = f"broken ({type(exc).__name__}: {exc})"[:300], 0.0
        broken = True
    print(f"kernels {mode} (warm-up {seconds:.1f} s), route search {kernels.route_search()}")
    if mode != "numba" and not broken:
        slow.append("kernels")
    elif not broken and kernels.route_search() != "compiled":
        slow.append("route search")
    search, fit_s, look_s = look_seconds()
    print(f"standing look: {search}, its compile and the map's fit {fit_s:.2f} s, one look {look_s:.2f} s")
    if search == "brute":
        slow.append("standing look")
    check = warm()
    print(f"insert-depth check: {check['search']}, warm-up {check['s']:.2f} s")
    if check["search"] == "brute":
        slow.append("insert-depth check")
    from forklift_core.perception import fast

    start, read = time.monotonic(), fast.warm_up()
    print(f"pallet read: {'compiled' if read else 'numpy'}, warm-up {time.monotonic() - start:.2f} s")
    if not read:
        slow.append("pallet read")
    if broken:
        print("BROKEN: the kernels do not start in this Python, and a run that prepares them would not either")
        return 1
    if slow:
        print("SLOW: " + ", ".join(slow) + " -- numba does not work in this Python (.[perf]), or its JIT is off")
        return 3
    print("READY")
    return 0


if __name__ == "__main__":
    sys.exit(main())
