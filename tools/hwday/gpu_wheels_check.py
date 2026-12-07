#!/usr/bin/env python3
"""After ``gpu_setup.sh install`` (plan docs/plans/2026-12-07-read-frame-speed.md 12): the four GPU wheels are there
at their pinned versions, and ``pip check`` reports no conflict naming one of them -- as the package or as its
requirement. A conflict between other packages (e.g. a missing nvidia-cuda-cupti some other wheel wants) is shown
but does not fail; a ``pip check`` that failed without a report it could read does (Codex GPU round 2 P2).

  .venv/bin/python tools/hwday/gpu_wheels_check.py      # exit 0 consistent, 1 not
"""

from __future__ import annotations

import re
import subprocess
import sys

PINS = {"cupy-cuda13x": "14.2.0", "cuda-pathfinder": "1.9.1", "nvidia-cuda-nvrtc": "13.2.86",
        "nvidia-cuda-runtime": "13.2.86"}
_LINE = re.compile(r"(\S+) \S+ (?:requires|has requirement) ([A-Za-z0-9][A-Za-z0-9_.\-]*)")


def norm(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def problems(pip_out: str, pip_code: int, installed: dict) -> list[str]:
    """``installed``: distribution name -> version or None. The reasons the GPU wheels are not consistent."""
    bad = []
    for name, want in PINS.items():
        got = installed.get(name)
        if got is None:
            bad.append(f"{name} not installed")
        elif got != want:
            bad.append(f"{name} {got}, pinned {want}")
    lines = [ln for ln in pip_out.splitlines() if ln.strip() and not ln.startswith("No broken requirements")]
    for line in lines:
        m = _LINE.match(line)
        if m is None:
            if pip_code:
                bad.append(f"pip check line not understood: {line}")
        elif norm(m.group(1)) in PINS or norm(m.group(2)) in PINS:
            bad.append(f"pip check: {line}")
    if pip_code and not lines:
        bad.append(f"pip check exited {pip_code} without a report")
    return bad


def main() -> int:
    from importlib.metadata import PackageNotFoundError, version

    installed = {}
    for name in PINS:
        try:
            installed[name] = version(name)
        except PackageNotFoundError:
            installed[name] = None
    r = subprocess.run([sys.executable, "-m", "pip", "check"], capture_output=True, text=True)
    sys.stdout.write(r.stdout)
    sys.stderr.write(r.stderr)
    bad = problems(r.stdout, r.returncode, installed)
    for b in bad:
        print(f"NOT CONSISTENT: {b}", file=sys.stderr)
    print("gpu wheels consistent" if not bad else "gpu wheels NOT consistent")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
