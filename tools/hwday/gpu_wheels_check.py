#!/usr/bin/env python3
"""After ``gpu_setup.sh install`` (plan docs/plans/2026-12-07-read-frame-speed.md 12): the four GPU wheels are there
at their pinned versions (with numpy 2.5.5, checked by the install step, the pins satisfy CuPy's own requirements),
and no line of ``pip check`` -- stdout or stderr, where pip reports a package whose metadata it cannot read -- names
one of them. Every other line (another package's conflict, a platform note) is shown and does not fail, whatever pip
check's exit status (Codex GPU rounds 2-3 P2).

  .venv/bin/python tools/hwday/gpu_wheels_check.py      # exit 0 consistent, 1 not
"""

from __future__ import annotations

import re
import subprocess
import sys

PINS = {"cupy-cuda13x": "14.2.0", "cuda-pathfinder": "1.9.1", "nvidia-cuda-nvrtc": "13.2.86",
        "nvidia-cuda-runtime": "13.2.86"}
_TOKEN = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.\-]*")


def norm(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def problems(pip_text: str, installed: dict) -> list[str]:
    """``pip_text``: pip check's stdout and stderr; ``installed``: distribution name -> version or None. The reasons
    the GPU wheels are not consistent."""
    bad = []
    for name, want in PINS.items():
        got = installed.get(name)
        if got is None:
            bad.append(f"{name} not installed")
        elif got != want:
            bad.append(f"{name} {got}, pinned {want}")
    for line in pip_text.splitlines():
        if any(norm(t) in PINS for t in _TOKEN.findall(line)):
            bad.append(f"pip check: {line.strip()}")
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
    bad = problems(r.stdout + "\n" + r.stderr, installed)
    for b in bad:
        print(f"NOT CONSISTENT: {b}", file=sys.stderr)
    print("gpu wheels consistent" if not bad else "gpu wheels NOT consistent")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
