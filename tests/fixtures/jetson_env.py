"""The truck's Python on this computer: what the Jetson's ``~/forklift/.venv`` has, and nothing else importable.

The laptop and ws1 have scipy, the Jetson has not: a standing look fell back to a plain search there and took 26-40 s
with the truck waiting, and every test here had run the fast one (2026-12-22). ``run(code)`` runs a piece of Python in
a process of its own where a package the Jetson was not given is not found, as on the truck.

What the Jetson has is read, not listed here: the extras ``tools/hwday/jetson_setup.sh`` installs (``.[real,...]``),
their packages in pyproject.toml, and what those need. pyrealsense2 (built from source) and CuPy (the GPU wheels) come
by scripts of their own and may be missing, so they are not found either (``APART``).
"""

from __future__ import annotations

import importlib.metadata as md
import json
import os
import re
import subprocess
import sys
from importlib.machinery import PathFinder
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SETUP = ("tools/hwday/jetson_setup.sh", "tools/hwday/jetson_prep.sh")
APART = {"pyrealsense2": "tools/hwday/jetson_librealsense_build.sh", "cupy": "tools/hwday/gpu_setup.sh"}
HIDDEN_ENV = "FORKLIFT_TEST_NOT_ON_JETSON"


def _name(requirement: str) -> str:
    return re.sub(r"[-_.]+", "-", re.match(r"[A-Za-z0-9._-]+", requirement.strip()).group()).lower()


def installed_extras(script: str) -> tuple:
    """The extras of this package a setup script installs."""
    found = {m for m in re.findall(r'pip install [^\n]*-e \\?"\.\[([a-z,]+)\]', (REPO / script).read_text())}
    assert len(found) == 1, f"{script}: one pip install of this package expected, found {sorted(found)}"
    return tuple(sorted(found.pop().split(",")))


def _extra(text: str, name: str) -> list:
    m = re.search(rf"^{name} = \[(.*?)\]", text, re.M | re.S)
    assert m, f"pyproject.toml has no {name}"
    return [_name(r) for r in re.findall(r'"([^"]+)"', m.group(1))]


def distributions() -> set:
    """The distributions in the Jetson's environment, by what is installed here for the packages it was given."""
    text = (REPO / "pyproject.toml").read_text()
    todo = _extra(text, "dependencies")
    for extra in installed_extras(SETUP[0]):
        todo += _extra(text, extra)
    out = set()
    while todo:
        name = todo.pop()
        if name in out:
            continue
        out.add(name)
        try:
            needs = md.requires(name) or []
        except md.PackageNotFoundError:  # numba on a computer without it: its own needs are not known here
            continue
        todo += [_name(r) for r in needs if "extra ==" not in r]
    return out


def importable() -> set:
    """The names those distributions are imported by."""
    have = distributions()
    return {top for top, dists in md.packages_distributions().items() if {_name(d) for d in dists} & have}


def hidden() -> list:
    """The names importable on this computer and not on the Jetson."""
    have = importable()
    return sorted(set(md.packages_distributions()) - have - set(sys.stdlib_module_names)
                  - {"forklift_core", "forklift_learned"})


class _NotFound:
    """``PathFinder`` that does not find ``names``: the import fails, and ``find_spec`` says None, as on the Jetson."""

    def __init__(self, names):
        self.names = frozenset(names)

    def find_spec(self, fullname, path=None, target=None):
        return None if fullname.partition(".")[0] in self.names else PathFinder.find_spec(fullname, path, target)

    def invalidate_caches(self):
        PathFinder.invalidate_caches()


def hide(names) -> None:
    """In a fresh process: ``names`` are not found from here on."""
    for n in sorted(set(names) & set(sys.modules)):  # what a .pth file of this computer put there before any import
        assert getattr(sys.modules[n], "__file__", None) is None or n == "_distutils_hack", f"{n} is imported already"
        del sys.modules[n]
    sys.meta_path[:] = [_NotFound(names) if f is PathFinder else f for f in sys.meta_path]


def run(code: str, *, without=(), env=None, timeout: float = 240.0) -> str:
    """``code`` in a new process as on the Jetson (``without``: packages missing besides): its stdout. The module path
    is the truck's scripts': the repository's ``src`` and ``tools``."""
    head = (f"import json, os, sys; sys.path.insert(0, {str(Path(__file__).parent)!r}); import jetson_env; "
            f"jetson_env.hide(json.loads(os.environ[{HIDDEN_ENV!r}]))\n")
    path = os.pathsep.join(str(REPO / p) for p in ("src", "tools", "tools/hwday"))
    out = subprocess.run([sys.executable, "-c", head + code], cwd=REPO, capture_output=True, text=True, timeout=timeout,
                         env={**os.environ, "PYTHONPATH": path, HIDDEN_ENV: json.dumps([*hidden(), *without]),
                              **(env or {})})
    assert out.returncode == 0, out.stdout[-2000:] + out.stderr[-6000:]
    return out.stdout
