"""The real loop reads no module from the disk once it runs (docs/plans/2026-12-18-layer-compute-late.md 3): every import
written inside a function it can reach is loaded before the first tick."""

from __future__ import annotations

import ast
import importlib.util
import os
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
SRC = REPO / "src"
ROOTS = ("forklift_core.mission.core", "forklift_core.live.real_loop", "forklift_core.live.real_layer")
# numba's kernels are loaded by the run's warm-up in the mode that uses them; cupy is the workstation's only
ELSEWHERE = {"cupy", "forklift_core.control.permission_numba", "forklift_core.perception.grid_numba",
             "forklift_core.control.shadow_numba", "forklift_core.planning.arc_numba"}


def _file(module: str) -> Path:
    return SRC / (module.replace(".", "/") + ".py")


def _imports_in_functions(module: str) -> set[str]:
    out: set[str] = set()
    if not _file(module).exists():
        return out
    for fn in ast.walk(ast.parse(_file(module).read_text())):
        if not isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
            continue
        for n in ast.walk(fn):
            if isinstance(n, ast.Import):
                out |= {a.name for a in n.names}
            elif isinstance(n, ast.ImportFrom) and n.level == 0 and n.module:
                out.add(n.module)
                out |= {q for a in n.names if _file(q := f"{n.module}.{a.name}").exists()}
    return out


def _reached() -> dict[str, str]:
    seen, todo, found = set(), list(ROOTS), {}
    while todo:
        module = todo.pop()
        if module in seen:
            continue
        seen.add(module)
        for name in _imports_in_functions(module):
            found.setdefault(name, module)
            if name.startswith("forklift_core"):
                todo.append(name)
    return found


def test_everything_the_loop_can_import_is_loaded_before_it_starts():
    code = ("import sys; sys.path.insert(0, 'tools'); import real_autonomy; from forklift_core.live import real_run as r; "
            "r.load_loop_modules(); print('\\n'.join(sys.modules))")
    out = subprocess.run([sys.executable, "-c", code], cwd=REPO, env={**os.environ, "PYTHONPATH": str(SRC)},
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr[-2000:]
    loaded = set(out.stdout.split())
    reached = _reached()
    assert "forklift_core.control.escape" in reached  # the one seen read while driving: the walk does find it
    missing = {k: v for k, v in reached.items() if k not in loaded and k not in ELSEWHERE
               and importlib.util.find_spec(k.split(".")[0]) is not None}  # scipy is optional
    assert missing == {}, "add them to real_run.LOOP_MODULES"


def test_the_preparation_loads_them_before_the_board_is_opened(monkeypatch):
    from forklift_core.live import real_run as rr

    asked = []
    monkeypatch.setattr(rr, "load_loop_modules", lambda: asked.append("loaded"))
    rr.prepare_run(rr.RunPaths(s10a=REPO / "config/real/s10a_hil.yaml"), clock=lambda: 1_000_000_000, epoch=9)
    assert asked == ["loaded"]
