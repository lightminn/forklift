"""The truck-side programs on the packages the Jetson has (truck day 2026-12-22: no scipy there, a standing look fell
back to a plain search, 26-40 s a look with the truck waiting, and nothing here had said so).

- every package a truck-side program can import is one the Jetson has, or is written down below with what happens
  without it (``WITHOUT``);
- those programs and all they are made of import without the rest;
- what runs while the truck waits (a standing look, the insert-depth check, a click's snap) runs there, on the fast
  search, within a count of distances: a count, so a slow computer changes nothing.
"""

from __future__ import annotations

import ast
import importlib.util
import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
# the Jetson has numba (``.[perf]``); a computer with only ``.[dev]`` cannot stand in for it here
needs_numba = pytest.mark.skipif(importlib.util.find_spec("numba") is None, reason="numba (.[perf]) is not installed")
sys.path.insert(0, str(REPO / "tests/fixtures"))

import jetson_env  # noqa: E402

# what the Jetson runs with its .venv: the services' programs (deploy/jetson/), what those start, and the day's tools
PROGRAMS = (
    "tools/console_hub.py", "tools/teleop_bridge.py", "tools/real_autonomy.py", "tools/scan_service.py",
    "tools/goto_drive.py", "tools/live_console_probe.py", "tools/hub_survey.py", "tools/real_survey_build.py",
    "tools/real_survey_register.py", "tools/real_survey_erase.py", "tools/d435i_owner.py", "tools/real_observe.py",
    "tools/real_calibrate.py", "tools/imu_record.py", "tools/scan_check.py", "tools/attended_stop_check.py",
    "tools/hwday/pallet_look.py", "tools/hwday/relook.py", "tools/hwday/insert_run.py", "tools/hwday/drive_run.py",
    "tools/hwday/steer_lift_run.py", "tools/hwday/lift_timed.py", "tools/hwday/permit_install_bench.py",
    "tools/hwday/plan_time_bench.py", "tools/hwday/goto_permit_cost.py", "tools/hwday/runtime_env_check.py",
    "tools/insert_depth_bench.py", "tools/slam_cost_table.py", "tools/h743_link_check.py",
    "tools/capture_d435i_noise.py", "tools/hwday/colour_delay.py", "tools/hwday/gpu_smoke.py",
    "tools/hwday/gpu_wheels_check.py", "tools/hwday/judge.py", "tools/hwday/scan_permit_check.py",
    "tools/hwday/slam_start.py", "tools/hwday/tick_intervals.py", "tools/lidar_timing_bench.py",
    "tools/hwday/ahead.py", "tools/hwday/cycle_times.py", "tools/hwday/deck_jumps.py", "tools/hwday/deck_time.py", "tools/hwday/goto_live_view.py",
    "tools/hwday/goto_search_time.py", "tools/hwday/goto_start_replay.py", "tools/hwday/layer_cost.py",
    "tools/hwday/lift_ratio.py", "tools/hwday/own_cores.py", "tools/hwday/pallet_cam.py", "tools/hwday/pallet_go.py",
    "tools/hwday/pallet_put.py", "tools/hwday/pallet_ready.py", "tools/hwday/pallet_round.py", "tools/hwday/platform_scan.py", "tools/hwday/read_time.py", "tools/hwday/round_table.py",
    "tools/hwday/slam_delay_bench.py", "tools/hwday/steer_creep.py", "tools/hwday/teleop_cycle_summary.py",
    "tools/hwday/turn_radius.py", "tools/hwday/way_search_time.py", "tools/bringup.py", "tools/jetson_load_check.py", "tools/steer_rate_from_records.py",
)

# tools/hwday's that read a day's records on a development computer
AT_THE_DESK = {"tools/hwday/inside_free_4b.py", "tools/hwday/lidar_yaw.py", "tools/hwday/steer_loop.py"}

# (file, package the Jetson was not given): what happens there. A new line belongs here only with what the truck then
# does, and how long it takes if it waits meanwhile
WITHOUT = {
    ("src/forklift_core/survey/standing_match.py", "scipy"): "not asked while numba works; near_numba",
    ("src/forklift_core/localization/insert_depth.py", "scipy"): "near_numba, the same neighbours",
    ("src/forklift_core/live/read_pool.py", "threadpoolctl"): "the BLAS thread count is recorded as unknown",
    ("src/forklift_core/localization/global_match.py", "scipy"): "the same distances by numpy (_wall_distance)",
    ("src/forklift_core/localization/relocalization_samples.py", "scipy"): "NOT_ON_TRUCK",
    ("tools/insert_depth_bench.py", "scipy"): "its version is recorded as missing",
    ("tools/global_match_eval.py", "scipy"): "a check of the simulation's places (tools/f1_place_eval.py)",
}
# the start relocalization (what is built on global_match) stops with ModuleNotFoundError on the Jetson. Nothing on the
# truck starts one; the truck's modules take these two pose helpers from the same file and nothing else. The drive to a
# spot searches the whole map by global_match itself, which works without scipy
# (tests/unit/localization/test_global_match.py::test_without_scipy_the_search_reads_the_same_map)
POSE_HELPERS = {"base_from_rear", "rear_from_base"}
WITHOUT_SCIPY = {("src/forklift_core/survey/goto.py", "global_match")}
RELOCALIZATION = {"global_match", "local_match", "relocalization_samples", "start_reloc", "twin_check", "pose_check"}

# the files the programs load by path and not by import: {file that loads: what it loads}. The check scripts of past
# validations tools/recognition_rejudge.py runs on a development computer are not followed
BY_PATH = {
    "sim/isaac/perception_adapter.py": ("tools/scene_rig.py",),
    "src/forklift_core/live/real_depth.py": ("sim/isaac/pocket_check.py", "sim/isaac/insertion_geometry.py"),
    "src/forklift_core/live/real_run.py": ("sim/isaac/insertion_geometry.py",),
    "src/forklift_core/live/real_site.py": ("tools/slam_bundle_registry.py",),
    "tools/bridge_scan.py": ("sim/isaac/obstacle_layer.py",),
    "tools/bundled_pallet_model.py": ("sim/isaac/insertion_geometry.py",),
    "tools/diagnose_detection.py": ("sim/isaac/perception_adapter.py", "sim/isaac/g2_records.py"),
    "tools/hwday/permit_install_bench.py": ("tools/bridge_scan.py",),
    "tools/recognition_rejudge.py": (),
}

ROOTS = (REPO / "src", REPO / "tools", REPO / "tools/hwday", REPO)


def _find(name: str) -> Path | None:
    for root in ROOTS:
        p = root.joinpath(*name.split("."))
        for c in (p.with_name(p.name + ".py"), p / "__init__.py"):
            if c.exists():
                return c
    return None


def _imports(path: Path):
    """(name, the names taken from it) of every import in the file, inside functions too."""
    for n in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(n, ast.Import):
            for a in n.names:
                yield a.name, ()
        elif isinstance(n, ast.ImportFrom):
            module = n.module or ""
            if n.level:
                base = path.parent
                for _ in range(n.level - 1):
                    base = base.parent
                root = REPO / "src" if REPO / "src" in path.parents else REPO
                module = ".".join([*base.relative_to(root).parts, *([module] if module else [])])
            yield module, tuple(a.name for a in n.names)


def _reached(programs) -> tuple:
    """(files, {(file, package not ours): }) every import from the programs on, wherever it is written."""
    files, outside, todo = set(), set(), [REPO / p for p in programs]
    ours = {p.name for r in ROOTS for p in r.iterdir() if p.is_dir()} - {"docs"}
    while todo:
        path = todo.pop()
        if path in files:
            continue
        files.add(path)
        todo += [REPO / f for f in BY_PATH.get(str(path.relative_to(REPO)), ())]
        for module, names in _imports(path):
            top = module.partition(".")[0]
            here = [f for f in (_find(module), *(_find(f"{module}.{n}") for n in names)) if f is not None]
            if here:
                todo += here
            elif top not in sys.stdlib_module_names and top not in ours:
                outside.add((str(path.relative_to(REPO)), top))
    return files, outside


@pytest.fixture(scope="module")
def reached():
    return _reached(PROGRAMS)


def test_the_setup_scripts_give_the_jetson_one_set_of_packages():
    assert len({jetson_env.installed_extras(s) for s in jetson_env.SETUP}) == 1
    have = jetson_env.distributions()
    assert {"numpy", "pyyaml", "websockets", "pillow", "numba"} <= have
    assert not {"scipy", "opencv-python", "matplotlib", "mujoco", "pytest"} & have
    for package, script in jetson_env.APART.items():
        assert package in (REPO / script).read_text().lower(), script


def test_every_program_a_service_starts_is_checked_here():
    named = set()
    for script in sorted((REPO / "deploy/jetson").glob("*.sh")):
        named |= set(re.findall(r"tools/[a-z0-9_/]+\.py", script.read_text()))
    assert named and named <= set(PROGRAMS), sorted(named - set(PROGRAMS))


def test_every_program_the_days_scripts_run_there_is_checked_here():
    """Those the truck day's scripts start with the Jetson's Python -- its ``.venv``, or a script's variable for it."""
    named = set()
    for script in sorted((REPO / "tools/hwday").glob("*.sh")):
        for line in script.read_text(encoding="utf-8").splitlines():
            if not line.lstrip().startswith("#") and 'cd "$HW_REPO"' not in line:  # that one is the laptop's own
                named |= set(re.findall(r'(?:venv/bin/python|"\$(?:A_)?PY")(?: -u)? (tools/[a-z0-9_/]+\.py)', line))
    assert len(named) > 10 and named <= set(PROGRAMS), sorted(named - set(PROGRAMS))


def test_every_program_of_the_truck_day_is_checked_here(reached):
    """All of tools/hwday, however it is started: the page and the rounds start some, a person types the others (2026-12-29: 22
    of them were followed by nothing here)."""
    all_ = {str(p.relative_to(REPO)) for p in (REPO / "tools/hwday").glob("*.py")}
    assert all_ - {str(p.relative_to(REPO)) for p in reached[0]} == AT_THE_DESK


def test_a_package_the_jetson_lacks_is_written_down_with_what_happens(reached):
    given = {"numpy", "yaml", "websockets", "PIL", "numba"} | set(jetson_env.APART)
    asked = {(f, p) for f, p in reached[1] if p not in given}
    assert asked == set(WITHOUT), (
        f"new: {sorted(asked - set(WITHOUT))}, gone: {sorted(set(WITHOUT) - asked)} -- the Jetson does not have "
        "these: say in WITHOUT what the truck does without them")


def test_a_file_loaded_by_its_path_is_followed_too(reached):
    """The teleop bridge loads the obstacle layer so: an import there is the truck's as well."""
    loads = {str(p.relative_to(REPO)) for p in reached[0]
             if any(isinstance(n, ast.Attribute) and n.attr == "spec_from_file_location"
                    for n in ast.walk(ast.parse(p.read_text(encoding="utf-8"))))}
    assert loads == set(BY_PATH), "say in BY_PATH which files it loads"
    for loader, files in BY_PATH.items():
        for f in files:
            assert Path(f).stem in (REPO / loader).read_text(encoding="utf-8"), (loader, f)


def _relocalizing(path) -> set:
    """The names ``path`` takes of the start relocalization, but for the two pose helpers."""
    return {name for module, names in _imports(path) for name in (names or (module.rpartition(".")[2],))
            if name in RELOCALIZATION
            or module.rpartition(".")[2] in RELOCALIZATION and not (
                module.endswith(".start_reloc") and name in POSE_HELPERS)}


@pytest.mark.parametrize("line,found", [
    ("from forklift_core.localization.start_reloc import base_from_rear, rear_from_base", set()),
    ("from forklift_core.localization import start_reloc", {"start_reloc"}),
    ("import forklift_core.localization.start_reloc as r", {"start_reloc"}),
    ("from forklift_core.localization.start_reloc import StartRelocalizer", {"StartRelocalizer"}),
    ("from forklift_core.localization import scan_match, global_match", {"global_match"}),
])
def test_a_relocalization_is_seen_however_it_is_imported(tmp_path, line, found):
    p = tmp_path / "m.py"
    p.write_text(f"def f():\n    {line}\n")
    assert _relocalizing(p) == found


def test_the_truck_starts_no_relocalization(reached):
    """It asks for scipy outright: on the Jetson its first map would end it."""
    package = REPO / "src/forklift_core/localization"
    simulation = {REPO / "tools/global_match_eval.py", REPO / "tools/f1_place_eval.py"}
    taken = {(str(path.relative_to(REPO)), name)
             for path in reached[0] if path.parent != package and path not in simulation
             for name in _relocalizing(path)}
    assert taken == WITHOUT_SCIPY, f"{sorted(taken ^ WITHOUT_SCIPY)}: needs a distance transform the Jetson has"


def test_the_compiled_kernels_ask_numba_for_nothing_of_scipys():
    """numba hands ``@`` and ``np.linalg`` to scipy's BLAS: such a kernel compiles here and not on the Jetson."""
    files = sorted((REPO / "src").rglob("*_numba.py"))
    assert len(files) >= 4
    for path in files:
        for fn in ast.walk(ast.parse(path.read_text())):
            if not (isinstance(fn, ast.FunctionDef) and any("njit" in ast.dump(d) for d in fn.decorator_list)):
                continue
            for n in ast.walk(fn):
                bad = (isinstance(n, ast.BinOp) and isinstance(n.op, ast.MatMult)
                       or isinstance(n, ast.Attribute) and n.attr in ("linalg", "dot", "vdot"))
                assert not bad, f"{path.name}:{getattr(n, 'lineno', '?')} {fn.name}"


@needs_numba
def test_the_programs_and_all_they_are_made_of_import_on_the_jetson(reached):
    """Each module the programs reach, in one process: an import at a module's top is one the Jetson can serve."""
    apart = {REPO / f for f, p in reached[1] if p in jetson_env.APART}  # inside functions, or the import below says so
    assert apart
    names, by_path = [], []
    for path in sorted(reached[0]):
        rel = path.relative_to(REPO)
        parts = rel.with_suffix("").parts
        if parts[0] == "src":
            names.append(".".join(p for p in parts[1:] if p != "__init__"))
        elif parts[0] == "tools" and len(parts) == 2 or parts[:2] == ("tools", "hwday"):
            names.append(parts[-1])
        elif parts[:2] == ("sim", "isaac"):
            by_path.append(str(path))
    assert len(names) > 100 and any(p.endswith("obstacle_layer.py") for p in by_path)
    out = jetson_env.run(
        "import importlib.util\n"
        "bad = []\n"
        "def load(path):\n"
        "    name = os.path.basename(path)[:-3]\n"
        "    spec = importlib.util.spec_from_file_location(name, path)\n"
        "    sys.modules[name] = module = importlib.util.module_from_spec(spec)\n"
        "    spec.loader.exec_module(module)\n"
        f"for path in {by_path!r}:\n"
        "    try:\n        load(path)\n"
        "    except Exception as exc:\n        bad.append(f'{path}: {type(exc).__name__}: {exc}')\n"
        f"for name in {names!r}:\n"
        "    try:\n        importlib.import_module(name)\n"
        "    except Exception as exc:\n        bad.append(f'{name}: {type(exc).__name__}: {exc}')\n"
        "assert not bad, bad\n"
        "for name in ('scipy', 'cv2', 'matplotlib', 'pyrealsense2'):\n"
        "    assert importlib.util.find_spec(name) is None and name not in sys.modules, name\n"
        "print(len(sys.modules))")
    assert int(out.split()[-1]) > 200


# ---- what runs while the truck waits ------------------------------------------------------------------------------

COUNT = '''
import json, math, time
import numpy as np
from forklift_core.localization import insert_depth, scan_match
from forklift_core.survey import standing_match

pairs = [0]
def counted(fn, live):
    """The distances the plain searches compute: each point asked about against each of the reference."""
    def call(reference, *a, **k):
        pairs[0] += len(reference) * (len(a[0]) if live else len(reference))
        return fn(reference, *a, **k)
    return call
near, normals = counted(scan_match._nearest, True), counted(scan_match._normals, False)
scan_match._nearest = near
for module in (scan_match, insert_depth, standing_match):
    module._normals = normals
'''

LOOK = COUNT + '''
from forklift_core.planning.geometry import Footprint
R = 0.05
def wall(x0, y0, x1, y1):
    n = int(round(math.hypot(x1 - x0, y1 - y0) / R))
    return np.column_stack((np.linspace(x0, x1, n), np.linspace(y0, y1, n)))
# a room of the size of the first real drives' map (2026-12-22: 3,306 wall cells), three points a step of wall
outline = [(-8, -5, 9, -5), (9, -5, 9, 6), (9, 6, -8, 6), (-8, 6, -8, -5), (2, 2, 4, 2), (4, 2, 4, 4.5), (4, 4.5, 2, 4.5),
           (2, 4.5, 2, 2), (-4, -5, -4, -2), (-4, -2, -6, -2), (6, -5, 6, -3), (6, -3, 9, -3)]
segments = [np.array(s, float) for s in outline]
walls = np.concatenate([wall(*s) + off for s in segments for off in ((0, 0), (0.01, 0.01), (-0.01, -0.01))])
def scan(pose, beams=1600):
    a = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    best = np.full(beams, np.inf)
    d = np.column_stack((np.cos(a + pose[2]), np.sin(a + pose[2])))
    for x0, y0, x1, y1 in segments:
        ex, ey = x1 - x0, y1 - y0
        den = d[:, 0] * ey - d[:, 1] * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((x0 - pose[0]) * ey - (y0 - pose[1]) * ex) / den
            u = ((x0 - pose[0]) * d[:, 1] - (y0 - pose[1]) * d[:, 0]) / den
        best = np.where((t > 0) & (u >= 0) & (u <= 1) & (t < best), t, best)
    return best, float(a[0]), float(a[1] - a[0])
cfg = standing_match.StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80)
m = standing_match.StandingMatcher(Footprint(1.29, 0.17, 0.36), (0.0, 0.0, 0.0), cfg)
m.preset(walls)
m.fit()
truth = (0.5, 0.3, 0.2)
res = m.look((0.53, 0.27, 0.21), [scan(truth) for _ in range(3)], 1.0, commit=False)
off = math.hypot(res.rear[0] - truth[0], res.rear[1] - truth[1])
print(json.dumps({"walls": len(m.reference), "points": res.stats["points"], "status": res.status, "off_m": off,
                  "search": m.search, "pairs": pairs[0]}))
'''

# one pass of a look's points over the map's walls is about 3 million distances; the look of 2026-12-22 made hundreds
# of such passes. What the plain search may still do while the truck stands
MAX_PAIRS = 5_000_000


@needs_numba
def test_a_standing_look_does_not_search_plainly_on_the_jetson():
    r = json.loads(jetson_env.run(LOOK).splitlines()[-1])
    assert r["walls"] > 2500 and r["points"] > 700  # the size it happened at
    assert r["status"] == "accepted" and r["off_m"] < 0.05
    assert r["pairs"] <= MAX_PAIRS and r["search"] == "numba"


def test_the_count_would_have_caught_the_look_of_2026_12_22():
    """Without numba either, the search is that day's: the same look, far over the count, and it says ``brute``."""
    r = json.loads(jetson_env.run(LOOK, without=("numba", "llvmlite")).splitlines()[-1])
    assert r["search"] == "brute" and r["pairs"] > 20 * MAX_PAIRS and r["status"] == "accepted"


@needs_numba
def test_a_numba_that_does_not_compile_is_not_called_fast():
    """With its JIT off numba runs the kernels as plain Python loops, slower than the brute force and uncounted (Codex
    review)."""
    out = jetson_env.run(
        "from forklift_core.localization import insert_depth\nfrom forklift_core.survey import standing_match\n"
        "print(standing_match.prepare(), insert_depth.search_name())", env={"NUMBA_DISABLE_JIT": "1"})
    assert out.split() == ["brute", "brute"]


@pytest.mark.parametrize("search,broken,rc,said", [
    ("numba", False, 0, "READY"), ("brute", False, 3, "SLOW: standing look, insert-depth check"),
    ("numba", True, 1, "BROKEN"), ("brute", True, 1, "BROKEN")])
def test_the_check_tells_slow_from_broken(monkeypatch, capsys, search, broken, rc, said):
    """Kernels that raise as they compile end a run's preparation: that is no matter of speed (Codex review)."""
    sys.path.insert(0, str(REPO / "tools/hwday"))
    try:
        import runtime_env_check as check
    finally:
        sys.path.pop(0)
    from forklift_core import kernels
    from forklift_core.live import insert_depth_real

    def warm_up():
        if broken:
            raise RuntimeError("no compile")
        return 0.0

    monkeypatch.setattr(kernels, "warm_up", warm_up)
    monkeypatch.setattr(kernels, "prefer_fast", lambda: "numba")
    monkeypatch.setattr(kernels, "recorded", lambda name: "numba")
    monkeypatch.setattr(kernels, "route_search", lambda: "compiled")
    monkeypatch.setattr(insert_depth_real, "warm", lambda: {"search": search, "s": 0.0})
    monkeypatch.setattr(check, "look_seconds", lambda: (search, 0.0, 0.0))
    monkeypatch.setattr(check, "versions", dict)
    assert check.main() == rc and capsys.readouterr().out.splitlines()[-1].startswith(said)


def test_the_check_compiles_the_route_search(monkeypatch, capsys):
    """jetson_sync.sh runs it after each copy: else the truck's first start compiles (lead 2026-12-25)."""
    pytest.importorskip("numba")
    sys.path.insert(0, str(REPO / "tools/hwday"))
    try:
        import runtime_env_check as check
    finally:
        sys.path.pop(0)
    from forklift_core import kernels

    before = kernels.mode()
    monkeypatch.setattr(check, "look_seconds", lambda: ("numba", 0.0, 0.0))
    try:
        check.main()
    finally:
        kernels.set_mode(before)
    assert "route search compiled" in capsys.readouterr().out


@pytest.mark.parametrize("rc,said,failed", [(0, "OK", 0), (3, "WARN", 0), (1, "FAIL", 1)])
def test_slow_searches_warn_and_do_not_fail_the_setup(tmp_path, rc, said, failed):
    """Slow is a warning, by the user's standing rule (Codex review); a check that cannot run is a failed part."""
    lib = (REPO / "tools/hwday/jetson_lib.sh").read_text()
    out = subprocess.run(["bash", "-c", "set -euo pipefail\nfails=()\nsay() { echo \"$*\"; }\n"
                          f"log={tmp_path / 'log'}\njssh() {{ return {rc}; }}\n" + lib[lib.index("jspeed() {"):].split("\n}\n")[0]
                          + "\n}\njspeed\necho ${#fails[@]}"], capture_output=True, text=True)
    lines = out.stdout.splitlines()
    assert out.returncode == 0 and lines[0].startswith(said) and lines[-1] == str(failed), out
    for script in jetson_env.SETUP:
        assert "\njspeed\n" in (REPO / script).read_text(), script


INSERT = COUNT + '''
import insert_depth_bench as b
from pathlib import Path
fixture = Path("tests/fixtures/insert_depth/b2a_s3_s40.npz")
z = np.load(fixture)
expected = json.loads(b.reference_path(fixture).read_text())["draws"]
for seed in (0, 1):
    p0, end, odom = b.draw(z, seed)
    got = insert_depth.measure_insertion(p0, end, odom, time_limit_s=600.0)
    want = expected[seed]
    assert (got.verdict, got.reason) == (want["verdict"], want["reason"]), (seed, got)
    assert abs(got.matched_m - want["matched_m"]) < 1e-6, (got.matched_m, want)
print(insert_depth.search_name(), pairs[0])
'''


@needs_numba
def test_the_insert_check_does_not_search_plainly_on_the_jetson():
    """8-12 s a check there (compute cost, 2026-12-22), against the 0.2 s it was built at with scipy's tree -- and the
    reference's draws were made with that tree."""
    search, pairs = jetson_env.run(INSERT).split()[-2:]
    assert search == "numba" and int(pairs) <= MAX_PAIRS


@needs_numba
def test_the_insert_checks_worker_gets_ready_on_the_jetson():
    """Its warm-up asked for scipy by name: on the Jetson every ``observe`` run had the check off from the start."""
    out = json.loads(jetson_env.run(
        "import json\nfrom forklift_core.live import insert_depth_real as r\nprint(json.dumps(r.warm()))"))
    assert out["search"] == "numba" and out["scipy"] is None and out["s"] > 0


def test_a_click_makes_the_maps_table_once_however_many_spots_it_tries(monkeypatch):
    """A click on a wall tries rings of spots round it; each made the map's distance table again (0.1 s on the
    Jetson)."""
    import math

    import numpy as np

    from forklift_core.planning.geometry import Footprint
    from forklift_core.planning.grid_collision import OccupancyGrid
    from forklift_core.planning.hybrid_astar import PlannerConfig
    from forklift_core.survey import goto

    data = np.zeros((160, 200), np.int8)
    data[:4], data[-4:], data[:, :4], data[:, -4:] = 100, 100, 100, 100
    dmap = goto.DriveMap(data, (0.0, 0.0, 0.0), 0.05, (0.0, 10.0, 0.0, 8.0), "m")
    made = []
    real = OccupancyGrid.__post_init__
    monkeypatch.setattr(OccupancyGrid, "__post_init__", lambda self: (made.append(1), real(self))[1])
    planner = PlannerConfig(curvature_limit_inv_m=0.3, clearance_m=0.10, max_expansions=20000, primitive_length_m=0.5,
                            obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")
    s = goto.snap_goal(dmap, Footprint(1.29, 0.17, 0.36), planner, (3.0, 4.0, 0.0), (6.0, 7.9), None, budget_s=60.0)
    assert s.pose is not None and s.reason == "moved" and math.hypot(s.pose[0] - 6.0, s.pose[1] - 7.9) < 1.5
    assert len(made) == 1


@pytest.mark.parametrize("without,expected", [pytest.param((), "numba", marks=needs_numba),
                                              (("numba", "llvmlite"), "numpy")])
def test_the_goto_client_and_the_explorers_process_take_the_fast_kernels(without, expected):
    out = jetson_env.run(
        "import argparse, os\n"
        "import goto_drive, teleop_site_map\n"
        "from forklift_core import kernels\n"
        "from forklift_core.survey import decide_apart\n"
        "assert kernels.mode() == 'reference'\n"
        "class Conn:\n"
        "    def send(self, m): pass\n"
        "    def recv(self): raise EOFError\n"
        "decide_apart._serve(Conn())\n"
        "print(kernels.mode())\n"
        "kernels.set_mode('reference')\n"
        "def stop(*a): raise SystemExit(7)\n"
        "goto_drive.load_drive_map = stop\n"
        "os.environ[goto_drive.TOKEN_ENV] = 't'\n"
        "try:\n    goto_drive.main(['--port', '1', '--drive-map', 'x', '--report', 'y'])\n"
        "except SystemExit as exc:\n    assert exc.code == 7\n"
        "print(kernels.mode())", without=without, env={"FORKLIFT_KERNELS": "auto"})
    assert out.split()[-2:] == [expected, expected]
