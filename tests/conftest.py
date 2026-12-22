"""Path-loaded synthetic scenes shared by unit and standalone integration runs."""

import importlib.util
from pathlib import Path

import pytest

_SPEC = importlib.util.spec_from_file_location(
    "synthetic_scene", Path(__file__).parent / "fixtures" / "synthetic_scene.py"
)
_SCENE = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_SCENE)


@pytest.fixture
def pallet_scene():
    return _SCENE.make_pallet_scene


@pytest.fixture
def opening_ray_fractions():
    return _SCENE.opening_ray_fractions


_PALLET_SPEC = importlib.util.spec_from_file_location(
    "pallet_urdf_fixture", Path(__file__).parent / "unit" / "pallet_urdf_fixture.py"
)
_PALLET = importlib.util.module_from_spec(_PALLET_SPEC)
_PALLET_SPEC.loader.exec_module(_PALLET)


@pytest.fixture
def synthetic_pallet_urdf(tmp_path):
    def write(**kwargs):
        return _PALLET.write_pallet_urdf(tmp_path / "pallet.urdf", **kwargs)

    return write


@pytest.fixture
def full_t11_pallet_urdf(tmp_path):
    def write(**kwargs):
        return _PALLET.write_full_t11_pallet_urdf(tmp_path / "full_t11.urdf", **kwargs)

    return write


# --- the teleop end-to-end harness's evidence (tests/integration/test_teleop_bridge.py Run.to_ready) ----------------
# Here, in the root conftest, so the xdist controller loads it whatever the run's arguments are (with "tests" a conftest
# under tests/integration is only loaded by the workers, and the summary never printed: ws1 2026-11-16). Workers append
# one JSON line per to_ready to the file named in the environment; the summary prints them into the run's log.
_LOOP_ENV = "FORKLIFT_LOOP_EVIDENCE"


# Real time (lead/user 2026-11-16): a test whose fixtures start the firmware core's MCU model (the ``mcu_model``
# fixture, directly or through a bench, a run or the bridge harness) drives it as a live peer over a pty on the wall
# clock -- STATE ages, link deadlines, the bridge's 20 ms loop -- and fails when xdist workers starve the process. Those
# are marked ``realtime`` here, by fixture and not by file, so the synthetic and fake-clock tests beside them stay in the
# parallel stage; the ws1 wrapper runs ``-m realtime`` alone after it.
REALTIME_FIXTURES = frozenset({"mcu_model"})


def pytest_collection_modifyitems(config, items):
    for item in items:
        if REALTIME_FIXTURES.intersection(getattr(item, "fixturenames", ())):
            item.add_marker(pytest.mark.realtime)
    # ``slow``: whole runs of minutes each, hours in all. They run when the command names their file and no other marker
    # is asked for (-m slow asks for them too); the full run's realtime stage, which names every file, says -m realtime
    asked = config.option.markexpr
    named = {Path(str(arg).split("::")[0]).name for arg in config.args}
    wanted = "slow" in asked and "not slow" not in asked
    left = [i for i in items if i.get_closest_marker("slow") and not wanted and (asked or i.path.name not in named)]
    if left:
        config.hook.pytest_deselected(items=left)
        items[:] = [i for i in items if i not in left]
        _tell_left_out(left)


def _tell_left_out(left):
    """One line of the run's evidence for each file with slow tests left out; a worker's is every worker's."""
    import json
    import os
    from collections import Counter

    if os.environ.get(_LOOP_ENV):
        with open(os.environ[_LOOP_ENV], "a", encoding="utf-8") as f:
            for path, n in sorted(Counter(i.nodeid.split("::")[0] for i in left).items()):
                f.write(json.dumps({"slow_not_run": n, "ask_for_them": f"pytest {path}"}) + "\n")


def pytest_configure(config):
    import os
    import tempfile

    if _LOOP_ENV not in os.environ and not hasattr(config, "workerinput"):  # the controller; workers inherit it
        fd, path = tempfile.mkstemp(prefix="forklift_loop_evidence_", suffix=".jsonl")
        os.close(fd)
        os.environ[_LOOP_ENV] = path


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    """A failed test's run record is kept where the ws1 wrapper says (rt_evidence.keep_failed)."""
    import os

    outcome = yield
    report, tmp = outcome.get_result(), getattr(item, "funcargs", {}).get("tmp_path")
    if not report.failed or tmp is None or not os.environ.get("FORKLIFT_KEEP_RECORDS"):
        return
    import sys

    sys.path.insert(0, str(Path(__file__).parent / "integration"))
    try:
        import rt_evidence

        kept = rt_evidence.keep_failed(item.name, Path(tmp))
    except Exception as err:  # noqa: BLE001 -- a help for the diagnosis, never the test's verdict
        kept = [f"not kept: {type(err).__name__}: {err}"]
    finally:
        sys.path.pop(0)
    if kept:
        report.sections.append(("kept run record", "\n".join(kept)))


def pytest_terminal_summary(terminalreporter, exitstatus, config):
    import os

    path = os.environ.get(_LOOP_ENV)
    if not path or hasattr(config, "workerinput") or not Path(path).exists():
        return
    lines = [x for x in Path(path).read_text(encoding="utf-8").splitlines() if x.strip()]
    slow = [x for x in dict.fromkeys(lines) if x.startswith('{"slow_not_run"')]
    if slow:
        terminalreporter.section("slow tests NOT run (each file's docstring has its parts)")
        for line in slow:
            terminalreporter.write_line("SLOW_NOT_RUN " + line)
    lines = [x for x in lines if x not in slow]
    if lines:
        terminalreporter.section("realtime harness evidence (teleop to_ready; retries, runs' ends, tests/integration/rt_evidence.py)")
        for line in lines:
            terminalreporter.write_line("LOOP_EVIDENCE " + line)


@pytest.fixture(autouse=True)
def _d435i_lock_dir(tmp_path_factory, monkeypatch):
    """Every test's D435i device lock under a private directory (sensors/device_lock.py): a fake SDK still takes the
    real lock, never the host's ``/run/user`` one, and a Slurm job without ``/run/user/<uid>`` is no different."""
    import os

    from forklift_core.sensors import device_lock

    root = tmp_path_factory.mktemp("run_user")
    (root / str(os.getuid())).mkdir()
    monkeypatch.setattr(device_lock, "RUN_USER_ROOT", str(root))
    monkeypatch.setattr(device_lock, "in_container", lambda: False)
