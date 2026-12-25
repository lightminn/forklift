"""The runner's ``--return-start-backoff`` (docs/plans/2026-10-27-return-start-withdraw-extension.md R1, R2): off by
default and in a record from before it, the cap when on, and the planners' keyword passed only when on -- to the mission
plan, the core's planner hook and the loaded preparation."""

import sys
from argparse import Namespace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim/isaac"))

from test_riibotics_isaac_scenes import _runner_args  # noqa: E402

from forklift_core.planning.pallet_mission import RETURN_START_BACKOFF_CAP_M  # noqa: E402


def test_off_by_default_and_the_cap_when_on():
    import run_transport

    assert _runner_args([]).return_start_backoff == "off"
    on = _runner_args(["--return-start-backoff", "on"])
    assert run_transport.return_start_backoff_m_of(on) == RETURN_START_BACKOFF_CAP_M
    assert run_transport.return_start_backoff_kw(on) == {"return_start_backoff_m": RETURN_START_BACKOFF_CAP_M}
    assert run_transport.return_start_backoff_kw(_runner_args([])) == {}
    assert run_transport.return_start_backoff_m_of(Namespace()) == 0.0  # a record from before the option


def test_the_mission_planners_get_it():
    source = (ROOT / "sim/isaac/run_transport.py").read_text()
    assert source.count("**return_start_backoff_kw(args)") == 2  # the first mission plan, the loaded preparation
    assert "return_start_backoff_m=return_start_backoff_m_of(args)" in source  # the core's option
    # the core's own mission plans (observe, its worker job, the blocked replan and its tight retry) add it themselves,
    # as they add the exit prefix: the runner's hook stays a pass-through
    core = (ROOT / "src/forklift_core/mission/core.py").read_text()
    # ... and the known-pallet start's preparation (design 2026-11-19-known-pallet-start), and the C mission's
    # request on the registered C pose (10b-3b)
    assert core.count("**self._mission_backoff_kwargs()") == 6


def test_the_first_mission_plan_records_its_attempts():
    source = (ROOT / "sim/isaac/run_transport.py").read_text()
    first = source[source.index('        state.setdefault("planning_traces", []).append(planning_trace)\n'):][:600]
    assert 'note_trace_backoffs(state, "mission_plan", planning_trace, plans.success)' in first


def test_boxed_is_on_plus_the_boxed_key():
    # docs/plans/2026-11-02-return-start-backoff-boxed.md D1: the same cap, the key only when boxed
    import run_transport

    boxed = _runner_args(["--return-start-backoff", "boxed"])
    assert run_transport.return_start_backoff_m_of(boxed) == RETURN_START_BACKOFF_CAP_M
    assert run_transport.return_start_backoff_kw(boxed) == {"return_start_backoff_m": RETURN_START_BACKOFF_CAP_M,
                                                            "return_start_backoff_boxed": True}
    source = (ROOT / "sim/isaac/run_transport.py").read_text()
    assert 'return_start_backoff_boxed=getattr(args, "return_start_backoff", "off") == "boxed",' in source


def test_the_returns_from_the_withdrawal_end_get_the_backoff_and_nothing_else_does():
    # F2'' plan D1 (Codex implementation review 2 P3): the release replan (sync and worker) and the first live return
    # (sync and worker) take the core's return backoff kwargs -- the boxed key rides in them -- and no other call does;
    # transport plan PR-b 4+0: so does the real truck's stop replan of a return (worker), from the measured pose
    core = (ROOT / "src/forklift_core/mission/core.py").read_text()
    calls = [line.strip() for line in core.splitlines() if "self._return_backoff_kwargs(" in line and "def " not in line]
    # ... and the return looked for while the truck drives (docs/plans/2026-12-25-return-ahead.md)
    assert len(calls) == 6
    ahead = core[core.index("extra_kw=self._return_backoff_kwargs(world))") - 1200:]
    assert "ahead" in ahead[:1200]
    assert sum("extra_kw=self._return_backoff_kwargs(" in c for c in calls) == 3  # three worker requests directly
    stop_ = core[core.index("def _stop_replan_submit"):]
    stop_ = stop_[:stop_.index("    def ", 10)]
    # the stop replan's return takes them too, and a blocked need adds its contact-checked start backoff on top
    # (docs/plans/2026-12-11-real-blocked-escape.md D2)
    assert "backoff_kw_ = self._return_backoff_kwargs(self._stop_world(sc_, left_, long_))" in stop_
    assert "backoff_kw_ = self._blocked_backoff_kwargs(self._stop_world(sc_, left_, long_), backoff_kw_)" in stop_
    assert "extra_kw=backoff_kw_" in stop_
    release = core[core.index('backoff_kw_ = self._return_backoff_kwargs(grid_world(return_scenario))'):]
    release = release[:release.index("def ")]
    assert release.count("**backoff_kw_") == 2  # the release replan and its tight retry
    assert core.count("**backoff_kw_") == 4  # and the first live return's sync plan and its tight retry
