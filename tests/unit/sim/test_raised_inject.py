"""The test-only raised-job failure injections (--raised-inject; A2b-2 Codex r2 P2-3, lead approval 2026-12-04): each
one changes a value outside the recorded port it follows, so a replay of the record with the record's arguments takes
the same branch; off, nothing changes (sim/isaac/raised_job.py, Isaac-free)."""

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim/isaac"))
sys.path.insert(0, str(ROOT))

import raised_job as RJ  # noqa: E402


def test_the_injection_kinds_are_the_six_approved():
    assert RJ.RAISED_INJECTS == ("pick_obstacle", "drop_obstacle", "far_tilt", "near_tilt", "loaded_core",
                                 "loaded_runner", "contacts_unreadable")


@pytest.mark.parametrize("inject, raised, perception, why", [
    (None, False, False, None),
    ("pick_obstacle", False, True, "raised"),
    ("loaded_runner", True, False, None),
    ("far_tilt", True, False, "perception"),
    ("near_tilt", True, False, "perception"),
    ("near_tilt", True, True, None),
])
def test_an_injection_needs_a_raised_job_and_the_tilt_kinds_need_perception(inject, raised, perception, why):
    got = RJ.inject_refusal(inject, raised=raised, perception=perception)
    if why is None:
        assert got is None
    else:
        assert got is not None and why in got


def _hit(path, top, static=True):
    return {"path": path, "rigid_body": "" if static else path, "static": static, "top_z_m": top, "rest_offset_m": 0.0}


@pytest.mark.parametrize("which, surface_m", [("pick", 0.13), ("drop", 0.0)])
def test_the_obstacle_injection_adds_one_static_blocker_on_its_own_check_only(which, surface_m):
    # the query box reaches 0.05 m below the surface: the floor only on a floor surface
    hits = ([_hit("/World/Ground", 0.0)] if surface_m == 0.0 else []) + [_hit(f"{RJ.SUPPORT_ROOT}/conveyor/top",
                                                                              surface_m)]
    n_ = len(hits)
    other = "drop" if which == "pick" else "pick"
    assert RJ.inject_hits(hits, None, which, surface_m) is hits
    assert RJ.inject_hits(hits, f"{other}_obstacle", which, surface_m) is hits
    got = RJ.inject_hits(hits, f"{which}_obstacle", which, surface_m)
    assert got[:n_] == hits and len(got) == n_ + 1 and len(hits) == n_  # the port's list itself is left alone
    assert got[-1]["path"] == RJ.INJECT_OBSTACLE_PATH and got[-1]["injected"] == f"{which}_obstacle"
    support = None if surface_m == 0.0 else f"{RJ.SUPPORT_ROOT}/conveyor"
    assert RJ.overlap_blockers(hits, surface_is_floor=surface_m == 0.0, support=support) == []
    assert RJ.overlap_blockers(got, surface_is_floor=surface_m == 0.0, support=support) == [RJ.INJECT_OBSTACLE_PATH]


def _window(max_deg=0.01):
    w = {"max_tilt_rad": math.radians(max_deg), "samples": [[1, 0.0, 0.0]], "ticks": [1, 1], "tick": 1}
    w["exceeded"] = RJ.tilt_exceeds(w)
    return w


@pytest.mark.parametrize("kind", ["far", "near"])
def test_the_tilt_injection_marks_the_first_window_of_its_kind_exceeded_once(kind):
    fired = []
    w = _window()
    assert RJ.inject_tilt(w, None, kind, fired) is w and fired == []
    other = "near" if kind == "far" else "far"
    assert RJ.inject_tilt(w, f"{other}_tilt", kind, fired) is w and fired == []
    got = RJ.inject_tilt(w, f"{kind}_tilt", kind, fired)
    assert got["exceeded"] is True and got["injected"] == f"{kind}_tilt" and w["exceeded"] is False
    assert got["max_tilt_rad"] == w["max_tilt_rad"]  # the measured window is kept; only the verdict is forced
    assert fired == [f"{kind}_tilt"]
    assert RJ.inject_tilt(w, f"{kind}_tilt", kind, fired) is w  # once


def test_the_loaded_core_injection_reads_the_pallet_at_the_pick_surface_during_the_lift_only():
    assert RJ.inject_pallet_z(0.31, None, "lift", 0.13) == 0.31
    assert RJ.inject_pallet_z(0.31, "loaded_runner", "lift", 0.13) == 0.31
    assert RJ.inject_pallet_z(0.31, "loaded_core", "extract", 0.13) == 0.31
    assert RJ.inject_pallet_z(0.31, "loaded_core", "lift", 0.13) == 0.13


def test_the_contact_injection_reads_the_first_transport_step_unreadable_once():
    fired, pairs = [], [("a", "b")]
    assert RJ.inject_contacts(pairs, None, "transport", fired) is pairs
    assert RJ.inject_contacts(pairs, "contacts_unreadable", "lift", fired) is pairs and fired == []
    assert RJ.inject_contacts(pairs, "contacts_unreadable", "transport", fired) is None
    assert fired == ["contacts_unreadable"]
    assert RJ.inject_contacts(pairs, "contacts_unreadable", "transport", fired) is pairs
    record = {"pairs": [], "unreadable_steps": 0}
    RJ.note_support_contacts(record, None, tick=5, t=0.1, phase="transport")
    assert RJ.contact_verdict(record) == "contacts_unreadable"


def test_the_runner_injects_outside_the_recorded_ports_and_leaves_the_off_path_as_it_was():
    src = (ROOT / "sim/isaac/run_transport.py").read_text()
    # the overlap: after the port's hits, before the blockers are judged
    port_ = src.index("hits_ = support_overlap_hits(box_)")
    inj_ = src.index("hits_ = raised_overlap_job_.inject_hits(hits_, args.raised_inject, which_, surface_)")
    assert port_ < inj_ < src.index("blockers_ = raised_overlap_job_.overlap_blockers(", port_)
    # the tilt windows: after the port, each capture by its kind
    read_ = src[src.index("    def raised_tilt_read(kind_):"):]
    read_ = read_[:read_.index("\n\n")]
    assert read_.index("raised_tilt_port()") < read_.index("raised_job_.inject_tilt(")
    assert 'window_ = raised_tilt_read("far")' in src and 'raised_tilt_window=lambda: raised_tilt_read("near")' in src
    # the lift verdict's pallet height: the truth lambda itself unless loaded_core
    assert ('pallet_z=((lambda: ppos[2]) if getattr(args, "raised_inject", None) != "loaded_core"\n'
            "                      else raised_inject_pallet_z)") in src
    # the runner's own end at the first transport tick
    assert 'require(False, "raised_inject:loaded_runner")' in src
    # the contact report: inside the physics step, its record reaching a replay through the step watch
    read_ = src.index('raised_io_["pairs"] = raised_job_.read_contacts()')
    assert read_ < src.index("raised_job_.inject_contacts(") < src.index("raised_job_.note_support_contacts(", read_)
    assert '*(("raised_inject",) if getattr(args, "raised_inject", None) else ())' in src
    # the end record names it in drive() before the boundary's end state, and the result
    drive_end_ = src.index("raised_job_.end_boundary(core, plant, state, lambda: world.current_time - initial_time")
    named_ = src.index('state["raised_end"]["inject"] = state["raised_inject"]["name"]')
    assert drive_end_ < named_ < src.index("close_boundary_record(", drive_end_)
    assert '{"raised_inject": {"name": args.raised_inject, "fired": []}}' in src
