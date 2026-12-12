"""PR-2a of the real play compensation: the run's assembly reads the entry the vehicle file carries -- the outline
margin check of D1 (Codex plan review 6 P1) refuses a too large error bound, and a run that passes records the entry."""

import dataclasses
import sys
from pathlib import Path

import pytest

from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import AssemblyRefused
from forklift_core.plant.kinematics import RealKinematics

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plant"))
from test_real_run import HIL_FLAGS, FreshMcu, HilFake, InlineJobs, RealChannels, SyncWorker, base_prep, real_host  # noqa: E402,F401
from test_real_play import entry  # noqa: E402


def _with_play(prep, e):
    vehicle = dataclasses.replace(prep.vehicle, steering_control={**prep.vehicle.steering_control,
                                                                  "play_compensation": e})
    return dataclasses.replace(prep, vehicle=vehicle, kin=RealKinematics(vehicle), channels=RealChannels(),
                               jobs=InlineJobs())


def _assemble(prep):
    host = real_host(rr.RUN_HOST_CFG, client=rr.Client.HIL)
    events = []
    sources = rr.make_hil_sources(prep, host, HilFake(FreshMcu(flags=HIL_FLAGS)))
    run = rr.assemble_run(prep, sources, events=events.append, layer_worker=SyncWorker())
    return run, events


def _entry(e_up, e_down):
    return entry(evidence={**entry()["evidence"], "e_up_rad": e_up, "e_down_rad": e_down})


def test_without_an_entry_nothing_is_recorded(base_prep):
    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs())
    assert prep.kin.play is None
    _, events = _assemble(prep)
    assert not [e for e in events if e.get("t") == "play_compensation"]


def test_a_small_error_bound_assembles_and_records_the_entry(base_prep):
    prep = _with_play(base_prep, _entry(0.005, 0.006))
    run, events = _assemble(prep)
    rows = [e for e in events if e.get("t") == "play_compensation"]
    assert len(rows) == 1 and rows[0]["half_up_rad"] == pytest.approx(0.040) and rows[0]["active"] is False
    assert run.loop.kin.play is prep.kin.play


def test_a_large_error_bound_is_refused_by_the_outline_margin(base_prep):
    prep = _with_play(base_prep, _entry(0.005, 0.030))
    with pytest.raises(AssemblyRefused) as err:
        _assemble(prep)
    assert any(r.startswith("play_compensation_outline:") for r in err.value.reasons)
