"""The raised-drop operating run with the stand where ws1 30116 had it, (4.0, -1.5, -90 deg): the second pick's approach
backs up about 2.5 m and turns on a cusp before its alignment straight, where 30116 stopped 4.3 cm / 3.3 deg out and the
mission ended (docs/plans/2026-12-18-approach-stop-replan.md). Both carries must complete. An approach replan is
evidenced only by a ``stop_replans`` row of the approach with ``status == "success"`` in a mission result, printed
with each run: a run whose cusps are met needs none. A file of its own: the realtime shards are dealt by file. CPU: 4
CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_real_run_operating_raised_drop as raised  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401 -- the module's fixture
from test_real_run_operating import _events  # noqa: E402

STAND_30116 = [4.0, -1.5, -math.pi / 2]


def test_the_stand_of_ws1_30116_is_carried_onto_and_off_with_its_approach_replanned_if_it_stops(
        mcu_model, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(raised, "STAND", STAND_30116)
    rows = []
    real_events = raised._events

    def keep(rs, kind):  # the run's rows, kept for the replan evidence below
        rows[:] = list(rs)
        return real_events(rs, kind)

    monkeypatch.setattr(raised, "_events", keep)
    raised.test_a_pallet_goes_onto_a_stand_and_back_to_the_floor(mcu_model, tmp_path)
    results = [r for r in rows if r.get("t") == "mission_result"] or _events(rows, "end")[-1].get("results") or []
    taken = [[x for x in (r.get("stop_replans") or []) if x.get("phase") == "approach"] for r in results]
    with capsys.disabled():
        print("APPROACH_REPLANS", json.dumps([[{k: x.get(k) for k in ("time_s", "reason", "status", "length_m")}
                                                for x in t] for t in taken]))
    for t in taken:
        assert all(x.get("status") in ("success", "timeout") for x in t), taken
        assert not any(x.get("status") == "timeout" for x in t), taken  # a replan asked was answered in time
