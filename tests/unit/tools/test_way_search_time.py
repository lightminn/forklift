"""The compiled search finds the Python one's very way, whatever ends it, and the tool that times both on the truck's computer says so."""

import dataclasses
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "hwday"))
import way_search_time as w  # noqa: E402

from forklift_core import kernels  # noqa: E402


@pytest.fixture(autouse=True)
def mode_kept():
    before = kernels.mode()
    yield
    kernels.set_mode(before)


def both(rooms, nodes):
    planner, got = dataclasses.replace(w.planner_of(), max_expansions=nodes), []
    for mode in ("numba", "reference"):
        kernels.set_mode(mode)
        assert kernels.warm_route_search() == {"numba": "compiled", "reference": "python"}[mode]
        got.append([w.searched(*w.asked_of(k, planner))[0] for k in rooms])
    return got


def test_found_out_of_nodes_or_refused_both_answer_alike():
    pytest.importorskip("numba")
    fast, slow = both((6, 20, 1, 14), 500)
    assert [x.status for x in fast] == ["success", "success", "timeout", "invalid_goal"]
    assert all(w.same(a, b) for a, b in zip(fast, slow, strict=True))


def test_the_tool_times_both_programs_and_says_the_ways_are_the_same(capsys):
    pytest.importorskip("numba")
    assert w.main(["--rooms", "6", "20"]) == 0
    said = capsys.readouterr().out.splitlines()
    assert [s.split(":")[0] for s in said] == ["자동 지도", "지도 이동", "견줄 것", "길 같음"]
    assert all("빠른 길 찾기" in s for s in said[:2]) and "느린 길 찾기" in said[2]
