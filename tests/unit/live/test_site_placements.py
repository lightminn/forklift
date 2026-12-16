"""The placements kept per map (docs/plans/2026-12-17-map-placement.md D2)."""

from __future__ import annotations

import json
import threading

import pytest

from forklift_core.live import site_placements as sp

PALLET = {"id": "P1", "kind": "bundled", "support": "floor", "pose": [4.4, 3.0, 0.1]}
DROP = {"id": "D1", "support": "floor", "pose": [4.6, 1.2, -1.57]}


def test_what_was_placed_comes_back_on_that_map_only(tmp_path):
    sp.write_placements(tmp_path, "abc123", {"pallet": PALLET, "drop": DROP})
    assert sp.read_placements(tmp_path, "abc123") == ({"pallet": PALLET, "drop": DROP}, None)
    assert sp.read_placements(tmp_path, "other") == ({}, None)
    assert [p.name for p in (tmp_path / "placements").iterdir()] == ["abc123.json"]


def test_cleared_is_not_never_placed(tmp_path):
    sp.write_placements(tmp_path, "m", {"pallet": None})
    assert sp.read_placements(tmp_path, "m") == ({"pallet": None}, None)  # the drop was never placed


@pytest.mark.parametrize("text", [
    "{", "[]", json.dumps({"kind": "other", "map_id": "m"}), json.dumps({"kind": sp.KIND, "map_id": "n"}),
    json.dumps({"kind": sp.KIND, "map_id": "m", "pallet": {**PALLET, "pose": [1, 2]}}),
    '{"kind": "site_placements/1", "map_id": "m", "drop": {"id": "D1", "support": "floor", "pose": [NaN, 0, 0]}}',
])
def test_a_broken_file_is_a_warning_and_an_empty_map(tmp_path, text):
    path = sp.placements_path(tmp_path, "m")
    path.parent.mkdir()
    path.write_text(text)
    items, warning = sp.read_placements(tmp_path, "m")
    assert items == {} and warning.startswith("placements_unreadable:")


@pytest.mark.parametrize("map_id", ["", "../up", ".hidden", "a/b", None])
def test_a_map_id_never_leaves_the_folder(tmp_path, map_id):
    with pytest.raises(ValueError):
        sp.write_placements(tmp_path, map_id, {})
    assert sp.read_placements(tmp_path, map_id)[1]


def test_the_writer_keeps_the_newest_and_a_failure_is_a_warning_until_the_next_success(tmp_path):
    gate, began, wrote = threading.Event(), threading.Event(), []

    def write(root, map_id, items):
        began.set()
        gate.wait(5)
        wrote.append(items)
        if items.get("pallet") is None:
            raise OSError("full")

    w = sp.PlacementWriter(tmp_path, "m", write=write)
    w.put({"pallet": None})
    assert began.wait(5)
    w.put({"pallet": PALLET, "drop": None})  # skipped: the next one is newer
    w.put({"pallet": None, "drop": DROP})
    gate.set()
    assert w.flush(5) and wrote == [{"pallet": None}, {"pallet": None, "drop": DROP}]
    assert w.warning == "placements_not_saved:full"
    w.put({"pallet": PALLET})
    assert w.flush(5) and w.warning is None
    assert w.close(5)


def test_what_was_put_is_written_before_the_writer_closes(tmp_path):
    w = sp.PlacementWriter(tmp_path, "m")
    w.put({"pallet": PALLET})
    assert w.close(5)
    w.put({"pallet": None})  # after the close: nothing
    assert sp.read_placements(tmp_path, "m") == ({"pallet": PALLET}, None)


def test_a_number_too_large_for_a_pose_is_an_unreadable_file(tmp_path):
    path = sp.placements_path(tmp_path, "m1")
    path.parent.mkdir(parents=True)
    path.write_text('{"kind": "site_placements/1", "map_id": "m1", "drop": {"id": "D", "support": "s", "pose": [1'
                    + "0" * 309 + ", 0, 0]}}")
    items, warning = sp.read_placements(tmp_path, "m1")
    assert items == {} and warning.startswith("placements_unreadable:")


def test_a_thread_that_does_not_start_is_a_failed_write_and_is_tried_again(tmp_path, monkeypatch):
    w = sp.PlacementWriter(tmp_path, "m1")

    def none(self):
        raise RuntimeError("can't start new thread")
    with monkeypatch.context() as m:
        m.setattr(threading.Thread, "start", none)
        w.put({"pallet": None})
    assert w.warning.startswith("placements_not_saved:")
    w.put({"pallet": None})
    assert w.flush() and w.warning is None and sp.read_placements(tmp_path, "m1") == ({"pallet": None}, None)
    assert w.close()
