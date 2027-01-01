import json

import pytest

from forklift_core.live import site_platforms as SP

ONE = {"id": "a", "pose": [1, 2, 0.5], "surface_m": 0.12, "depth_m": 1.8, "width_m": 0.6}


def test_kept_changed_and_removed_each_map_its_own(tmp_path):
    assert SP.read_platforms(tmp_path, "m1") == ([], None)
    SP.put(tmp_path, "m1", ONE)
    SP.put(tmp_path, "m1", {**ONE, "id": "b", "other": 1})
    SP.put(tmp_path, "m1", {**ONE, "surface_m": 0.2})
    got, warning = SP.read_platforms(tmp_path, "m1")
    assert warning is None and [(p["id"], p["surface_m"]) for p in got] == [("a", 0.2), ("b", 0.12)]
    assert set(got[1]) == {"id", "pose", "surface_m", "depth_m", "width_m"}  # as a support of site_placements
    assert SP.read_platforms(tmp_path, "m2") == ([], None)
    SP.remove(tmp_path, "m1", "a")
    SP.remove(tmp_path, "m1", "nobody")
    assert [p["id"] for p in SP.read_platforms(tmp_path, "m1")[0]] == ["b"]


@pytest.mark.parametrize("bad", [None, {}, {**ONE, "id": ""}, {**ONE, "pose": [1, 2]}, {**ONE, "pose": [1, 2, float("nan")]},
                                 {**ONE, "surface_m": 0}, {**ONE, "depth_m": -1}, {**ONE, "depth_m": 1e20}, {**ONE, "pose": [1e20, 0, 0]}, {**ONE, "width_m": True}, {**ONE, "width_m": "1"}])
def test_what_is_no_platform_is_not_kept(tmp_path, bad):
    with pytest.raises(ValueError):
        SP.put(tmp_path, "m1", bad)
    assert not SP.platforms_path(tmp_path, "m1").exists()


@pytest.mark.parametrize("name", ["../x", "", None, "a/b"])
def test_a_name_that_is_no_map_names_no_file(tmp_path, name):
    with pytest.raises(ValueError):
        SP.put(tmp_path, name, ONE)


def test_a_broken_file_is_a_warning_and_is_set_aside_by_the_next_change(tmp_path):
    path = SP.platforms_path(tmp_path, "m1")
    path.parent.mkdir()
    path.write_text("{broken")
    got, warning = SP.read_platforms(tmp_path, "m1")
    assert got == [] and warning.startswith("platforms_unreadable:")
    SP.put(tmp_path, "m1", ONE)
    assert SP.read_platforms(tmp_path, "m1")[1] is None
    assert path.with_name(path.name + ".unreadable").read_text() == "{broken"
    path.write_text(json.dumps({"kind": SP.KIND, "map_id": "other", "platforms": []}))
    assert SP.read_platforms(tmp_path, "m1")[1] is not None


def test_a_side_nobody_saw_is_kept_with_it_and_a_word_that_is_no_side_is_not_one(tmp_path):
    SP.put(tmp_path, "m1", {**ONE, "unseen": ["back", "left"]})
    SP.put(tmp_path, "m1", {**ONE, "id": "b", "unseen": []})
    got, _ = SP.read_platforms(tmp_path, "m1")
    assert got[0]["unseen"] == ["back", "left"] and "unseen" not in got[1]
    for bad in ("back", ["top"], ["back", "back", 3]):
        with pytest.raises(ValueError):
            SP.put(tmp_path, "m1", {**ONE, "unseen": bad})


def test_that_the_camera_measured_it_is_kept_with_it_and_not_said_otherwise(tmp_path):
    for k, v in (("a", True), ("b", False), ("c", "yes"), ("d", None)):
        SP.put(tmp_path, "m1", {**ONE, "id": k, "measured": v})
    assert [p.get("measured") for p in SP.read_platforms(tmp_path, "m1")[0]] == [True, None, None, None]


def test_what_a_scan_keeps_off_and_then_what_it_saw_in_place_of_the_one_there(tmp_path):
    said = {"off": [[1.0, 2.0, 0.0, 1.3, 0.8], [2.0, 2.0, 0.0, 0.4, 0.4]], "surface_m": 0.03,
            "seen": [[0.8, 2.0, 0.0, 0.9, 0.8, ["back"]], [2.0, 2.0, 0.0, 0.4, 0.4, []]]}
    SP.put(tmp_path, "m1", ONE)
    SP.put(tmp_path, "m1", {**ONE, "id": "other"})
    was = [p for p in SP.read_platforms(tmp_path, "m1")[0] if p["id"] == "a"]
    keep = lambda items: SP.swap(tmp_path, "m1", SP.scan_ids("a"), items)  # noqa: E731
    now = lambda: {p["id"]: p for p in SP.read_platforms(tmp_path, "m1")[0]}  # noqa: E731
    keep(SP.scanned("a", {"off": [[1.0, 2.0, 0.0, 1.2, 1.2]], "surface_m": 0.05, "seen": []}, False))
    assert now()["a"]["depth_m"] == 1.2 and set(now()["a"]["unseen"]) == set(SP.SIDES) and now()["a"]["kept_off"] is True and "measured" not in now()["a"]  # what may be past is in its size
    keep(SP.scanned("a", said, False))
    assert now()["a"]["depth_m"] == 1.3 and now()["a"]["unseen"] == ["back"] and now()["a-2"]["depth_m"] == 0.4 and set(now()) == {"a", "a-2", "other"}
    keep(SP.scanned("a", said, True))
    assert now()["a"]["depth_m"] == 0.9 and now()["a"]["pose"][0] == 0.8 and now()["a"]["surface_m"] == 0.03 and "kept_off" not in now()["a"] and now()["a"]["measured"] is True
    keep(was)
    assert now() == {"a": SP.checked(ONE), "other": SP.checked({**ONE, "id": "other"})}
