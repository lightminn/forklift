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
