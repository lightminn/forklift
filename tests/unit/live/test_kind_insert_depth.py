"""How deep the forks go into a kind of pallet (config/real/pallet_kinds.yaml ``insert_m``; the lead, 2026-12-28)."""

from pathlib import Path

import pytest

from forklift_core.live import real_run as rr

URDF = Path(__file__).resolve().parents[3] / "sim/models/dls08_measured/forklift.urdf"


def test_the_bundled_pallet_has_its_own_and_others_keep_the_rule(tmp_path):
    assert rr.kind_insert_m("bundled") == 0.275
    assert rr.kind_insert_m("epal6") is None and rr.kind_insert_m("s10_pallet") is None
    assert rr.kind_insert_m("bundled", tmp_path / "none.yaml") is None
    for text in ("kinds: {bundled: {insert_m: deep}}", "kinds: {bundled: {insert_m: -1}}", "kinds: {bundled: {insert_m: .nan}}", "[]", ""):
        (tmp_path / "k.yaml").write_text(text)
        assert rr.kind_insert_m("bundled", tmp_path / "k.yaml") is None


def test_how_many_of_a_kind_the_site_has(tmp_path):
    """docs/plans/2026-12-29-old-put-down.md: one bundled pallet; of a kind that says nothing usable, not known."""
    assert rr.kind_on_site("bundled") == 1 and rr.kind_on_site("s10_pallet", size=(0.295, 0.455)) == 1
    assert rr.kind_on_site("epal6", size=(0.6, 0.8)) is None and rr.kind_on_site("bundled", tmp_path / "none.yaml") is None
    for text in ("0", "-1", "true", "1.5", "one", ""):
        (tmp_path / "k.yaml").write_text(f"kinds: {{bundled: {{on_site: {text}}}}}")
        assert rr.kind_on_site("bundled", tmp_path / "k.yaml") is None


def test_a_kind_the_file_does_not_know_is_told_by_its_size(tmp_path):
    assert rr.kind_insert_m("s10_pallet", size=(0.295, 0.455)) == 0.275  # the template's kind, the tape's size
    assert rr.kind_insert_m("s10_pallet", size=(0.29, 0.46)) == 0.275
    for size in ((0.6, 0.8), (0.66, 0.66), (0.455, 0.295), (0.32, 0.455), (None, 0.455), None):
        assert rr.kind_insert_m("s10_pallet", size=size) is None
    (tmp_path / "k.yaml").write_text("kinds: {own: {depth_m: 0.295, width_m: 0.455}, a: {}, b: {depth_m: 0.295, width_m: 0.455, insert_m: 0.2}}")
    assert rr.kind_insert_m("own", tmp_path / "k.yaml", size=(0.295, 0.455)) is None  # a kind it knows is that kind


@pytest.mark.parametrize("narrow", [False, True])
def test_the_run_goes_in_so_deep_and_comes_as_far_out(narrow):
    was, now = (rr.mission_geometry(URDF, 0.295, 0.455, narrow_aisle=narrow, insert_m=m) for m in (None, 0.275))

    def tips(g):
        return g.axle_to_fork_tip_m + g.pallet_depth_m / 2 - g.inserted_offset_m

    assert tips(was) == pytest.approx(0.177) and tips(now) == pytest.approx(0.275)
    assert now.withdrawal_m - tips(now) == pytest.approx(was.withdrawal_m - tips(was))  # the tips as far off the face
    assert now.approach_offset_m == was.approach_offset_m and now.loaded_footprint.front_m < was.loaded_footprint.front_m
    assert rr.mission_geometry(URDF, 0.6, 0.8, narrow_aisle=narrow) == rr.mission_geometry(URDF, 0.6, 0.8, narrow_aisle=narrow, insert_m=None)
